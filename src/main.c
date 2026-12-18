#include "max86141.h"

#include <zephyr/types.h>
#include <stddef.h>
#include <string.h>
#include <errno.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <soc.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/bluetooth/gatt.h>
#include <bluetooth/services/lbs.h>
#include <zephyr/settings/settings.h>
#include <dk_buttons_and_leds.h>

/* =========================================================================
 * 테스트 모드 선택
 *   1: SPI 반복 통신 점검 모드 (100ms마다 0xFE/0xFF 반복 읽기, 0x25 수신 시 LED2 ON)
 *   2: 자동 Init + 즉시 200Hz PPG 연속 측정 모드 (BLE 명령 없이 바로 측정 시작)
 * ========================================================================= */
#define SPI_TEST_MODE           1

#define DEVICE_NAME             CONFIG_BT_DEVICE_NAME
#define DEVICE_NAME_LEN         (sizeof(DEVICE_NAME) - 1)

#define RUN_STATUS_LED          DK_LED1 /* BM LED1 (P0.17) */
#define CON_STATUS_LED          DK_LED2 /* BM LED2 (P0.18) */
#define USER_BUTTON             DK_BTN1_MSK /* IM SW1 (P0.13) */
#define PIN_PASSKEY             123456

/* Custom PPG GATT Service UUID (128-bit) */
#define BT_UUID_PPG_SVC_VAL \
    BT_UUID_128_ENCODE(0x52832001, 0x4352, 0x4541, 0x4b42, 0x494f00000001)
#define BT_UUID_PPG_DATA_VAL \
    BT_UUID_128_ENCODE(0x52832002, 0x4352, 0x4541, 0x4b42, 0x494f00000001)

#define BT_UUID_PPG_SVC         BT_UUID_DECLARE_128(BT_UUID_PPG_SVC_VAL)
#define BT_UUID_PPG_DATA        BT_UUID_DECLARE_128(BT_UUID_PPG_DATA_VAL)

static bool app_button_state;
static bool ppg_sensor_ready;
static bool ppg_running;
static volatile bool ppg_notify_enabled;
static uint16_t ppg_seq;
static struct k_work adv_work;
static struct k_work ppg_ctrl_work;
static bool ppg_target_state;

static void ppg_ccc_cfg_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
    ARG_UNUSED(attr);
    ppg_notify_enabled = (value == BT_GATT_CCC_NOTIFY);
    printk("PPG Notify %s\n", ppg_notify_enabled ? "ENABLED" : "DISABLED");
}

BT_GATT_SERVICE_DEFINE(ppg_svc,
    BT_GATT_PRIMARY_SERVICE(BT_UUID_PPG_SVC),
    BT_GATT_CHARACTERISTIC(BT_UUID_PPG_DATA,
                           BT_GATT_CHRC_NOTIFY,
                           BT_GATT_PERM_NONE,
                           NULL, NULL, NULL),
    BT_GATT_CCC(ppg_ccc_cfg_changed,
                BT_GATT_PERM_READ_AUTHEN | BT_GATT_PERM_WRITE_AUTHEN),
);

static inline void pack_u24_be(uint8_t *dst, uint32_t val)
{
    dst[0] = (uint8_t)((val >> 16) & 0xFF);
    dst[1] = (uint8_t)((val >> 8)  & 0xFF);
    dst[2] = (uint8_t)(val & 0xFF);
}

static void on_ppg_sample(const max86141_sample_t *s)
{
    uint8_t pkt[20];

    sys_put_le16(ppg_seq, &pkt[0]);
    pack_u24_be(&pkt[2],  s->pd1_green);
    pack_u24_be(&pkt[5],  s->pd2_green);
    pack_u24_be(&pkt[8],  s->pd1_ir);
    pack_u24_be(&pkt[11], s->pd2_ir);
    pack_u24_be(&pkt[14], s->pd1_red);
    pack_u24_be(&pkt[17], s->pd2_red);

    if (ppg_notify_enabled) {
        (void)bt_gatt_notify(NULL, &ppg_svc.attrs[1], pkt, sizeof(pkt));
    }

    if ((ppg_seq % 20) == 0) {
        printk("[%05u] G:%u/%u IR:%u/%u R:%u/%u\n",
               ppg_seq,
               s->pd1_green, s->pd2_green,
               s->pd1_ir,    s->pd2_ir,
               s->pd1_red,   s->pd2_red);
    }
    ppg_seq++;
}

static void ppg_ctrl_work_handler(struct k_work *work)
{
    ARG_UNUSED(work);

    if (!ppg_sensor_ready) {
        printk("PPG sensor not ready\n");
        return;
    }

    if (ppg_target_state && !ppg_running) {
        if (max86141_resume() == 0) {
            ppg_running = true;
            ppg_seq = 0;
            printk("PPG Measurement STARTED\n");
        }
    } else if (!ppg_target_state && ppg_running) {
        if (max86141_pause() == 0) {
            ppg_running = false;
            printk("PPG Measurement STOPPED\n");
        }
    }
}

static const struct bt_data ad[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
    BT_DATA(BT_DATA_NAME_COMPLETE, DEVICE_NAME, DEVICE_NAME_LEN),
};

static const struct bt_data sd[] = {
    BT_DATA_BYTES(BT_DATA_UUID128_ALL, BT_UUID_LBS_VAL),
};

static void adv_work_handler(struct k_work *work)
{
    ARG_UNUSED(work);
    int err = bt_le_adv_start(BT_LE_ADV_CONN_FAST_2, ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));
    if (err) {
        printk("Advertising failed to start (err %d)\n", err);
        return;
    }
    printk("Advertising started\n");
}

static void advertising_start(void)
{
    k_work_submit(&adv_work);
}

static void connected(struct bt_conn *conn, uint8_t err)
{
    if (err) {
        printk("Connection failed, err 0x%02x\n", err);
        return;
    }
    printk("Connected\n");
#if SPI_TEST_MODE != 1
    dk_set_led_on(CON_STATUS_LED);
#endif
#if defined(CONFIG_BT_LBS_SECURITY_ENABLED)
    (void)bt_conn_set_security(conn, BT_SECURITY_L4);
#endif
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
    ARG_UNUSED(conn);
    printk("Disconnected, reason 0x%02x\n", reason);
    ppg_notify_enabled = false;
#if SPI_TEST_MODE != 1
    dk_set_led_off(CON_STATUS_LED);
#endif
}

static void recycled_cb(void)
{
    advertising_start();
}

#ifdef CONFIG_BT_LBS_SECURITY_ENABLED
static void security_changed(struct bt_conn *conn, bt_security_t level,
                             enum bt_security_err err)
{
    ARG_UNUSED(conn);
    printk("Security changed: level %u, err %d\n", level, err);
}
#endif

BT_CONN_CB_DEFINE(conn_callbacks) = {
    .connected        = connected,
    .disconnected     = disconnected,
    .recycled         = recycled_cb,
#ifdef CONFIG_BT_LBS_SECURITY_ENABLED
    .security_changed = security_changed,
#endif
};

#if defined(CONFIG_BT_LBS_SECURITY_ENABLED)
static void auth_passkey_display(struct bt_conn *conn, unsigned int passkey)
{
    ARG_UNUSED(conn);
    printk("Passkey: %06u\n", passkey);
}

static void auth_cancel(struct bt_conn *conn)
{
    ARG_UNUSED(conn);
    printk("Pairing cancelled\n");
}

static void pairing_complete(struct bt_conn *conn, bool bonded)
{
    ARG_UNUSED(conn);
    printk("Pairing completed, bonded: %d\n", bonded);
}

static void pairing_failed(struct bt_conn *conn, enum bt_security_err reason)
{
    ARG_UNUSED(conn);
    printk("Pairing failed, reason %d\n", reason);
}

static struct bt_conn_auth_cb conn_auth_callbacks = {
    .passkey_display = auth_passkey_display,
    .cancel          = auth_cancel,
};

static struct bt_conn_auth_info_cb conn_auth_info_callbacks = {
    .pairing_complete = pairing_complete,
    .pairing_failed   = pairing_failed,
};
#endif

static void app_led_cb(bool led_state)
{
    ppg_target_state = led_state;
    k_work_submit(&ppg_ctrl_work);
}

static bool app_button_cb(void)
{
    return app_button_state;
}

static struct bt_lbs_cb lbs_callbacs = {
    .led_cb    = app_led_cb,
    .button_cb = app_button_cb,
};

static void button_changed(uint32_t button_state, uint32_t has_changed)
{
    if (has_changed & USER_BUTTON) {
        uint32_t user_button_state = button_state & USER_BUTTON;
        bt_lbs_send_button_state(user_button_state);
        app_button_state = user_button_state ? true : false;
    }
}

int main(void)
{
    uint32_t loop_cnt = 0;
    int err;

    printk("=== MBN52832 MAX86141 SPI Continuous Test (Mode %d) ===\n", SPI_TEST_MODE);

    err = dk_leds_init();
    if (err) {
        printk("LEDs init failed (err %d)\n", err);
        return 0;
    }

    (void)dk_buttons_init(button_changed);

    k_work_init(&adv_work, adv_work_handler);
    k_work_init(&ppg_ctrl_work, ppg_ctrl_work_handler);

    err = bt_enable(NULL);
    if (err) {
        printk("Bluetooth init failed (err %d)\n", err);
        return 0;
    }

    if (IS_ENABLED(CONFIG_SETTINGS)) {
        settings_load();
    }

#if defined(CONFIG_BT_LBS_SECURITY_ENABLED)
    bt_conn_auth_cb_register(&conn_auth_callbacks);
    bt_conn_auth_info_cb_register(&conn_auth_info_callbacks);
    bt_passkey_set(PIN_PASSKEY);
#endif

    err = bt_lbs_init(&lbs_callbacs);
    if (err) {
        printk("LBS init failed (err %d)\n", err);
        return 0;
    }

    advertising_start();

#if SPI_TEST_MODE == 1
    /* =====================================================================
     * MODE 1: 100ms마다 SPI Rev ID(0xFE) & Part ID(0xFF) 반복 읽기
     *   - 스코프 트리거: CSB(P0.15) Falling Edge, 0.9V, 5us/div
     *   - LED1(P0.17): 0.5초마다 점멸 (SPI 송신 동작 중 표시)
     *   - LED2(P0.18): Part ID == 0x25 정상 수신 시 계속 점등
     * ===================================================================== */
    for (;;) {
        uint8_t rev_id = 0;
        uint8_t part_id = 0;

        int err_rev  = max86141_read_reg(0xFE, &rev_id);
        k_usleep(50);
        int err_part = max86141_read_part_id(&part_id);

        if (err_part == 0 && part_id == 0x25) {
            dk_set_led_on(CON_STATUS_LED);  /* 통신 정상: LED2 ON */
        } else {
            dk_set_led_off(CON_STATUS_LED); /* 통신 실패: LED2 OFF */
        }

        /* UART 로그는 1초마다(10회당 1회) 출력 */
        if ((loop_cnt % 10) == 0) {
            printk("[SPI Ping #%u] err=(%d,%d) RevID=0x%02X (exp 0x8B), PartID=0x%02X (exp 0x25) %s\n",
                   loop_cnt, err_rev, err_part, rev_id, part_id,
                   (part_id == 0x25) ? "<-- OK!" : "<-- FAIL");
        }

        /* LED1은 500ms마다 토글 */
        if ((loop_cnt % 2) == 0) {
            dk_set_led(RUN_STATUS_LED, ((loop_cnt / 2) % 2));
        }

        loop_cnt++;
        k_msleep(100);
    }

#else
    /* =====================================================================
     * MODE 2: Part ID(0x25) 인식될 때까지 500ms마다 Init 재시도 후
     *         성공 즉시 200Hz PPG 연속 측정 자동 시작
     * ===================================================================== */
    for (;;) {
        if (!ppg_sensor_ready) {
            if (max86141_init() == 0) {
                if (max86141_int_init(on_ppg_sample) == 0) {
                    ppg_sensor_ready = true;
                    if (max86141_resume() == 0) {
                        ppg_running = true;
                        dk_set_led_on(CON_STATUS_LED);
                        printk("Auto-Started 200Hz PPG Streaming!\n");
                    }
                }
            }
        }

        dk_set_led(RUN_STATUS_LED, (++loop_cnt) % 2);
        k_msleep(500);
    }
#endif
}