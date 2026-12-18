#include "max86141.h"
#include <zephyr/kernel.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/printk.h>
#include <string.h>
#include <errno.h>

#define SPI_OP_FLAGS (SPI_OP_MODE_MASTER | SPI_WORD_SET(8) | SPI_TRANSFER_MSB)
static const struct spi_dt_spec max86141_spi =
    SPI_DT_SPEC_GET(DT_NODELABEL(max86141), SPI_OP_FLAGS);
static const struct gpio_dt_spec max86141_int_gpio =
    GPIO_DT_SPEC_GET(DT_ALIAS(ppg_int), gpios);

#define REG_INT_STATUS_1    0x00
#define REG_INT_ENABLE_1    0x02
#define REG_INT_ENABLE_2    0x03
#define REG_FIFO_DATA_CNT   0x07
#define REG_FIFO_DATA       0x08
#define REG_FIFO_CONFIG_1   0x09
#define REG_FIFO_CONFIG_2   0x0A
#define REG_SYS_CONTROL     0x0D
#define REG_PPG_SYNC_CTRL   0x10
#define REG_PPG_CONFIG_1    0x11
#define REG_PPG_CONFIG_2    0x12
#define REG_PPG_CONFIG_3    0x13
#define REG_PD_BIAS         0x15
#define REG_LED_SEQ_1       0x20
#define REG_LED_SEQ_2       0x21
#define REG_LED_SEQ_3       0x22
#define REG_LED1_PA         0x23
#define REG_LED2_PA         0x24
#define REG_LED3_PA         0x25
#define REG_LED_RANGE_1     0x2A
#define REG_LED_RANGE_2     0x2B
#define REG_DAC_CAL_EN      0x50
#define REG_PART_ID         0xFF

#define MAX86141_PART_ID    0x25
#define SYS_CTRL_RESET      0x01
#define SYS_CTRL_SHDN       0x02
#define SYS_CTRL_LP_MODE    0x04

#define MAX_BURST_WORDS     24 /* 1회 최대 24워드(72바이트)씩 분할 Drain */

static struct gpio_callback int_cb_data;
static struct k_work fifo_work;
static max86141_sample_cb_t user_sample_cb;
static max86141_sample_t cur_sample;
static uint8_t ch_mask; /* 6채널(bit0~5) 완성 체크 마스크 (0x3F) */

int max86141_write_reg(uint8_t reg_addr, uint8_t data)
{
    uint8_t tx_buf[3] = { reg_addr, 0x00, data };
    struct spi_buf tx_spi_buf = { .buf = tx_buf, .len = sizeof(tx_buf) };
    struct spi_buf_set tx_set = { .buffers = &tx_spi_buf, .count = 1 };

    return spi_write_dt(&max86141_spi, &tx_set);
}

int max86141_read_reg(uint8_t reg_addr, uint8_t *data)
{
    uint8_t tx_buf[3] = { reg_addr, 0x80, 0x00 };
    uint8_t rx_buf[3] = { 0 };

    struct spi_buf tx_spi_buf = { .buf = tx_buf, .len = sizeof(tx_buf) };
    struct spi_buf_set tx_set = { .buffers = &tx_spi_buf, .count = 1 };

    struct spi_buf rx_spi_buf = { .buf = rx_buf, .len = sizeof(rx_buf) };
    struct spi_buf_set rx_set = { .buffers = &rx_spi_buf, .count = 1 };

    int err = spi_transceive_dt(&max86141_spi, &tx_set, &rx_set);
    if (err == 0 && data != NULL) {
        *data = rx_buf[2];
    }
    return err;
}

int max86141_read_part_id(uint8_t *part_id)
{
    return max86141_read_reg(REG_PART_ID, part_id);
}

int max86141_set_led_current(uint8_t green_pa, uint8_t ir_pa, uint8_t red_pa)
{
    int err = max86141_write_reg(REG_LED1_PA, green_pa);
    if (err) return err;
    err = max86141_write_reg(REG_LED2_PA, ir_pa);
    if (err) return err;
    return max86141_write_reg(REG_LED3_PA, red_pa);
}

int max86141_read_fifo(uint8_t *fifo_buf, size_t len)
{
    uint8_t cmd_buf[2] = { REG_FIFO_DATA, 0x80 };
    uint8_t dummy_rx[2];

    struct spi_buf tx_bufs[2] = {
        { .buf = cmd_buf, .len = 2 },
        { .buf = NULL,    .len = len }
    };
    struct spi_buf_set tx_set = { .buffers = tx_bufs, .count = 2 };

    struct spi_buf rx_bufs[2] = {
        { .buf = dummy_rx, .len = 2 },
        { .buf = fifo_buf, .len = len }
    };
    struct spi_buf_set rx_set = { .buffers = rx_bufs, .count = 2 };

    return spi_transceive_dt(&max86141_spi, &tx_set, &rx_set);
}

/* Workqueue: INT 발생 시 0x00 클리어 후 FIFO에 쌓인 워드를 모두 읽어 6채널 조립 */
static void fifo_work_handler(struct k_work *work)
{
    uint8_t int_status = 0;
    uint8_t fifo_cnt = 0;
    uint8_t raw[MAX_BURST_WORDS * 3];

    ARG_UNUSED(work);

    /* 0x00 읽기 -> MAX86141 INT 핀 즉시 High 복귀 */
    if (max86141_read_reg(REG_INT_STATUS_1, &int_status) != 0) {
        return;
    }

    if (max86141_read_reg(REG_FIFO_DATA_CNT, &fifo_cnt) != 0 || fifo_cnt == 0) {
        return;
    }

    while (fifo_cnt > 0) {
        uint8_t chunk = (fifo_cnt > MAX_BURST_WORDS) ? MAX_BURST_WORDS : fifo_cnt;

        if (max86141_read_fifo(raw, chunk * 3) != 0) {
            break;
        }

        for (uint8_t i = 0; i < chunk; i++) {
            uint32_t word = ((uint32_t)raw[i * 3] << 16) |
                            ((uint32_t)raw[i * 3 + 1] << 8) |
                            ((uint32_t)raw[i * 3 + 2]);
            uint8_t tag = (word >> 19) & 0x1F;
            uint32_t adc = word & 0x7FFFF;

            switch (tag) {
            case 0x01: cur_sample.pd1_green = adc; ch_mask |= BIT(0); break;
            case 0x07: cur_sample.pd2_green = adc; ch_mask |= BIT(1); break;
            case 0x02: cur_sample.pd1_ir    = adc; ch_mask |= BIT(2); break;
            case 0x08: cur_sample.pd2_ir    = adc; ch_mask |= BIT(3); break;
            case 0x03: cur_sample.pd1_red   = adc; ch_mask |= BIT(4); break;
            case 0x09: cur_sample.pd2_red   = adc; ch_mask |= BIT(5); break;
            default:   break;
            }

            /* 6채널 1세트가 모두 모이면 콜백 호출 */
            if (ch_mask == 0x3F) {
                if (user_sample_cb != NULL) {
                    user_sample_cb(&cur_sample);
                }
                ch_mask = 0;
            }
        }
        fifo_cnt -= chunk;
    }
}

static void max86141_int_isr(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
    ARG_UNUSED(dev);
    ARG_UNUSED(cb);
    ARG_UNUSED(pins);
    k_work_submit(&fifo_work);
}

int max86141_int_init(max86141_sample_cb_t cb)
{
    int err;

    user_sample_cb = cb;
    k_work_init(&fifo_work, fifo_work_handler);

    if (!gpio_is_ready_dt(&max86141_int_gpio)) {
        printk("Error: MAX86141 INT GPIO not ready\n");
        return -ENODEV;
    }

    err = gpio_pin_configure_dt(&max86141_int_gpio, GPIO_INPUT);
    if (err) return err;

    err = gpio_pin_interrupt_configure_dt(&max86141_int_gpio, GPIO_INT_EDGE_TO_ACTIVE);
    if (err) return err;

    gpio_init_callback(&int_cb_data, max86141_int_isr, BIT(max86141_int_gpio.pin));
    return gpio_add_callback(max86141_int_gpio.port, &int_cb_data);
}

int max86141_init(void)
{
    uint8_t part_id = 0;
    uint8_t val = 0;
    int err;

    if (!spi_is_ready_dt(&max86141_spi)) {
        printk("Error: MAX86141 SPI not ready\n");
        return -ENODEV;
    }

    /* 1. Part ID 확인 (0x25) */
    err = max86141_read_part_id(&part_id);
    printk("MAX86141 Part ID Read: 0x%02X (Expected: 0x25)\n", part_id);
    if (err != 0 || part_id != MAX86141_PART_ID) {
        return -EIO;
    }

    /* 2. Soft Reset 및 레지스터 클리어 */
    max86141_write_reg(REG_SYS_CONTROL, SYS_CTRL_RESET);
    k_msleep(2);
    max86141_read_reg(REG_INT_STATUS_1, &val);

    max86141_write_reg(REG_LED_SEQ_1,     0x00);
    max86141_write_reg(REG_SYS_CONTROL,   0x00);
    max86141_write_reg(REG_INT_ENABLE_1,  0x00);
    max86141_write_reg(REG_INT_ENABLE_2,  0x00);
    max86141_write_reg(REG_PPG_SYNC_CTRL, 0x00);
    max86141_write_reg(REG_PPG_CONFIG_2,  0x00);
    max86141_write_reg(REG_PPG_CONFIG_3,  0x00);

    /* 3. AFE 설정 및 DAC Self-Cal (200ms 대기) */
    max86141_write_reg(REG_PPG_CONFIG_1, 0x3F); /* ALC On, 32.768uA, TINT 117.3us */
    max86141_write_reg(REG_DAC_CAL_EN,   0x04); /* START_CAL */
    k_msleep(200);
    max86141_read_reg(REG_DAC_CAL_EN, &val);
    printk("MAX86141 DAC Cal status: 0x%02X (Expected: 0x40)\n", val);

    /* 4. 실측 확정 파라미터 단일 기입 */
    max86141_write_reg(REG_FIFO_CONFIG_1, 0x7A); /* A_FULL = 6 words */
    max86141_write_reg(REG_PD_BIAS,       0x11); /* PD Bias */
    max86141_write_reg(REG_PPG_CONFIG_2,  0x20); /* 200 sps, 1x avg */
    max86141_write_reg(REG_PPG_CONFIG_3,  0x40); /* LED_SETLNG = 6us */
    max86141_write_reg(REG_LED_RANGE_1,   0x3F); /* 124mA range */
    max86141_write_reg(REG_LED_RANGE_2,   0x3F); /* 124mA range */
    max86141_write_reg(REG_FIFO_CONFIG_2, 0x1B); /* Flush + Roll-over */
    max86141_write_reg(REG_INT_ENABLE_1,  0x86); /* A_FULL_EN */

    /* 5. 3파장 시퀀스 및 정격 전류(0x0A) */
    max86141_set_led_current(0x0A, 0x0A, 0x0A);
    max86141_write_reg(REG_LED_SEQ_1, 0x21); /* Slot1=Green, Slot2=IR */
    max86141_write_reg(REG_LED_SEQ_2, 0x03); /* Slot3=Red, Slot4=None */
    max86141_write_reg(REG_LED_SEQ_3, 0x00); /* Slot5/6=None */

    /* 6. 초기화 후 Shutdown 대기 */
    err = max86141_pause();
    printk("MAX86141 Init OK (Standby in Shutdown)\n");
    return err;
}

int max86141_resume(void)
{
    uint8_t status = 0;

    ch_mask = 0;
    memset(&cur_sample, 0, sizeof(cur_sample));
    max86141_write_reg(REG_FIFO_CONFIG_2, 0x1B); /* 잔여 FIFO Flush */
    max86141_read_reg(REG_INT_STATUS_1, &status);

#if MAX86141_USE_LP_MODE
    return max86141_write_reg(REG_SYS_CONTROL, SYS_CTRL_LP_MODE); /* 0x04 */
#else
    return max86141_write_reg(REG_SYS_CONTROL, 0x00);             /* 0x00 */
#endif
}

int max86141_pause(void)
{
    return max86141_write_reg(REG_SYS_CONTROL, SYS_CTRL_SHDN);    /* 0x02 */
}
