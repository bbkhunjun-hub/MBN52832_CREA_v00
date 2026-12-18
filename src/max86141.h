#ifndef MAX86141_H
#define MAX86141_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/* 1 = 저전력 동적 파워다운(0x0D=0x04), 0 = 기존 resumePPGSensor 동일(0x0D=0x00) */
#define MAX86141_USE_LP_MODE    1

/* 1 샘플 주기당 6채널(Dual-PD x 3파장) 19-bit ADC 데이터 */
typedef struct {
    uint32_t pd1_green; /* TAG 0x01 */
    uint32_t pd2_green; /* TAG 0x07 */
    uint32_t pd1_ir;    /* TAG 0x02 */
    uint32_t pd2_ir;    /* TAG 0x08 */
    uint32_t pd1_red;   /* TAG 0x03 */
    uint32_t pd2_red;   /* TAG 0x09 */
} max86141_sample_t;

typedef void (*max86141_sample_cb_t)(const max86141_sample_t *sample);

int max86141_write_reg(uint8_t reg_addr, uint8_t data);
int max86141_read_reg(uint8_t reg_addr, uint8_t *data);
int max86141_read_part_id(uint8_t *part_id);

/* 부팅 및 최적화 Init (완료 후 Shutdown 대기) */
int max86141_init(void);

/* P0.29 INT 하강 에지 인터럽트 등록 (콜백으로 완성된 6채널 샘플 전달) */
int max86141_int_init(max86141_sample_cb_t cb);

/* 측정 시작(resumePPGSensor) / 중지(pausePPGSensor) */
int max86141_resume(void);
int max86141_pause(void);

/* LED 전류 동적 설정 (기본값 0x0A = 약 4.86mA) */
int max86141_set_led_current(uint8_t green_pa, uint8_t ir_pa, uint8_t red_pa);

/* FIFO 원시 버스트 읽기 */
int max86141_read_fifo(uint8_t *fifo_buf, size_t len);

#endif /* MAX86141_H */
