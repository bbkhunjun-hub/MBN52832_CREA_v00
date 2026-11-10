#include "max86141.h"
#include <zephyr/kernel.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/sys/printk.h>

#define SPI_OP_FLAGS (SPI_OP_MODE_MASTER | SPI_WORD_SET(8) | SPI_TRANSFER_MSB)
static const struct spi_dt_spec max86141_spi = SPI_DT_SPEC_GET(DT_NODELABEL(max86141), SPI_OP_FLAGS);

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
    if (err == 0) {
        *data = rx_buf[2];
    }
    return err;
}

int max86141_init(void)
{
    if (!spi_is_ready_dt(&max86141_spi)) {
        printk("Error: SPI device is not ready!\n");
        return -ENODEV;
    }

    /* Soft Reset */
    max86141_write_reg(0x0D, 0x01);
    k_msleep(2);

    return 0;
}

int max86141_read_part_id(uint8_t *part_id)
{
    return max86141_read_reg(0xFF, part_id);
}

int max86141_read_fifo(uint8_t *fifo_buf, size_t len)
{
    uint8_t cmd_buf[2] = { 0x08, 0x80 };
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