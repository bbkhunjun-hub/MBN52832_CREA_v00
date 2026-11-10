#ifndef MAX86141_H
#define MAX86141_H

#include <stdint.h>
#include <stddef.h>

int max86141_init(void);
int max86141_read_part_id(uint8_t *part_id);
int max86141_read_fifo(uint8_t *fifo_buf, size_t len);

#endif