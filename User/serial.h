#ifndef __SERIAL_H
#define __SERIAL_H

#include "board.h"

void serial_init(void);
void serial_write(const uint8_t *data, uint16_t len);
void serial_write_str(const char *s);
/* 取一个字节：返回 1 表示取到，0 表示缓冲为空 */
uint8_t serial_read_byte(uint8_t *byte);

#endif
