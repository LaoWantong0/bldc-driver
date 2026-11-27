#ifndef __PROTO_H
#define __PROTO_H

#include "board.h"

/* 帧：0xAA 0x55 LEN CMD DATA[LEN-1] CRC8
 * CRC8：poly 0x07，初值 0x00，覆盖 LEN/CMD/DATA
 */

#define CMD_START        0x01
#define CMD_STOP         0x02
#define CMD_SET_DUTY     0x03   /* u16 0~1000 */
#define CMD_SET_RPM      0x04   /* i16 rpm */
#define CMD_SET_DIR      0x05   /* u8 0 正 / 1 反 */
#define CMD_CLEAR_FAULT  0x06
#define CMD_TELEMETRY    0x81   /* 板 -> 上位机 */

void    proto_poll(void);
void    proto_send_telemetry(uint16_t vbus_mv, uint16_t curr_ma, int16_t rpm,
                             uint16_t duty, uint8_t hall, uint8_t fault);
void    proto_send_text(const char *s);

#endif
