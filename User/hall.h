#ifndef __HALL_H
#define __HALL_H

#include "board.h"

void    hall_init(void);
uint8_t hall_state(void);        /* 1~6，0/7 = 非法 */
int16_t hall_rpm(void);          /* 滤波后的转速 */
int8_t  hall_to_step(uint8_t hall);

#endif
