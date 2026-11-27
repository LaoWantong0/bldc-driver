#ifndef __BLDC_H
#define __BLDC_H

#include "board.h"

/* 三相状态 */
typedef enum {
    PHASE_HIZ = 0,   /* EN=0，该相悬空 */
    PHASE_PWM = 1,   /* EN=1，IN 输出 PWM */
    PHASE_LOW = 2    /* EN=1，IN=0，下桥常通 */
} phase_state_t;

typedef enum {
    CTRL_STOP = 0,
    CTRL_OPEN_DUTY,   /* 开环占空比 */
    CTRL_SPEED        /* 闭环转速 */
} ctrl_mode_t;

/* 故障位 */
#define FAULT_OVERCURRENT   (1u << 0)
#define FAULT_STALL         (1u << 1)
#define FAULT_DRV_NFAULT    (1u << 2)
#define FAULT_OVERVOLT      (1u << 3)
#define FAULT_UNDERVOLT    (1u << 4)

void bldc_init(void);

void bldc_start(void);
void bldc_stop(void);
void bldc_set_dir(uint8_t reverse);
void bldc_set_duty(uint16_t duty);       /* 0 ~ DUTY_MAX */
void bldc_set_speed(int16_t rpm);        /* 进入闭环 */
void bldc_clear_fault(void);

/* 1 ms 周期调用：速度环、限流、堵转、母线保护 */
void bldc_tick_1ms(uint16_t current_ma, uint16_t vbus_mv);

/* 霍尔中断里调用：按霍尔状态换相 */
void bldc_on_hall(uint8_t hall);

uint16_t bldc_duty(void);
int16_t  bldc_rpm(void);
uint8_t  bldc_fault(void);

#endif
