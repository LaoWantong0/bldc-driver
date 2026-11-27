#ifndef __BOARD_H
#define __BOARD_H

/*
 * board.h —— 电机板全部引脚与参数
 * ------------------------------------------------------------------
 * 换板 / 换模块时只改本文件。
 *
 * 硬件：STM32F103C8T6 + DRV8313 三相驱动模块 + 带霍尔无刷电机
 *
 *   TIM1_CH1/2/3  PA8/PA9/PA10  -> DRV8313 IN1/IN2/IN3   (20 kHz PWM)
 *   PB0/PB1/PB2                 -> DRV8313 EN1/EN2/EN3   (高有效)
 *   PB6/PB7/PB8                 -> HALL_U/V/W            (上拉 + EXTI)
 *   PA0                         -> 电流采样 ADC1_IN0     (ACS712-05B)
 *   PA1                         -> 母线电压 ADC1_IN1     (分压)
 *   PA4                         -> DRV8313 nFAULT        (低有效)
 *   PA2/PA3                     -> USART2 TX/RX         (115200)
 *   PC13                        -> 状态灯（低亮）
 *
 * 注意：TIM1 的 CH1~CH3 固定占用 PA8~PA10，所以串口必须用 USART2。
 */

#include "stm32f10x.h"

/* ============================ 运行参数 ============================ */

#define MOTOR_POLE_PAIRS        7       /* 极对数：57BL 常见 4，2204 常见 7，按电机铭牌改 */
#define PWM_FREQ_HZ             20000   /* 20 kHz，避开人耳 */
#define PWM_ARR                 3599    /* 72 MHz / (3599+1) = 20 kHz */
#define DUTY_MAX                1000    /* 占空比满量程（千分比） */

#define CURRENT_LIMIT_MA        3000    /* 软件限流阈值 */
#define CURRENT_HARD_MA         5000    /* 硬保护，直接停机 */
#define STALL_TIMEOUT_MS        800     /* 有占空比但没霍尔变化 -> 堵转 */
#define VBUS_MIN_MV             8000    /* 欠压保护 */
#define VBUS_MAX_MV             30000   /* 过压保护 */

#define SPEED_KP                3       /* 速度环 P：每 rpm 约 0.3 占空比 */
#define SPEED_KI                1       /* 速度环 I：每 rpm·ms 0.001 占空比 */
#define SPEED_I_LIMIT           200000  /* 积分限幅（约 200/1000 占空比），防饱和 */
#define SPEED_RPM_MIN           60
#define SPEED_RPM_MAX           4000

/* ============================== 引脚 ============================== */

/* DRV8313 PWM 输入（TIM1） */
#define DRV_IN1_PORT            GPIOA
#define DRV_IN1_PIN             GPIO_Pin_8      /* TIM1_CH1 */
#define DRV_IN2_PORT            GPIOA
#define DRV_IN2_PIN             GPIO_Pin_9      /* TIM1_CH2 */
#define DRV_IN3_PORT            GPIOA
#define DRV_IN3_PIN             GPIO_Pin_10     /* TIM1_CH3 */

/* DRV8313 使能（高有效，拉低 = 该相悬空） */
#define DRV_EN1_PORT            GPIOB
#define DRV_EN1_PIN             GPIO_Pin_0
#define DRV_EN2_PORT            GPIOB
#define DRV_EN2_PIN             GPIO_Pin_1
#define DRV_EN3_PORT            GPIOB
#define DRV_EN3_PIN             GPIO_Pin_2

/* 故障输出（低有效） */
#define DRV_NFAULT_PORT         GPIOA
#define DRV_NFAULT_PIN          GPIO_Pin_4

/* 霍尔（上拉输入，EXTI9_5 中断） */
#define HALL_U_PORT             GPIOB
#define HALL_U_PIN              GPIO_Pin_6
#define HALL_V_PORT             GPIOB
#define HALL_V_PIN              GPIO_Pin_7
#define HALL_W_PORT             GPIOB
#define HALL_W_PIN              GPIO_Pin_8
#define HALL_IRQn               EXTI9_5_IRQn
#define HALL_IRQ_HANDLER        EXTI9_5_IRQHandler

/* ADC */
#define CURR_ADC_CHANNEL        ADC_Channel_0   /* PA0 */
#define VBUS_ADC_CHANNEL        ADC_Channel_1   /* PA1 */
#define ADC_VREF_MV             3300
#define ADC_FULL_SCALE          4095

/* ACS712-05B：185 mV/A，零点 = VCC/2（上电自动校准） */
#define ACS712_MV_PER_A         185
/* 母线分压：100k / 10k -> 1/11（按实际电阻改） */
#define VBUS_DIV_NUM            11
#define VBUS_DIV_DEN            1

/* 串口 */
#define SERIAL_USART            USART2
#define SERIAL_IRQn             USART2_IRQn
#define SERIAL_IRQ_HANDLER      USART2_IRQHandler
#define SERIAL_BAUD             115200
#define SERIAL_TX_PORT          GPIOA
#define SERIAL_TX_PIN           GPIO_Pin_2
#define SERIAL_RX_PORT          GPIOA
#define SERIAL_RX_PIN           GPIO_Pin_3

/* 状态灯 */
#define LED_PORT                GPIOC
#define LED_PIN                 GPIO_Pin_13
#define LED_ON()                GPIO_ResetBits(LED_PORT, LED_PIN)
#define LED_OFF()               GPIO_SetBits(LED_PORT, LED_PIN)
#define LED_TOGGLE()            do { \
                                    if (GPIO_ReadOutputDataBit(LED_PORT, LED_PIN)) \
                                        GPIO_ResetBits(LED_PORT, LED_PIN); \
                                    else \
                                        GPIO_SetBits(LED_PORT, LED_PIN); \
                                } while (0)

/* 由 main.c 的 SysTick 提供 */
uint32_t millis(void);

#endif
