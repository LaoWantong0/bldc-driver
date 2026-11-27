#include "hall.h"
#include "bldc.h"

/*
 * 霍尔状态出现顺序（顺时针手动慢转一圈实测填入）
 * ------------------------------------------------------------------
 * 默认 1,2,3,4,5,6 只是"标准接线"的假设。
 * 实测方法：电机不接电，串口观察霍尔状态，慢慢转一圈记下顺序，
 * 按顺序填进这个数组即可，例如实测 5,4,6,2,3,1 就改成 {5,4,6,2,3,1}。
 *
 * 若填对了仍然抖动，通常是电机三根相线顺序不对 —— 任意对调两根相线再试。
 */
static const uint8_t HALL_SEQ[6] = { 1, 2, 3, 4, 5, 6 };

static volatile uint8_t  g_hall         = 0;
static volatile uint32_t g_last_edge_us = 0;
static volatile uint32_t g_last_edge_ms = 0;
static volatile uint16_t g_last_dt_us   = 1000;
static volatile int16_t  g_rpm_f        = 0;
static uint32_t          g_rpm_calc_ms  = 0;

/* ---------------- 初始化 ---------------- */

void hall_init(void)
{
    GPIO_InitTypeDef gpio;
    EXTI_InitTypeDef exti;
    NVIC_InitTypeDef nvic;
    TIM_TimeBaseInitTypeDef tb;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    /* 霍尔输入：上拉（霍尔多为开漏输出） */
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin  = HALL_U_PIN | HALL_V_PIN | HALL_W_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOB, &gpio);

    /* PB6/PB7/PB8 -> EXTI6/7/8，双边沿触发 */
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOB, GPIO_PinSource6);
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOB, GPIO_PinSource7);
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOB, GPIO_PinSource8);

    EXTI_StructInit(&exti);
    exti.EXTI_Line    = EXTI_Line6 | EXTI_Line7 | EXTI_Line8;
    exti.EXTI_Mode    = EXTI_Mode_Interrupt;
    exti.EXTI_Trigger = EXTI_Trigger_Rising_Falling;
    exti.EXTI_LineCmd = ENABLE;
    EXTI_Init(&exti);

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    nvic.NVIC_IRQChannel                   = HALL_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 0;   /* 换相优先级最高 */
    nvic.NVIC_IRQChannelSubPriority        = 0;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    /* TIM2：1 MHz 自由计数，测量霍尔间隔（16 位，65 ms 溢出） */
    tb.TIM_Prescaler         = 71;      /* 72 MHz / 72 = 1 MHz */
    tb.TIM_CounterMode       = TIM_CounterMode_Up;
    tb.TIM_Period            = 0xFFFF;
    tb.TIM_ClockDivision     = TIM_CKD_DIV1;
    tb.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM2, &tb);
    TIM_Cmd(TIM2, ENABLE);

    g_hall         = hall_state();
    g_last_edge_us = TIM_GetCounter(TIM2);
    g_last_edge_ms = millis();
}

/* ---------------- 状态读取 ---------------- */

uint8_t hall_state(void)
{
    uint8_t u = GPIO_ReadInputDataBit(HALL_U_PORT, HALL_U_PIN) ? 1 : 0;
    uint8_t v = GPIO_ReadInputDataBit(HALL_V_PORT, HALL_V_PIN) ? 1 : 0;
    uint8_t w = GPIO_ReadInputDataBit(HALL_W_PORT, HALL_W_PIN) ? 1 : 0;

    return (uint8_t)((u << 2) | (v << 1) | w);   /* 1~6，0/7 非法 */
}

int8_t hall_to_step(uint8_t hall)
{
    uint8_t i;

    if (hall < 1 || hall > 6) return -1;

    for (i = 0; i < 6; i++) {
        if (HALL_SEQ[i] == hall) return (int8_t)i;
    }
    return -1;
}

/* ---------------- 中断 ---------------- */

void HALL_IRQ_HANDLER(void)
{
    uint32_t now_us;
    uint16_t dt;

    if (EXTI_GetITStatus(EXTI_Line6) != RESET) EXTI_ClearITPendingBit(EXTI_Line6);
    if (EXTI_GetITStatus(EXTI_Line7) != RESET) EXTI_ClearITPendingBit(EXTI_Line7);
    if (EXTI_GetITStatus(EXTI_Line8) != RESET) EXTI_ClearITPendingBit(EXTI_Line8);

    now_us = TIM_GetCounter(TIM2);
    dt     = (uint16_t)(now_us - g_last_edge_us);

    /* 去抖：间隔 < 100 us 视为干扰（4000 rpm 时约 357 us，不会误杀） */
    if (dt < 100) return;

    /* 超过 50 ms 认为刚从静止起步，限幅避免转速被算成天文数字 */
    if (dt > 50000) dt = 50000;

    g_last_dt_us   = dt;
    g_last_edge_us = now_us;
    g_last_edge_ms = millis();

    g_hall = hall_state();

    bldc_on_hall(g_hall);
}

/* ---------------- 测速 ---------------- */

int16_t hall_rpm(void)
{
    uint32_t now = millis();
    uint32_t dt_us;
    int32_t  rpm;

    if (now == g_rpm_calc_ms) return g_rpm_f;   /* 每 1 ms 只算一次 */
    g_rpm_calc_ms = now;

    /* 200 ms 没有霍尔变化 -> 认为停转 */
    if ((now - g_last_edge_ms) > 200) {
        g_rpm_f = 0;
        return 0;
    }

    dt_us = g_last_dt_us;
    if (dt_us < 50) dt_us = 50;

    /* 每 60° 电角度一个间隔：
     *   rpm = 60 / (6 * 极对数 * dt)
     *   dt 单位 us -> rpm = 10e6 / (极对数 * dt)
     */
    rpm = (int32_t)(10000000u / ((uint32_t)MOTOR_POLE_PAIRS * dt_us));

    /* 一阶滤波，避免显示跳动 */
    g_rpm_f = (int16_t)(g_rpm_f + ((int16_t)rpm - g_rpm_f) / 4);

    return g_rpm_f;
}
