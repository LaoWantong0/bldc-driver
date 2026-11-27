#include "bldc.h"
#include "hall.h"

/* ---------------- 六步换相表 ----------------
 * 每一步：一相 PWM、一相 LOW、一相悬空(HIZ)。
 * 顺序 0→1→2→3→4→5 对应正转 360° 电角度。
 */
static const uint8_t STEP_TABLE[6][3] = {
    /*  A        B        C     */
    { PHASE_PWM, PHASE_LOW, PHASE_HIZ },   /* 0 */
    { PHASE_PWM, PHASE_HIZ, PHASE_LOW },   /* 1 */
    { PHASE_HIZ, PHASE_PWM, PHASE_LOW },   /* 2 */
    { PHASE_LOW, PHASE_PWM, PHASE_HIZ },   /* 3 */
    { PHASE_LOW, PHASE_HIZ, PHASE_PWM },   /* 4 */
    { PHASE_HIZ, PHASE_LOW, PHASE_PWM }    /* 5 */
};

static GPIO_TypeDef *const EN_PORT[3] = { DRV_EN1_PORT, DRV_EN2_PORT, DRV_EN3_PORT };
static const uint16_t       EN_PIN [3] = { DRV_EN1_PIN,  DRV_EN2_PIN,  DRV_EN3_PIN  };

static volatile uint8_t  g_mode      = CTRL_STOP;
static volatile uint16_t g_duty      = 0;      /* 0 ~ DUTY_MAX */
static uint16_t          g_ccr       = 0;
static uint8_t           g_step      = 0;
static uint8_t           g_reverse   = 0;
static volatile uint8_t  g_fault     = 0;

static int16_t  g_target_rpm = 0;
static int32_t  g_integ      = 0;
static uint32_t g_last_hall_ms = 0;
static uint8_t  g_hall_seen  = 0;

/* ---------------- 底层：PWM / 使能 ---------------- */

static void set_ccr(uint8_t ch, uint16_t ccr)
{
    switch (ch) {
    case 0: TIM_SetCompare1(TIM1, ccr); break;
    case 1: TIM_SetCompare2(TIM1, ccr); break;
    default: TIM_SetCompare3(TIM1, ccr); break;
    }
}

static void apply_phase(uint8_t ch, uint8_t st)
{
    if (st == PHASE_HIZ) {
        /* 先拉低 EN，再改占空比，避免切换瞬间直通 */
        GPIO_ResetBits(EN_PORT[ch], EN_PIN[ch]);
        set_ccr(ch, 0);
    } else if (st == PHASE_LOW) {
        GPIO_ResetBits(EN_PORT[ch], EN_PIN[ch]);
        set_ccr(ch, 0);
        GPIO_SetBits(EN_PORT[ch], EN_PIN[ch]);
    } else {
        set_ccr(ch, g_ccr);
        GPIO_SetBits(EN_PORT[ch], EN_PIN[ch]);
    }
}

static void apply_step(uint8_t step)
{
    step %= 6;
    apply_phase(0, STEP_TABLE[step][0]);
    apply_phase(1, STEP_TABLE[step][1]);
    apply_phase(2, STEP_TABLE[step][2]);
}

static void set_fault(uint8_t bit)
{
    g_fault |= bit;
    bldc_stop();
}

/* ---------------- 初始化 ---------------- */

void bldc_init(void)
{
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef tb;
    TIM_OCInitTypeDef oc;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_TIM1, ENABLE);

    /* PWM 引脚：PA8 / PA9 / PA10 复用推挽 */
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin   = DRV_IN1_PIN | DRV_IN2_PIN | DRV_IN3_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    /* EN 引脚：推挽输出，初始全低 */
    gpio.GPIO_Pin  = DRV_EN1_PIN | DRV_EN2_PIN | DRV_EN3_PIN;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOB, &gpio);
    GPIO_ResetBits(GPIOB, DRV_EN1_PIN | DRV_EN2_PIN | DRV_EN3_PIN);

    /* TIM1：20 kHz，边沿对齐 */
    tb.TIM_Prescaler         = 0;
    tb.TIM_CounterMode       = TIM_CounterMode_Up;
    tb.TIM_Period            = PWM_ARR;
    tb.TIM_ClockDivision     = TIM_CKD_DIV1;
    tb.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM1, &tb);

    TIM_OCStructInit(&oc);
    oc.TIM_OCMode      = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_Pulse       = 0;
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    TIM_OC1Init(TIM1, &oc);
    TIM_OC2Init(TIM1, &oc);
    TIM_OC3Init(TIM1, &oc);

    TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_OC3PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM1, ENABLE);

    TIM_Cmd(TIM1, ENABLE);
    TIM_CtrlPWMOutputs(TIM1, ENABLE);   /* 高级定时器必须开 */

    g_mode  = CTRL_STOP;
    g_duty  = 0;
    g_fault = 0;
}

/* ---------------- 对外接口 ---------------- */

void bldc_start(void)
{
    if (g_fault) return;
    g_mode = CTRL_OPEN_DUTY;
    g_integ = 0;
    g_last_hall_ms = millis();
    g_hall_seen = 0;
    apply_step(g_step);
}

void bldc_stop(void)
{
    g_mode = CTRL_STOP;
    g_duty = 0;
    g_ccr  = 0;
    g_integ = 0;
    /* 三相全部悬空 */
    GPIO_ResetBits(EN_PORT[0], EN_PIN[0]);
    GPIO_ResetBits(EN_PORT[1], EN_PIN[1]);
    GPIO_ResetBits(EN_PORT[2], EN_PIN[2]);
    set_ccr(0, 0);
    set_ccr(1, 0);
    set_ccr(2, 0);
}

void bldc_set_dir(uint8_t reverse)
{
    g_reverse = reverse ? 1 : 0;
}

void bldc_set_duty(uint16_t duty)
{
    uint8_t running = (g_mode != CTRL_STOP);

    if (duty > DUTY_MAX) duty = DUTY_MAX;
    g_duty = duty;
    g_ccr  = (uint32_t)duty * PWM_ARR / DUTY_MAX;
    if (g_mode == CTRL_SPEED) g_mode = CTRL_OPEN_DUTY;
    if (running) apply_step(g_step);   /* 停机状态下只记录，不使能 */
}

void bldc_set_speed(int16_t rpm)
{
    if (rpm < 0) { g_reverse = 1; rpm = (int16_t)(-rpm); }
    if (rpm > SPEED_RPM_MAX) rpm = SPEED_RPM_MAX;
    if (rpm > 0 && rpm < SPEED_RPM_MIN) rpm = SPEED_RPM_MIN;

    g_target_rpm = rpm;
    g_integ = 0;
    if (rpm == 0) {
        bldc_stop();
        return;
    }
    g_mode = CTRL_SPEED;
    g_last_hall_ms = millis();
    g_hall_seen = 0;
    apply_step(g_step);                /* 先给一个初始相，等霍尔中断接手 */
}

void bldc_clear_fault(void)
{
    g_fault = 0;
    g_mode  = CTRL_STOP;
    g_duty  = 0;
    g_ccr   = 0;
}

/* 霍尔中断里调用：根据霍尔状态换相 */
void bldc_on_hall(uint8_t hall)
{
    int8_t step;

    if (g_mode == CTRL_STOP || g_fault) return;

    step = hall_to_step(hall);
    if (step < 0) return;                 /* 非法状态（0/7），忽略 */

    if (g_reverse) step = (int8_t)((6 - step) % 6);

    g_step = (uint8_t)step;
    apply_step(g_step);

    g_last_hall_ms = millis();
    g_hall_seen = 1;
}

/* 1 ms 周期：保护 + 速度环 */
void bldc_tick_1ms(uint16_t current_ma, uint16_t vbus_mv)
{
    /* 1) 驱动芯片报错 */
    if (GPIO_ReadInputDataBit(DRV_NFAULT_PORT, DRV_NFAULT_PIN) == Bit_RESET) {
        set_fault(FAULT_DRV_NFAULT);
        return;
    }

    /* 2) 母线过压 / 欠压 */
    if (g_mode != CTRL_STOP && vbus_mv > 1000) {
        if (vbus_mv > VBUS_MAX_MV) { set_fault(FAULT_OVERVOLT); return; }
        if (vbus_mv < VBUS_MIN_MV) { set_fault(FAULT_UNDERVOLT); return; }
    }

    /* 3) 硬过流：直接停机 */
    if (g_mode != CTRL_STOP && current_ma > CURRENT_HARD_MA) {
        set_fault(FAULT_OVERCURRENT);
        return;
    }

    /* 4) 软限流：逐步降低占空比 */
    if (g_mode != CTRL_STOP && current_ma > CURRENT_LIMIT_MA) {
        if (g_duty > 20) g_duty -= 20; else g_duty = 0;
        g_ccr = (uint32_t)g_duty * PWM_ARR / DUTY_MAX;
        if (g_mode == CTRL_SPEED && g_integ > 0) g_integ -= 2000;
        apply_step(g_step);
        return;   /* 限流期间不跑速度环 */
    }

    /* 5) 堵转：有输出但霍尔长时间不变化 */
    if (g_mode != CTRL_STOP && g_duty > 50) {
        if ((millis() - g_last_hall_ms) > STALL_TIMEOUT_MS) {
            set_fault(FAULT_STALL);
            return;
        }
    }

    /* 6) 速度环 */
    if (g_mode == CTRL_SPEED) {
        int32_t err = (int32_t)g_target_rpm - (int32_t)bldc_rpm();
        int32_t out;

        g_integ += err;
        if (g_integ >  SPEED_I_LIMIT) g_integ =  SPEED_I_LIMIT;
        if (g_integ <  0)             g_integ =  0;

        out = ((int32_t)SPEED_KP * err) / 10 + ((int32_t)SPEED_KI * g_integ) / 1000;
        if (out > DUTY_MAX) out = DUTY_MAX;
        if (out < 0)        out = 0;

        g_duty = (uint16_t)out;
        g_ccr  = (uint32_t)g_duty * PWM_ARR / DUTY_MAX;
        apply_step(g_step);
    }
}

/* ---------------- 查询 ---------------- */

uint16_t bldc_duty(void)  { return g_duty; }
int16_t  bldc_rpm(void)   { return hall_rpm(); }
uint8_t  bldc_fault(void) { return g_fault; }
