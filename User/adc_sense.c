#include "adc_sense.h"

static uint16_t g_curr_offset = 2048;   /* ACS712 零点对应的 ADC 值，上电校准 */
static uint16_t g_curr_raw    = 0;
static uint16_t g_vbus_raw    = 0;
static uint16_t g_curr_ma     = 0;
static uint16_t g_vbus_mv     = 0;
static uint32_t g_last_ms     = 0;

static uint16_t adc_read(uint8_t channel)
{
    ADC_RegularChannelConfig(ADC1, channel, 1, ADC_SampleTime_55Cycles5);
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);
    while (ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC) == RESET) {
        /* 单次转换，等待时间 < 10 us */
    }
    return ADC_GetConversionValue(ADC1);
}

void adc_sense_init(void)
{
    GPIO_InitTypeDef gpio;
    ADC_InitTypeDef adc;
    uint32_t sum = 0;
    uint8_t i;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_ADC1, ENABLE);
    RCC_ADCCLKConfig(RCC_PCLK2_Div6);       /* 72/6 = 12 MHz（ADC 上限 14 MHz） */

    /* PA0 / PA1 模拟输入 */
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin  = GPIO_Pin_0 | GPIO_Pin_1;
    gpio.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_Init(GPIOA, &gpio);

    ADC_DeInit(ADC1);
    ADC_StructInit(&adc);
    adc.ADC_Mode               = ADC_Mode_Independent;
    adc.ADC_ScanConvMode       = DISABLE;
    adc.ADC_ContinuousConvMode = DISABLE;
    adc.ADC_ExternalTrigConv   = ADC_ExternalTrigConv_None;
    adc.ADC_DataAlign          = ADC_DataAlign_Right;
    adc.ADC_NbrOfChannel       = 1;
    ADC_Init(ADC1, &adc);

    ADC_Cmd(ADC1, ENABLE);

    /* ADC 校准（必须按顺序） */
    ADC_ResetCalibration(ADC1);
    while (ADC_GetResetCalibrationStatus(ADC1));
    ADC_StartCalibration(ADC1);
    while (ADC_GetCalibrationStatus(ADC1));

    /* 电流零点校准：此时电机必须停转（ACS712 输出 = VCC/2） */
    for (i = 0; i < 100; i++) {
        sum += adc_read(CURR_ADC_CHANNEL);
    }
    g_curr_offset = (uint16_t)(sum / 100);
    g_curr_raw = g_curr_offset;
    g_vbus_raw = adc_read(VBUS_ADC_CHANNEL);
    g_last_ms  = millis();
}

/* 每 1 ms 更新一次，避免主循环高频读取时抖动 */
static void adc_update(void)
{
    uint16_t raw;
    int32_t  mv;

    if (millis() == g_last_ms) return;
    g_last_ms = millis();

    raw = adc_read(CURR_ADC_CHANNEL);
    g_curr_raw = (uint16_t)((g_curr_raw * 3u + raw) / 4u);   /* 一阶滤波 */

    raw = adc_read(VBUS_ADC_CHANNEL);
    g_vbus_raw = (uint16_t)((g_vbus_raw * 3u + raw) / 4u);

    /* 电流：mV = (raw - offset) * Vref / 4095；mA = mV * 1000 / 185 */
    mv = ((int32_t)g_curr_raw - (int32_t)g_curr_offset) * ADC_VREF_MV / ADC_FULL_SCALE;
    mv = mv * 1000 / ACS712_MV_PER_A;
    if (mv < 0) mv = -mv;                       /* 只关心大小，方向由占空比决定 */
    if (mv > 20000) mv = 20000;
    g_curr_ma = (uint16_t)mv;

    /* 母线电压：分压还原 */
    mv = (int32_t)g_vbus_raw * ADC_VREF_MV / ADC_FULL_SCALE;
    mv = mv * VBUS_DIV_NUM / VBUS_DIV_DEN;
    if (mv > 60000) mv = 60000;
    g_vbus_mv = (uint16_t)mv;
}

uint16_t adc_current_ma(void)
{
    adc_update();
    return g_curr_ma;
}

uint16_t adc_vbus_mv(void)
{
    adc_update();
    return g_vbus_mv;
}
