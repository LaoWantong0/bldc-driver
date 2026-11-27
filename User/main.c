#include "board.h"
#include "bldc.h"
#include "hall.h"
#include "adc_sense.h"
#include "serial.h"
#include "proto.h"

static volatile uint32_t g_ms = 0;

void SysTick_Handler(void)
{
    g_ms++;
}

uint32_t millis(void)
{
    return g_ms;
}

static void board_gpio_init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_GPIOC | RCC_APB2Periph_AFIO, ENABLE);

    GPIO_StructInit(&gpio);

    /* DRV8313 EN1~EN3：推挽输出，初始全低（三相悬空） */
    gpio.GPIO_Pin   = DRV_EN1_PIN | DRV_EN2_PIN | DRV_EN3_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DRV_EN1_PORT, &gpio);

    /* nFAULT：上拉输入 */
    gpio.GPIO_Pin  = DRV_NFAULT_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(DRV_NFAULT_PORT, &gpio);

    /* 状态灯：推挽输出，默认灭 */
    gpio.GPIO_Pin  = LED_PIN;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(LED_PORT, &gpio);
    LED_OFF();
}

int main(void)
{
    uint32_t last_ctrl_ms = 0;
    uint32_t last_tlm_ms  = 0;

    SysTick_Config(SystemCoreClock / 1000);   /* 1 ms */

    board_gpio_init();
    serial_init();
    adc_sense_init();      /* 内部做电流零点校准，此时电机必须停转 */
    bldc_init();
    hall_init();

    proto_send_text("BLDC ready\r\n");

    while (1) {
        uint32_t now = millis();

        proto_poll();      /* 解析上位机命令（非阻塞） */

        /* 1 ms 控制节拍：速度环 + 限流 + 堵转检测 */
        if (now != last_ctrl_ms) {
            last_ctrl_ms = now;
            bldc_tick_1ms(adc_current_ma(), adc_vbus_mv());
        }

        /* 50 Hz 遥测上报 */
        if ((now - last_tlm_ms) >= 20) {
            last_tlm_ms = now;
            proto_send_telemetry(adc_vbus_mv(),
                                 adc_current_ma(),
                                 bldc_rpm(),
                                 bldc_duty(),
                                 hall_state(),
                                 bldc_fault());
            LED_TOGGLE();
        }
    }
}
