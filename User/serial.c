#include "serial.h"

#define RX_BUF_SIZE 256

static volatile uint8_t  g_rx_buf[RX_BUF_SIZE];
static volatile uint16_t g_rx_head = 0;   /* 中断写 */
static volatile uint16_t g_rx_tail = 0;   /* 主循环读 */

void SERIAL_IRQ_HANDLER(void)
{
    if (USART_GetITStatus(SERIAL_USART, USART_IT_RXNE) != RESET) {
        uint8_t data = (uint8_t)USART_ReceiveData(SERIAL_USART);
        uint16_t next = (uint16_t)((g_rx_head + 1) % RX_BUF_SIZE);

        if (next != g_rx_tail) {          /* 满了就丢弃新数据 */
            g_rx_buf[g_rx_head] = data;
            g_rx_head = next;
        }
        USART_ClearITPendingBit(SERIAL_USART, USART_IT_RXNE);
    }

    /* 溢出错误：读 SR 再读 DR 清标志，否则会一直进中断 */
    if (USART_GetFlagStatus(SERIAL_USART, USART_FLAG_ORE) != RESET) {
        (void)USART_ReceiveData(SERIAL_USART);
    }
}

void serial_init(void)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef nvic;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

    /* PA2 = TX（复用推挽），PA3 = RX（上拉输入） */
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin   = SERIAL_TX_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(SERIAL_TX_PORT, &gpio);

    gpio.GPIO_Pin  = SERIAL_RX_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(SERIAL_RX_PORT, &gpio);

    USART_StructInit(&usart);
    usart.USART_BaudRate            = SERIAL_BAUD;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(SERIAL_USART, &usart);

    USART_ITConfig(SERIAL_USART, USART_IT_RXNE, ENABLE);

    nvic.NVIC_IRQChannel                   = SERIAL_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority        = 0;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    USART_Cmd(SERIAL_USART, ENABLE);
}

uint8_t serial_read_byte(uint8_t *byte)
{
    if (g_rx_head == g_rx_tail) return 0;

    *byte = g_rx_buf[g_rx_tail];
    g_rx_tail = (uint16_t)((g_rx_tail + 1) % RX_BUF_SIZE);
    return 1;
}

void serial_write(const uint8_t *data, uint16_t len)
{
    uint16_t i;

    for (i = 0; i < len; i++) {
        while (USART_GetFlagStatus(SERIAL_USART, USART_FLAG_TXE) == RESET);
        USART_SendData(SERIAL_USART, data[i]);
    }
    while (USART_GetFlagStatus(SERIAL_USART, USART_FLAG_TC) == RESET);
}

void serial_write_str(const char *s)
{
    while (*s) {
        while (USART_GetFlagStatus(SERIAL_USART, USART_FLAG_TXE) == RESET);
        USART_SendData(SERIAL_USART, (uint8_t)*s++);
    }
}
