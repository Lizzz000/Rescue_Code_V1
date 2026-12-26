#include "jetson_uart.h"
#include "main.h"

#include <string.h>

#define JETSON_BAUD 921600U
#define RX_ERRORS (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)

/* 单生产者、单消费者。8 位下标自然回绕，留一格区分满和空。 */
static volatile uint8_t rx_data[UINT8_MAX + 1U];
static volatile uint8_t rx_head;
static volatile uint8_t rx_tail;
static volatile bool rx_lost;

static uint8_t tx_data[256];
static size_t tx_size;
static size_t tx_index;

void jetson_uart_init(void)
{
    GPIO_InitTypeDef pins = {0};
    __HAL_RCC_GPIOG_CLK_ENABLE();
    __HAL_RCC_USART6_CLK_ENABLE();

    /* 大疆 C 板三针 UART6，PG14 发，PG9 收。 */
    pins.Pin = GPIO_PIN_14 | GPIO_PIN_9;
    pins.Mode = GPIO_MODE_AF_PP;
    pins.Pull = GPIO_PULLUP;
    pins.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    pins.Alternate = GPIO_AF8_USART6;
    HAL_GPIO_Init(GPIOG, &pins);

    /* APB2，16 倍过采样，8N1。84 MHz 时 BRR = 91。 */
    USART6->CR1 = 0U;
    USART6->CR2 = 0U;
    USART6->CR3 = 0U;
    USART6->BRR = (HAL_RCC_GetPCLK2Freq() + JETSON_BAUD / 2U) / JETSON_BAUD;
    HAL_NVIC_SetPriority(USART6_IRQn, 0U, 0U);
    HAL_NVIC_EnableIRQ(USART6_IRQn);
    USART6->CR1 = USART_CR1_UE | USART_CR1_RE | USART_CR1_TE | USART_CR1_RXNEIE;
}

size_t jetson_uart_read(uint8_t *dst, size_t capacity)
{
    uint8_t tail = rx_tail;
    const uint8_t head = rx_head;
    size_t count = 0U;
    while (tail != head && count < capacity)
    {
        dst[count++] = rx_data[tail++];
    }
    rx_tail = tail;
    if (rx_lost)
    {
        /* 中断在丢帧标记清除前不再写入，避免跨越错误拼接控制指令。 */
        rx_tail = rx_head;
        rx_lost = false;
        return JETSON_UART_RX_LOST;
    }
    return count;
}

bool jetson_uart_write(const uint8_t *src, size_t size)
{
    if (size == 0U || size > sizeof(tx_data) || (USART6->CR1 & USART_CR1_TXEIE) != 0U)
    {
        return false;
    }
    memcpy(tx_data, src, size);
    tx_size = size;
    tx_index = 0U;
    __DMB();
    USART6->CR1 |= USART_CR1_TXEIE;
    return true;
}

void USART6_IRQHandler(void)
{
    const uint32_t status = USART6->SR;
    if ((status & (USART_SR_RXNE | RX_ERRORS)) != 0U)
    {
        /* STM32F4 依次读取 SR 和 DR 清接收错误。 */
        const uint8_t byte = (uint8_t)USART6->DR;
        const uint8_t next = (uint8_t)(rx_head + 1U);
        if ((status & RX_ERRORS) != 0U || next == rx_tail)
        {
            rx_lost = true;
        }
        else if (!rx_lost)
        {
            rx_data[rx_head] = byte;
            rx_head = next;
        }
    }
    if ((status & USART_SR_TXE) != 0U && (USART6->CR1 & USART_CR1_TXEIE) != 0U)
    {
        USART6->DR = tx_data[tx_index++];
        if (tx_index == tx_size)
        {
            USART6->CR1 &= ~USART_CR1_TXEIE;
        }
    }
}
