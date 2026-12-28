#include "bsp_usart.h"
#include "main.h"

#include <string.h>

#define JETSON_BAUD 921600U
#define RX_ERRORS (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)
#define MIRROR_BURST_BYTES 36U

/* 单生产者、单消费者。8 位下标自然回绕，留一格区分满和空。 */
static volatile uint8_t rx_data[UINT8_MAX + 1U];
static volatile uint8_t rx_head;
static volatile uint8_t rx_tail;
static volatile bool rx_lost;

typedef struct
{
    uint8_t data[256];
    volatile size_t size;
    volatile size_t index;
} UartTx;

static UartTx jetson_tx;
static UartTx debug_tx;
/* 队列只由 TIM3 访问。USART6 中断仅消费已复制到 debug_tx 的分段。 */
static uint8_t mirror_pending[sizeof(debug_tx.data)];
static size_t mirror_len;
static bool mirror_gap;

void bsp_usart_init(void)
{
    GPIO_InitTypeDef pins = {0};
    mirror_len = 0U;
    mirror_gap = false;
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();
    __HAL_RCC_USART6_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();

    /* 大疆 C 板四针 UART1，PA9 发，PB7 收。 */
    pins.Pin = GPIO_PIN_9;
    pins.Mode = GPIO_MODE_AF_PP;
    pins.Pull = GPIO_PULLUP;
    pins.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    pins.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &pins);
    pins.Pin = GPIO_PIN_7;
    HAL_GPIO_Init(GPIOB, &pins);

    /* USART6 只向 DAP-Link 镜像遥测，不接收控制帧。 */
    pins.Pin = GPIO_PIN_14;
    pins.Alternate = GPIO_AF8_USART6;
    HAL_GPIO_Init(GPIOG, &pins);

    /* APB2，16 倍过采样，8N1。84 MHz 时 BRR = 91。 */
    USART1->CR1 = 0U;
    USART1->CR2 = 0U;
    USART1->CR3 = 0U;
    USART1->BRR = (HAL_RCC_GetPCLK2Freq() + JETSON_BAUD / 2U) / JETSON_BAUD;
    HAL_NVIC_SetPriority(USART1_IRQn, 0U, 0U);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    USART6->CR1 = 0U;
    USART6->CR2 = 0U;
    USART6->CR3 = 0U;
    USART6->BRR = USART1->BRR;
    HAL_NVIC_SetPriority(USART6_IRQn, 1U, 0U);
    HAL_NVIC_EnableIRQ(USART6_IRQn);
    USART6->CR1 = USART_CR1_UE | USART_CR1_TE;
    USART1->CR1 = USART_CR1_UE | USART_CR1_RE | USART_CR1_TE | USART_CR1_RXNEIE;
}

size_t bsp_usart_read(uint8_t *dst, size_t capacity)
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
        return BSP_USART_RX_LOST;
    }
    return count;
}

static void start_tx(USART_TypeDef *uart, UartTx *tx, const uint8_t *src, size_t size)
{
    memcpy(tx->data, src, size);
    tx->size = size;
    tx->index = 0U;
    __DMB();
    uart->CR1 |= USART_CR1_TXEIE;
}

bool bsp_usart_write(const uint8_t *src, size_t size)
{
    if (size == 0U || size > sizeof(jetson_tx.data) || (USART1->CR1 & USART_CR1_TXEIE) != 0U)
    {
        return false;
    }
    start_tx(USART1, &jetson_tx, src, size);
    /* 调试口积压时只丢整批新数据，绝不反压主串口。 */
    if (size <= sizeof(mirror_pending) - mirror_len)
    {
        memcpy(mirror_pending + mirror_len, src, size);
        mirror_len += size;
    }
    return true;
}

void bsp_usart_debug_tick(void)
{
    /* DAPLink 在 70 字节连续突发的 64 字节边界附近偶有丢字节。
     * 常规轮帧 36 B 和遥测 34 B 分两次发，起始时刻至少相隔两个控制拍。 */
    if (mirror_gap)
    {
        mirror_gap = false;
        return;
    }
    if (!mirror_len || (USART6->CR1 & USART_CR1_TXEIE) != 0U) {return;}
    const size_t n = mirror_len < MIRROR_BURST_BYTES ? mirror_len : MIRROR_BURST_BYTES;
    start_tx(USART6, &debug_tx, mirror_pending, n);
    mirror_len -= n;
    if (mirror_len) {memmove(mirror_pending, mirror_pending + n, mirror_len);}
    mirror_gap = true;
}

static void send_next(USART_TypeDef *uart, UartTx *tx)
{
    uart->DR = tx->data[tx->index++];
    if (tx->index == tx->size)
    {
        uart->CR1 &= ~USART_CR1_TXEIE;
    }
}

void USART6_IRQHandler(void)
{
    if ((USART6->SR & USART_SR_TXE) != 0U && (USART6->CR1 & USART_CR1_TXEIE) != 0U)
    {
        send_next(USART6, &debug_tx);
    }
}

void USART1_IRQHandler(void)
{
    const uint32_t status = USART1->SR;
    if ((status & (USART_SR_RXNE | RX_ERRORS)) != 0U)
    {
        /* STM32F4 依次读取 SR 和 DR 清接收错误。 */
        const uint8_t byte = (uint8_t)USART1->DR;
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
    if ((status & USART_SR_TXE) != 0U && (USART1->CR1 & USART_CR1_TXEIE) != 0U)
    {
        send_next(USART1, &jetson_tx);
    }
}
