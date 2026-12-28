#include "bsp_usart.h"
#include "main.h"

#include <string.h>

#define JETSON_BAUD 921600U
#define JETSON_IRQ_PRIO 4U
#define RX_ERRORS (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)
#define RX_DMA_ERRORS (DMA_LISR_TEIF2 | DMA_LISR_DMEIF2 | DMA_LISR_FEIF2)
#define RX_BOUNDARIES (DMA_LISR_HTIF2 | DMA_LISR_TCIF2)
#define TX_DMA_ERRORS (DMA_HISR_TEIF7 | DMA_HISR_DMEIF7 | DMA_HISR_FEIF7)
#define TX_FLAGS (TX_DMA_ERRORS | DMA_HISR_HTIF7 | DMA_HISR_TCIF7)
#define DMA_COMMON (DMA_SxCR_CHSEL_2 | DMA_SxCR_MINC | DMA_SxCR_TCIE | DMA_SxCR_TEIE | DMA_SxCR_DMEIE)
#define MIRROR_BURST_BYTES 36U
/* 每 10 ms 最多发送 5 段。常规 70 B 加诊断 74 B 占 4 段，余下 1 段可容纳 ACK。 */
#define MIRROR_PERIOD_BYTES (5U * MIRROR_BURST_BYTES)

/* DMA2 Stream2/7 Channel4。环地址取累计字节数的低 8 位，保留整圈计数检测覆盖。 */
static volatile uint8_t rx_data[UINT8_MAX + 1U];
static volatile uint32_t rx_head;
static uint32_t rx_tail;
static volatile bool rx_lost;
static uint8_t jetson_tx[256];
static volatile bool tx_busy;

typedef struct
{
    uint8_t data[MIRROR_BURST_BYTES];
    volatile size_t size;
    volatile size_t index;
} UartTx;

static UartTx debug_tx;
/* 队列只由主循环访问。USART6 中断仅消费已复制到 debug_tx 的分段。
 * 一个带诊断的周期可单独占用队首，后续主帧仍有原来的 256 B 空间。 */
static uint8_t mirror_pending[MIRROR_PERIOD_BYTES + sizeof(jetson_tx)];
static size_t mirror_len;
static size_t diagnostic_end; /* 队首至已接受的诊断批次末尾的剩余字节数 */
static bool mirror_gap;

/* 仅在 DMA 接收停用时清掉旧 DR，正常 IDLE 中断不能和 DMA 抢读。 */
static void start_rx(void)
{
    (void)USART1->SR;
    (void)USART1->DR;
    DMA2->LIFCR = RX_DMA_ERRORS | RX_BOUNDARIES;
    DMA2_Stream2->PAR = (uintptr_t)&USART1->DR;
    DMA2_Stream2->M0AR = (uintptr_t)rx_data;
    DMA2_Stream2->NDTR = sizeof(rx_data);
    DMA2_Stream2->FCR = DMA_SxFCR_FEIE;
    DMA2_Stream2->CR = DMA_COMMON | DMA_SxCR_PL_1 | DMA_SxCR_CIRC | DMA_SxCR_HTIE;
    rx_head = rx_tail = 0U;
    rx_lost = false;
    __DMB();
    DMA2_Stream2->CR |= DMA_SxCR_EN;
    USART1->CR3 |= USART_CR3_DMAR | USART_CR3_EIE;
    USART1->CR1 |= USART_CR1_IDLEIE | USART_CR1_PEIE;
}

void bsp_usart_init(void)
{
    GPIO_InitTypeDef pins = {0};
    mirror_len = 0U;
    diagnostic_end = 0U;
    mirror_gap = false;
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();
    __HAL_RCC_USART6_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();

    /* 大疆 C 板四针 UART1，PA9 发，PB7 收。 */
    pins.Pin = GPIO_PIN_9;
    pins.Mode = GPIO_MODE_AF_PP;
    pins.Pull = GPIO_PULLUP;
    pins.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    pins.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &pins);
    pins.Pin = GPIO_PIN_7;
    HAL_GPIO_Init(GPIOB, &pins);

    /* USART6 只向 DAP-Link 发送镜像和诊断，不接收控制帧。 */
    pins.Pin = GPIO_PIN_14;
    pins.Alternate = GPIO_AF8_USART6;
    HAL_GPIO_Init(GPIOG, &pins);

    /* APB2，16 倍过采样，8N1。84 MHz 时 BRR = 91。 */
    USART1->CR1 = 0U;
    USART1->CR2 = 0U;
    USART1->CR3 = 0U;
    USART1->BRR = (HAL_RCC_GetPCLK2Freq() + JETSON_BAUD / 2U) / JETSON_BAUD;
    DMA2_Stream2->CR &= ~DMA_SxCR_EN;
    DMA2_Stream7->CR &= ~DMA_SxCR_EN;
    DMA2->HIFCR = TX_FLAGS;
    tx_busy = false;
    rx_lost = true;
    if (!(DMA2_Stream2->CR & DMA_SxCR_EN)) {start_rx();}
    HAL_NVIC_SetPriority(DMA2_Stream2_IRQn, JETSON_IRQ_PRIO, 0U);
    HAL_NVIC_SetPriority(DMA2_Stream7_IRQn, JETSON_IRQ_PRIO, 0U);
    HAL_NVIC_SetPriority(USART1_IRQn, JETSON_IRQ_PRIO, 0U);
    HAL_NVIC_EnableIRQ(DMA2_Stream2_IRQn);
    HAL_NVIC_EnableIRQ(DMA2_Stream7_IRQn);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    USART6->CR1 = 0U;
    USART6->CR2 = 0U;
    USART6->CR3 = 0U;
    USART6->BRR = USART1->BRR;
    HAL_NVIC_SetPriority(USART6_IRQn, 5U, 0U);
    HAL_NVIC_EnableIRQ(USART6_IRQn);
    USART6->CR1 = USART_CR1_UE | USART_CR1_TE;
    USART1->CR1 |= USART_CR1_UE | USART_CR1_RE | USART_CR1_TE;
}

/* 串口和 DMA 同抢占级。主循环仅在读写共享游标和寄存器时屏蔽该级及以下。 */
static uint32_t lock_uart(void)
{
    const uint32_t saved = __get_BASEPRI();
    __set_BASEPRI_MAX(JETSON_IRQ_PRIO << (8U - __NVIC_PRIO_BITS));
    return saved;
}

static void sample_rx(bool uart_irq)
{
    const uint32_t status = USART1->SR;
    uint32_t flags = DMA2->LISR & (RX_DMA_ERRORS | RX_BOUNDARIES);
    if (flags) {DMA2->LIFCR = flags;}
    if (rx_lost) {return;}
    const uint8_t pos = (uint8_t)(sizeof(rx_data) - DMA2_Stream2->NDTR);
    /* 清 HT 和读 NDTR 之间也可能跨 TC。合并前后标志判丢，新事件留给下一次中断。 */
    flags |= DMA2->LISR;
    if (((status | USART1->SR) & RX_ERRORS) || (flags & RX_DMA_ERRORS) ||
        (flags & RX_BOUNDARIES) == RX_BOUNDARIES || !(DMA2_Stream2->CR & DMA_SxCR_EN))
    {
        USART1->CR1 &= ~(USART_CR1_IDLEIE | USART_CR1_PEIE);
        USART1->CR3 &= ~(USART_CR3_DMAR | USART_CR3_EIE);
        DMA2_Stream2->CR &= ~DMA_SxCR_EN;
        rx_lost = true;
        return;
    }
    const uint8_t delta = (uint8_t)(pos - rx_head);
    rx_head += delta;
    if (uart_irq && (status & USART_SR_IDLE))
    {
        /* F4 读 SR 后由 DMA 下一次读 DR 清 IDLE。暂时屏蔽，避免空闲时反复进中断。 */
        USART1->CR1 &= ~USART_CR1_IDLEIE;
    }
    else if ((delta || !(status & USART_SR_IDLE)) && !(USART1->CR1 & USART_CR1_IDLEIE))
    {
        USART1->CR1 |= USART_CR1_IDLEIE;
    }
}

void USART1_IRQHandler(void) {sample_rx(true);}
void DMA2_Stream2_IRQHandler(void) {sample_rx(false);}

static size_t rx_available(void)
{
    const uint32_t saved = lock_uart();
    sample_rx(false);
    size_t count = rx_head - rx_tail;
    if (rx_lost || count >= sizeof(rx_data))
    {
        /* 先丢弃旧批次再重启。EN 尚未清零时留到下一拍，不能卡在中断里。 */
        rx_tail = rx_head;
        if (rx_lost && !(DMA2_Stream2->CR & DMA_SxCR_EN)) {start_rx();}
        count = BSP_USART_RX_LOST;
    }
    __set_BASEPRI(saved);
    return count;
}

size_t bsp_usart_read(uint8_t *dst, size_t capacity)
{
    const size_t available = rx_available();
    if (available == BSP_USART_RX_LOST || !available) {return available;}
    const size_t count = available < capacity ? available : capacity;
    __DMB();
    for (size_t n = 0U; n < count; ++n) {dst[n] = rx_data[(uint8_t)(rx_tail + n)];}
    /* 复制期间 DMA 仍在写。提交消费游标前再次检查覆盖和错误，避免拼接残帧。 */
    __DMB();
    if (rx_available() == BSP_USART_RX_LOST) {return BSP_USART_RX_LOST;}
    rx_tail += count;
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
    if (!src || size == 0U || size > sizeof(jetson_tx) || tx_busy ||
        (DMA2_Stream7->CR & DMA_SxCR_EN))
    {
        return false;
    }
    memcpy(jetson_tx, src, size);
    const uint32_t saved = lock_uart();
    DMA2->HIFCR = TX_FLAGS;
    DMA2_Stream7->PAR = (uintptr_t)&USART1->DR;
    DMA2_Stream7->M0AR = (uintptr_t)jetson_tx;
    DMA2_Stream7->NDTR = size;
    DMA2_Stream7->FCR = DMA_SxFCR_FEIE;
    DMA2_Stream7->CR = DMA_COMMON | DMA_SxCR_DIR_0;
    tx_busy = true;
    __DMB();
    DMA2_Stream7->CR |= DMA_SxCR_EN;
    USART1->CR3 |= USART_CR3_DMAT;
    __set_BASEPRI(saved);
    /* 调试口积压时只丢整批新数据，绝不反压主串口。 */
    if (size <= sizeof(jetson_tx) - (mirror_len - diagnostic_end))
    {
        memcpy(mirror_pending + mirror_len, src, size);
        mirror_len += size;
    }
    return true;
}

bool bsp_usart_debug_write(const uint8_t *src, size_t size)
{
    /* 只允许一个未发完的诊断批次。超出本周期预算时整批跳过。 */
    if (!src || !size || diagnostic_end || (USART6->CR1 & USART_CR1_TXEIE) ||
        mirror_len > MIRROR_PERIOD_BYTES || size > MIRROR_PERIOD_BYTES - mirror_len)
    {
        return false;
    }
    memcpy(mirror_pending + mirror_len, src, size);
    mirror_len += size;
    diagnostic_end = mirror_len;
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
    diagnostic_end = diagnostic_end > n ? diagnostic_end - n : 0U;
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

void DMA2_Stream7_IRQHandler(void)
{
    const uint32_t flags = DMA2->HISR & TX_FLAGS;
    DMA2->HIFCR = flags;
    if (!(flags & (DMA_HISR_TCIF7 | TX_DMA_ERRORS))) {return;}
    USART1->CR3 &= ~USART_CR3_DMAT;
    DMA2_Stream7->CR &= ~DMA_SxCR_EN;
    tx_busy = false;
}
