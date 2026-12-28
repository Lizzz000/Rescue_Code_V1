#ifndef UART_TEST_MAIN_H
#define UART_TEST_MAIN_H
/* 只为 test_bsp_usart.c 和同一测试目标中的 bsp_usart.c 模拟寄存器。 */
#ifndef BSP_UART_HOST_TEST
#error "The UART register stub must only be included by the host test target"
#endif
#include <stdint.h>

typedef struct { volatile uint32_t SR, DR, BRR, CR1, CR2, CR3; } USART_TypeDef;
extern USART_TypeDef mock1, mock6;
#define USART1 (&mock1)
#define USART6 (&mock6)
#define USART_CR1_UE (1U << 13)
#define USART_CR1_TE (1U << 3)
#define USART_CR1_RE (1U << 2)
#define USART_CR1_IDLEIE (1U << 4)
#define USART_CR1_RXNEIE (1U << 5)
#define USART_CR1_TXEIE (1U << 7)
#define USART_CR1_PEIE (1U << 8)
#define USART_CR3_EIE 1U
#define USART_CR3_DMAR (1U << 6)
#define USART_CR3_DMAT (1U << 7)
#define USART_SR_PE 1U
#define USART_SR_FE (1U << 1)
#define USART_SR_NE (1U << 2)
#define USART_SR_ORE (1U << 3)
#define USART_SR_IDLE (1U << 4)
#define USART_SR_RXNE (1U << 5)
#define USART_SR_TC (1U << 6)
#define USART_SR_TXE (1U << 7)
typedef struct { volatile uint32_t LISR, HISR, LIFCR, HIFCR; } DMA_TypeDef;
typedef struct
{
    volatile uint32_t CR, NDTR;
    volatile uintptr_t PAR, M0AR;
    volatile uint32_t FCR;
} DMA_Stream_TypeDef;
extern DMA_TypeDef dma;
extern DMA_Stream_TypeDef rx, tx;
DMA_Stream_TypeDef *mock_rx_stream(void);
#define DMA2 (&dma)
#define DMA2_Stream2 mock_rx_stream()
#define DMA2_Stream7 (&tx)
#define DMA_SxCR_EN 1U
#define DMA_SxCR_DMEIE (1U << 1)
#define DMA_SxCR_TEIE (1U << 2)
#define DMA_SxCR_HTIE (1U << 3)
#define DMA_SxCR_TCIE (1U << 4)
#define DMA_SxCR_DIR_0 (1U << 6)
#define DMA_SxCR_CIRC (1U << 8)
#define DMA_SxCR_MINC (1U << 10)
#define DMA_SxCR_PL_1 (1U << 17)
#define DMA_SxCR_CHSEL_2 (4U << 25)
#define DMA_SxFCR_FEIE (1U << 7)
#define DMA_LISR_FEIF2 (1U << 16)
#define DMA_LISR_DMEIF2 (1U << 18)
#define DMA_LISR_TEIF2 (1U << 19)
#define DMA_LISR_HTIF2 (1U << 20)
#define DMA_LISR_TCIF2 (1U << 21)
#define DMA_HISR_FEIF7 (1U << 22)
#define DMA_HISR_DMEIF7 (1U << 24)
#define DMA_HISR_TEIF7 (1U << 25)
#define DMA_HISR_HTIF7 (1U << 26)
#define DMA_HISR_TCIF7 (1U << 27)

#define __NVIC_PRIO_BITS 4U
extern uint32_t basepri;
void mock_restore_priority(uint32_t saved);
#define __get_BASEPRI() basepri
#define __set_BASEPRI_MAX(value) do {if (!basepri || basepri > (value)) basepri = (value);} while (0)
#define __set_BASEPRI(value) mock_restore_priority(value)
#define __DMB() __asm__ __volatile__("" ::: "memory")
typedef struct {uint32_t Pin, Mode, Pull, Speed, Alternate;} GPIO_InitTypeDef;
enum {GPIOA, GPIOB, GPIOG, GPIO_PIN_9, GPIO_PIN_7, GPIO_PIN_14, GPIO_MODE_AF_PP,
      GPIO_PULLUP, GPIO_SPEED_FREQ_VERY_HIGH, GPIO_AF7_USART1, GPIO_AF8_USART6,
      USART1_IRQn, USART6_IRQn, DMA2_Stream2_IRQn, DMA2_Stream7_IRQn, IRQ_COUNT};
extern uint32_t priorities[IRQ_COUNT], enabled[IRQ_COUNT];
#define __HAL_RCC_GPIOA_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOB_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOG_CLK_ENABLE() ((void)0)
#define __HAL_RCC_USART6_CLK_ENABLE() ((void)0)
#define __HAL_RCC_USART1_CLK_ENABLE() ((void)0)
#define __HAL_RCC_DMA2_CLK_ENABLE() ((void)0)
#define HAL_RCC_GetPCLK2Freq() 84000000U
#define HAL_GPIO_Init(p,g) do {(void)(p); (void)(g);} while (0)
#define HAL_NVIC_SetPriority(i,p,s) (priorities[(i)] = (p))
#define HAL_NVIC_EnableIRQ(i) (enabled[(i)] = 1U)
void USART1_IRQHandler(void);
void USART6_IRQHandler(void);
void DMA2_Stream2_IRQHandler(void);
void DMA2_Stream7_IRQHandler(void);
#endif
