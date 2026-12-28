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
#define USART_CR1_RXNEIE (1U << 5)
#define USART_CR1_TXEIE (1U << 7)
#define USART_SR_PE 1U
#define USART_SR_FE (1U << 1)
#define USART_SR_NE (1U << 2)
#define USART_SR_ORE (1U << 3)
#define USART_SR_RXNE (1U << 5)
#define USART_SR_TC (1U << 6)
#define USART_SR_TXE (1U << 7)
#define __DMB() __asm__ __volatile__("" ::: "memory")
typedef struct {uint32_t Pin, Mode, Pull, Speed, Alternate;} GPIO_InitTypeDef;
enum {GPIOA, GPIOB, GPIOG, GPIO_PIN_9, GPIO_PIN_7, GPIO_PIN_14, GPIO_MODE_AF_PP,
      GPIO_PULLUP, GPIO_SPEED_FREQ_VERY_HIGH, GPIO_AF7_USART1, GPIO_AF8_USART6,
      USART1_IRQn, USART6_IRQn};
#define __HAL_RCC_GPIOA_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOB_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOG_CLK_ENABLE() ((void)0)
#define __HAL_RCC_USART6_CLK_ENABLE() ((void)0)
#define __HAL_RCC_USART1_CLK_ENABLE() ((void)0)
#define HAL_RCC_GetPCLK2Freq() 84000000U
#define HAL_GPIO_Init(p,g) do {(void)(p); (void)(g);} while (0)
#define HAL_NVIC_SetPriority(i,p,s) ((void)0)
#define HAL_NVIC_EnableIRQ(i) ((void)0)
void USART1_IRQHandler(void);
void USART6_IRQHandler(void);
#endif
