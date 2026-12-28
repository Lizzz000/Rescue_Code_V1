#ifndef TEST_ADC_MAIN_H
#define TEST_ADC_MAIN_H
#ifndef BSP_ADC_HOST_TEST
#error "ADC register stub is for the isolated host test only"
#endif

#include <stdint.h>

typedef struct
{
    volatile uint32_t SR, CR1, CR2, SMPR1, SMPR2, SQR1, SQR3, DR;
} ADC_TypeDef;
typedef struct { volatile uint32_t CCR; } ADC_Common_TypeDef;
typedef struct { uint32_t Pin, Mode, Pull; } GPIO_InitTypeDef;

extern ADC_TypeDef adc1, adc3;
extern ADC_Common_TypeDef adc_common;
extern uint32_t clocks;

#define ADC1 (&adc1)
#define ADC3 (&adc3)
#define ADC  (&adc_common)
#define ADC_CR2_ADON       (1U << 0)
#define ADC_CR2_SWSTART    (1U << 30)
#define ADC_SR_EOC         (1U << 1)
#define ADC_SR_OVR         (1U << 5)
#define ADC_CCR_ADCPRE_1   (2U << 16)
#define ADC_CCR_TSVREFE    (1U << 23)
#define ADC_SMPR1_SMP17_Pos 21U
#define ADC_SMPR2_SMP8_Pos  24U

enum {GPIOF = 5, GPIO_PIN_10 = 1 << 10, GPIO_MODE_ANALOG = 3, GPIO_NOPULL = 0};
#define __HAL_RCC_GPIOF_CLK_ENABLE() (clocks |= 1U)
#define __HAL_RCC_ADC1_CLK_ENABLE()  (clocks |= 2U)
#define __HAL_RCC_ADC3_CLK_ENABLE()  (clocks |= 4U)
void HAL_GPIO_Init(uint32_t port, GPIO_InitTypeDef *pin);
uint32_t HAL_GetTick(void);

#endif
