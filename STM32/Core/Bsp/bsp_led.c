#include "bsp_led.h"
#include "main.h"

void bsp_led_init(void)
{
    GPIO_InitTypeDef pins = {0};

    __HAL_RCC_GPIOH_CLK_ENABLE();
    __HAL_RCC_TIM5_CLK_ENABLE();

    /* PH10 -> TIM5_CH1 (B), PH11 -> TIM5_CH2 (G), PH12 -> TIM5_CH3 (R) */
    pins.Pin = GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12;
    pins.Mode = GPIO_MODE_AF_PP;
    pins.Pull = GPIO_NOPULL;
    pins.Speed = GPIO_SPEED_FREQ_LOW;
    pins.Alternate = GPIO_AF2_TIM5;
    HAL_GPIO_Init(GPIOH, &pins);

    TIM5->CR1 = 0U;
    TIM5->PSC = 0U;
    TIM5->ARR = 65535U;
    TIM5->CCMR1 = (6U << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE |
                  (6U << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
    TIM5->CCMR2 = (6U << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE;
    TIM5->CCR1 = 0U;
    TIM5->CCR2 = 0U;
    TIM5->CCR3 = 0U;
    TIM5->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E;
    TIM5->EGR = TIM_EGR_UG;
    TIM5->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
}

void aRGB_led_show(uint32_t aRGB)
{
    const uint32_t alpha = (aRGB >> 24U) & 0xFFU;
    const uint32_t red   = ((aRGB >> 16U) & 0xFFU) * alpha;
    const uint32_t green = ((aRGB >> 8U) & 0xFFU) * alpha;
    const uint32_t blue  = (aRGB & 0xFFU) * alpha;

    TIM5->CCR1 = blue;
    TIM5->CCR2 = green;
    TIM5->CCR3 = red;
}
