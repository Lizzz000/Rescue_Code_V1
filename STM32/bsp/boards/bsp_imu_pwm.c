#include "bsp_imu_pwm.h"
#include "main.h"

void bsp_imu_pwm_init(void)
{
    GPIO_InitTypeDef pin = {0};

    __HAL_RCC_GPIOF_CLK_ENABLE();
    __HAL_RCC_TIM10_CLK_ENABLE();

    /* PF6 -> TIM10_CH1 (AF3) */
    pin.Pin = GPIO_PIN_6;
    pin.Mode = GPIO_MODE_AF_PP;
    pin.Pull = GPIO_NOPULL;
    pin.Speed = GPIO_SPEED_FREQ_LOW;
    pin.Alternate = GPIO_AF3_TIM10;
    HAL_GPIO_Init(GPIOF, &pin);

    TIM10->CR1 = 0U;
    TIM10->PSC = 0U;
    TIM10->ARR = IMU_PWM_ARR;
    TIM10->CCMR1 = (6U << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE;
    TIM10->CCR1 = 0U;
    TIM10->CCER = TIM_CCER_CC1E;
    TIM10->EGR = TIM_EGR_UG;
    TIM10->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
}

void imu_pwm_set(uint16_t pwm)
{
    if (pwm > IMU_PWM_ARR)
    {
        pwm = IMU_PWM_ARR;
    }
    TIM10->CCR1 = pwm;
}
