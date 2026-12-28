#include "bsp_adc.h"
#include "main.h"

/* 对齐大疆官方 C 板 20.standard_robot/bsp/boards/bsp_adc.c 的 24V 分压系数 (10k / 1k + 1)。 */
#define CBOARD_BAT_DIVIDER_RATIO 10.09090909f
#define VREFINT_NOMINAL_MV       1200.0f
#define VREFINT_CAL_SAMPLES      64U

static float vref_mv_per_lsb = 3300.0f / 4095.0f;

static uint16_t adc_sample_channel(ADC_TypeDef *adc, uint32_t channel)
{
    adc->SQR1 = 0U;
    adc->SQR3 = channel & 0x1FU;
    adc->SR = 0U;
    adc->CR2 |= ADC_CR2_SWSTART;
    unsigned budget = 4096U;
    while ((adc->SR & ADC_SR_EOC) == 0U)
    {
        if (--budget == 0U)
        {
            return 0U;
        }
    }
    return (uint16_t)adc->DR;
}

void bsp_adc_init(void)
{
    GPIO_InitTypeDef pin = {0};

    __HAL_RCC_GPIOF_CLK_ENABLE();
    __HAL_RCC_ADC1_CLK_ENABLE();
    __HAL_RCC_ADC3_CLK_ENABLE();

    /* PF10 -> ADC3_IN8 */
    pin.Pin = GPIO_PIN_10;
    pin.Mode = GPIO_MODE_ANALOG;
    pin.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOF, &pin);

    /* APB2 84 MHz / 6 = 14 MHz ADC 时钟，使能内部 VREFINT 通道。 */
    ADC->CCR = ADC_CCR_ADCPRE_1 | ADC_CCR_TSVREFE;

    /* ADC1：通道 17 (VREFINT)，采样时间 480 cycles 满足 10 us 最小采样窗口。 */
    ADC1->CR1 = 0U;
    ADC1->CR2 = ADC_CR2_ADON;
    ADC1->SMPR1 = (7U << ADC_SMPR1_SMP17_Pos);

    /* ADC3：通道 8 (PF10)，采样时间 56 cycles。 */
    ADC3->CR1 = 0U;
    ADC3->CR2 = ADC_CR2_ADON;
    ADC3->SMPR2 = (3U << ADC_SMPR2_SMP8_Pos);

    uint32_t sum = 0U;
    for (unsigned i = 0U; i < VREFINT_CAL_SAMPLES; ++i)
    {
        sum += adc_sample_channel(ADC1, 17U);
    }
    if (sum > 0U)
    {
        vref_mv_per_lsb = (VREFINT_NOMINAL_MV * (float)VREFINT_CAL_SAMPLES) / (float)sum;
    }
}

uint16_t bsp_adc_read_battery_mv(void)
{
    const uint16_t raw = adc_sample_channel(ADC3, 8U);
    const float mv = (float)raw * vref_mv_per_lsb * CBOARD_BAT_DIVIDER_RATIO;
    if (mv <= 0.0f)
    {
        return 0U;
    }
    if (mv >= 65535.0f)
    {
        return 65535U;
    }
    return (uint16_t)(mv + 0.5f);
}
