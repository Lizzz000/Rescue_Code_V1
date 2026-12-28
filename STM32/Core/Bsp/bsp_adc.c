#include "bsp_adc.h"
#include "main.h"
#include "stm32f4xx_ll_adc.h"

#include <stdbool.h>

/* 沿用大疆 C 板 PF10 分压系数。 */
#define CBOARD_BAT_DIVIDER_RATIO 10.09090909f
#define ADC_FULL_SCALE           4095U
#define ADC_AVERAGE_SAMPLES      64U
#define ADC_TIMEOUT_MS           3U
#define VREFINT_FALLBACK_MV      1210U

static struct
{
    uint32_t vref_scaled; /* VREFINT (mV) × 4095 */
    uint32_t started_ms;
    uint32_t ref_sum, battery_sum;
    uint16_t battery_mv;
    uint8_t count;
    bool pending;
} sample;

/* 两路独立单次转换。发生超时后同时终止，避免把迟到的旧样本与新数据配对。 */
static void reset_pair(uint32_t now_ms)
{
    ADC1->CR2 = 0U;
    ADC3->CR2 = 0U;
    ADC1->SR = 0U;
    ADC3->SR = 0U;
    ADC1->CR2 = ADC_CR2_ADON;
    ADC3->CR2 = ADC_CR2_ADON;
    sample.started_ms = now_ms;
    sample.ref_sum = sample.battery_sum = sample.count = 0U;
    sample.battery_mv = 0U;
    sample.pending = false;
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
    ADC1->SQR1 = 0U;
    ADC1->SQR3 = 17U;
    ADC1->SMPR1 = (7U << ADC_SMPR1_SMP17_Pos);

    /* ADC3：通道 8 (PF10)，采样时间 56 cycles。 */
    ADC3->CR1 = 0U;
    ADC3->SQR1 = 0U;
    ADC3->SQR3 = 8U;
    ADC3->SMPR2 = (3U << ADC_SMPR2_SMP8_Pos);

    /* F407 系统存储区在 3300 mV 下测得的 12 位码。仅空白或明显不合理时回退。 */
    sample.vref_scaled = (uint32_t)*VREFINT_CAL_ADDR * VREFINT_CAL_VREF;
    if (sample.vref_scaled < 1100U * ADC_FULL_SCALE ||
        sample.vref_scaled > 1300U * ADC_FULL_SCALE)
    {
        sample.vref_scaled = VREFINT_FALLBACK_MV * ADC_FULL_SCALE;
    }
    reset_pair(HAL_GetTick());
}

void bsp_adc_tick(uint32_t now_ms)
{
    /* 初次上电及故障复位后等到下一拍，给 ADC 和内部参考留出稳定时间。 */
    const uint32_t elapsed = now_ms - sample.started_ms;
    if (elapsed == 0U) {return;}
    if (sample.pending)
    {
        const uint32_t ref_sr = ADC1->SR;
        const uint32_t battery_sr = ADC3->SR;
        if (elapsed >= ADC_TIMEOUT_MS || ((ref_sr | battery_sr) & ADC_SR_OVR))
        {
            reset_pair(now_ms);
            return;
        }
        if (!(ref_sr & battery_sr & ADC_SR_EOC)) {return;}
        const uint32_t ref = ADC1->DR;
        const uint32_t battery = ADC3->DR;
        /* 拒绝越界码、零参考及推算 VDDA 明显异常的样本，不保留上个窗口的旧值。 */
        if (ref > ADC_FULL_SCALE || battery > ADC_FULL_SCALE ||
            ref * 1700U > sample.vref_scaled || ref * 3700U < sample.vref_scaled)
        {
            reset_pair(now_ms);
            return;
        }
        sample.ref_sum += ref;
        sample.battery_sum += battery;
        if (++sample.count == ADC_AVERAGE_SAMPLES)
        {
            /* 同窗口求比值，抵消参考电压波动，浮点换算只在窗口结束时执行。 */
            const float mv = ((float)sample.vref_scaled / ADC_FULL_SCALE) *
                CBOARD_BAT_DIVIDER_RATIO * (float)sample.battery_sum / (float)sample.ref_sum;
            sample.battery_mv = (uint16_t)(mv + 0.5f);
            sample.ref_sum = sample.battery_sum = sample.count = 0U;
        }
    }
    ADC1->SR = 0U;
    ADC3->SR = 0U;
    ADC1->CR2 |= ADC_CR2_SWSTART;
    ADC3->CR2 |= ADC_CR2_SWSTART;
    sample.started_ms = now_ms;
    sample.pending = true;
}

uint16_t bsp_adc_read_battery_mv(void)
{
    return sample.battery_mv;
}
