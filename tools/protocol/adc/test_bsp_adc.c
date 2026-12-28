/* 使用生产 BSP，模拟两路独立 EOC、超时和系统存储区的校准码。 */
#include "main.h"
#include "stm32f4xx_ll_adc.h"
#include "bsp_adc.h"
#include <assert.h>
#include <stdio.h>

ADC_TypeDef adc1, adc3;
ADC_Common_TypeDef adc_common;
uint16_t factory_cal;
uint32_t clocks;
static uint32_t now;
static unsigned pin_setup;

uint32_t HAL_GetTick(void) {return now;}
void HAL_GPIO_Init(uint32_t port, GPIO_InitTypeDef *pin)
{
    assert((clocks & 1U) && port == GPIOF && pin->Pin == GPIO_PIN_10);
    assert(pin->Mode == GPIO_MODE_ANALOG && pin->Pull == GPIO_NOPULL);
    ++pin_setup;
}

static void check_started(void)
{
    assert(adc1.CR2 == (ADC_CR2_ADON | ADC_CR2_SWSTART));
    assert(adc3.CR2 == (ADC_CR2_ADON | ADC_CR2_SWSTART));
    assert(adc1.SR == 0 && adc3.SR == 0);
}

static void start(uint16_t calibration)
{
    clocks = pin_setup = 0;
    factory_cal = calibration;
    bsp_adc_init();
    assert(clocks == 7U && pin_setup == 1);
    assert(adc_common.CCR == (ADC_CCR_ADCPRE_1 | ADC_CCR_TSVREFE));
    assert(adc1.SQR1 == 0 && adc1.SQR3 == 17 && adc1.SMPR1 == (7U << 21));
    assert(adc3.SQR1 == 0 && adc3.SQR3 == 8 && adc3.SMPR2 == (3U << 24));
    bsp_adc_tick(now);
    assert(adc1.CR2 == ADC_CR2_ADON && adc3.CR2 == ADC_CR2_ADON);
    assert(bsp_adc_read_battery_mv() == 0);
    bsp_adc_tick(++now);
    check_started();
}

static void complete(ADC_TypeDef *adc, uint32_t raw)
{
    adc->CR2 &= ~ADC_CR2_SWSTART;
    adc->DR = raw;
    adc->SR = ADC_SR_EOC;
}

static void pair(uint32_t ref, uint32_t raw)
{
    check_started();
    complete(ADC1, ref);
    complete(ADC3, raw);
    bsp_adc_tick(++now);
}

static void window(uint32_t ref, uint32_t raw, uint16_t expected)
{
    const uint16_t previous = bsp_adc_read_battery_mv();
    for (unsigned i = 0; i < 63; ++i)
    {
        pair(ref, raw);
        assert(bsp_adc_read_battery_mv() == previous);
    }
    pair(ref, raw);
    assert(bsp_adc_read_battery_mv() == expected);
    check_started();
}

static void calibration_and_averaging(void)
{
    start(1500);
    /* VDDA = 3300 mV，保留板载 PF10 分压系数。 */
    window(1500, 3000, 24396);
    window(1500, 4095, 33300);
    window(1500, 0, 0);
    window(1650, 3000, 22178);
    for (unsigned i = 0; i < 32; ++i)
    {
        pair(1500, 3000);
        pair(1650, 2000);
    }
    assert(bsp_adc_read_battery_mv() == 19362);
    start(1530);
    window(1500, 3000, 24884);
    const uint16_t invalid[] = {0, UINT16_MAX, 100, 4095};
    for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i)
    {
        start(invalid[i]);
        window(1500, 3000, 24420);
    }
}

static void asynchronous_pair(void)
{
    start(1500);
    for (unsigned i = 0; i < 63; ++i) {pair(1500, 3000);}
    complete(ADC3, 3000);
    bsp_adc_tick(++now);
    assert(adc3.SR == ADC_SR_EOC && !(adc3.CR2 & ADC_CR2_SWSTART));
    assert(bsp_adc_read_battery_mv() == 0);
    complete(ADC1, 1500);
    bsp_adc_tick(++now);
    assert(bsp_adc_read_battery_mv() == 24396);
    check_started();
}

static void timeout_and_recovery(void)
{
    /* ADC3 单独缺失。超时点恰好是系统毫秒时钟回绕。 */
    now = UINT32_MAX - 67U;
    start(1500);
    window(1500, 3000, 24396);
    complete(ADC1, 1500);
    bsp_adc_tick(++now);
    bsp_adc_tick(++now);
    assert(bsp_adc_read_battery_mv() == 24396);
    bsp_adc_tick(++now);
    assert(now == 0U && bsp_adc_read_battery_mv() == 0);
    assert(adc1.CR2 == ADC_CR2_ADON && adc3.CR2 == ADC_CR2_ADON);
    complete(ADC3, 4095);  /* 迟到的旧结果不得混入新窗口 */
    bsp_adc_tick(++now);
    window(1500, 550, 4473);

    for (unsigned i = 0; i < 63; ++i) {pair(1500, 4095);}
    complete(ADC1, 1500);
    complete(ADC3, 4095);
    now += 3U;
    bsp_adc_tick(now);  /* 主循环未及时运行，两路 EOC 均已过期 */
    assert(bsp_adc_read_battery_mv() == 0);
    bsp_adc_tick(++now);
    window(1500, 3000, 24396);

    adc3.SR = ADC_SR_OVR;
    bsp_adc_tick(++now);
    assert(bsp_adc_read_battery_mv() == 0);
    bsp_adc_tick(++now);
    window(1500, 3000, 24396);
    pair(0, 3000);
    assert(bsp_adc_read_battery_mv() == 0);
    bsp_adc_tick(++now);
    window(1500, 3000, 24396);
    pair(1500, 4096);
    assert(bsp_adc_read_battery_mv() == 0);
}

int main(void)
{
    calibration_and_averaging();
    asynchronous_pair();
    timeout_and_recovery();
    puts("test_bsp_adc PASSED");
    return 0;
}
