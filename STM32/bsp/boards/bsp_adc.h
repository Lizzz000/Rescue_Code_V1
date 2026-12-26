#ifndef BSP_ADC_H
#define BSP_ADC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 大疆 C 板 24V 电池电压采样：ADC1 VREFINT 校准 + ADC3_IN8 (PF10) 分压读取。 */
void bsp_adc_init(void);
uint16_t bsp_adc_read_battery_mv(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_ADC_H */
