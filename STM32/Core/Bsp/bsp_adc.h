#ifndef BSP_ADC_H
#define BSP_ADC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 大疆 C 板 24V 电池电压采样：ADC1 VREFINT 校准 + ADC3_IN8 (PF10) 分压读取。 */
void bsp_adc_init(void);
/* 主循环每毫秒调用一次。未取得完整的 64 组样本或转换失败时读数为 0。 */
void bsp_adc_tick(uint32_t now_ms);
uint16_t bsp_adc_read_battery_mv(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_ADC_H */
