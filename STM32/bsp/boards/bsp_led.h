#ifndef BSP_LED_H
#define BSP_LED_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 大疆 C 板 RGB 状态灯：TIM5 CH1/CH2/CH3 对应 PH10(蓝)/PH11(绿)/PH12(红)。 */
void bsp_led_init(void);
void aRGB_led_show(uint32_t aRGB);

#ifdef __cplusplus
}
#endif

#endif /* BSP_LED_H */
