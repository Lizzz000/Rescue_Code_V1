#ifndef BMI088_DRIVER_H
#define BMI088_DRIVER_H

#include <stdbool.h>
#include <stdint.h>
#include "quaternion_ins.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 大疆 C 板板载 BMI088 6 轴驱动（SPI1 + PC5 EXTI + DWT + TIM10 40°C 恒温 + 四元数解算）。 */
void BMI088_gyro_init(void);
bool BMI088_gyro_read(uint32_t now_ms, int16_t *yaw_mradps);
bool BMI088_ins_read(uint32_t now_ms, InsSample *out);

#ifdef __cplusplus
}
#endif

#endif /* BMI088_DRIVER_H */
