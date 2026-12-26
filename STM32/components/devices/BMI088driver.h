#ifndef BMI088_DRIVER_H
#define BMI088_DRIVER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 大疆 C 板板载 BMI088 陀螺仪（SPI1 + PC5 EXTI，±500 °/s，1 kHz）。 */
void BMI088_gyro_init(void);
bool BMI088_gyro_read(uint32_t now_ms, int16_t *yaw_mradps);

#ifdef __cplusplus
}
#endif

#endif /* BMI088_DRIVER_H */
