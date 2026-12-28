#ifndef BSP_IMU_PWM_H
#define BSP_IMU_PWM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 大疆 C 板 BMI088 恒温加热电阻：PF6 -> TIM10_CH1 (ARR=4999)。 */
#define IMU_PWM_ARR 4999U

void bsp_imu_pwm_init(void);
void imu_pwm_set(uint16_t pwm);

#ifdef __cplusplus
}
#endif

#endif /* BSP_IMU_PWM_H */
