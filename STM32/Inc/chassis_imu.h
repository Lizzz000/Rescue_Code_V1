#ifndef RESCUE_CHASSIS_IMU_H
#define RESCUE_CHASSIS_IMU_H

#include <stdbool.h>
#include <stdint.h>

/* 大疆 C 板水平安装，BMI088 的 +Z 指向车体上方，逆时针为正。 */
void chassis_imu_init(void);

/* 仅取最近一次已标定的实测角速度，不等待总线。无效时返回 false 并清零输出。 */
bool chassis_imu_read(uint32_t now_ms, int16_t *yaw_mradps);

#endif
