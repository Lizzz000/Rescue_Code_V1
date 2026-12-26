#ifndef QUATERNION_INS_H
#define QUATERNION_INS_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 6 轴四元数姿态解算器（纯 C99，宿主机与 Cortex-M4F 通用）：
 * 结合大疆官方 BMI088 驱动与 RoboMaster-C-Board-INS-Example 思想：
 *   1. 三轴静止陀螺零偏校准（512 拍连续静止样本）
 *   2. 加速度计一阶低通滤波 + 重力模长自适应门控（防止车体加减速/碰撞拉偏姿态）
 *   3. 四元数重力校正 + 大地系垂直轴角速度投影（斜坡/安装微倾时仍输出真实水平偏航角速度）
 */

#define INS_BIAS_SAMPLES    512U
#define INS_STILL_LIMIT_LSB 131  /* 约 2 °/s (±500 °/s) */
#define INS_STALE_MS        5U

typedef struct
{
    uint32_t stamp_ms;
    float yaw_rad;
    float pitch_rad;
    float roll_rad;
    int16_t yaw_rate_mradps;
    float temp_c;
    bool ready;
} InsSample;

typedef struct
{
    int32_t bias_sum[3];
    unsigned bias_count;
    uint32_t last_ms;

    float q[4];
    float err_int[3];
    float accel_lpf[3];
    bool accel_inited;
    bool converged;
} QuaternionInsState;

void QuaternionINS_Init(QuaternionInsState *ins);

/*
 * 输入：
 *   gyro_burst : 9 字节 BMI088 陀螺仪 0x00 突发帧（含首占位字节，gyro_burst[1]==0x0F）
 *   accel_burst: 8 字节 BMI088 加速度计 0x12 突发帧（含 2 字节前导：地址+dummy，accel_burst[2..7] 为 XYZ）
 *                可传 NULL，缺失加速度计时退化为纯三轴陀螺四元数积分。
 *   dt_s       : 本拍精确步长（实车来自 DWT_GetDeltaT，范围自动限幅到 [0.0001, 0.01] s）
 */
InsSample QuaternionINS_Update(
    QuaternionInsState *ins,
    uint32_t now_ms,
    float dt_s,
    const uint8_t *gyro_burst,
    const uint8_t *accel_burst,
    float temp_c);

#ifdef __cplusplus
}
#endif

#endif /* QUATERNION_INS_H */
