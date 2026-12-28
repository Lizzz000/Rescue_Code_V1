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
#define INS_STILL_LIMIT_LSB 131  /* 约 2 °/s (±500 °/s)，单点限制 */
#define INS_BIAS_LIMIT_RAD_S 0.010f
#define INS_GYRO_SPAN_RAD_S  0.040f
#define INS_GRAVITY_TOL_MPS2 0.50f
#define INS_MAX_RATE_RAD_S   8.0f
#define INS_YAW_ERROR_RAD    0.08726646f /* 5° */
#define INS_STALE_MS        5U
#define INS_STILL_US        500000U
#define INS_STILL_MEAN_RAD_S 0.003f

typedef struct
{
    uint32_t stamp_ms;
    uint32_t time_us; /* 累加有效 DWT 步长，用于区分同一毫秒内的两次采样 */
    float yaw_rad;
    float yaw_rate_rad_s;
    float temp_c;
    bool ready;
    bool predicted;
    bool still_valid;
    uint32_t still_end_us;
    float still_rate_rad_s; /* 完整静止窗口内大地垂直轴平均角速度 */
} InsSample;

typedef struct
{
    uint32_t elapsed_us;
    float angle[3], energy[3], vertical_angle;
    float accel_min[3], accel_max[3];
    uint32_t end_us;
    float rate_rad_s;
    bool valid;
} InsStillWindow;

typedef struct
{
    float yaw_rad;
    float rejected_s;
    bool fault;
} InsYawGuard;

typedef struct
{
    int32_t gyro_sum[3];
    int16_t gyro_min[3], gyro_max[3];
    float accel_sum[3];
    float norm_min, norm_max;
    unsigned count;
} InsCalibration;

typedef struct
{
    InsCalibration calibration;
    float bias_lsb[3];
    uint32_t last_ms;
    uint32_t time_us;
    InsYawGuard guard;
    InsStillWindow still;

    float q[4];
    float err_int[3];
    float accel_lpf[3];
    bool accel_inited;
    bool converged;
} QuaternionInsState;

void QuaternionINS_Init(QuaternionInsState *ins);
/* 按需从同一份已更新的四元数计算倾角。未完成校准或姿态故障时返回 NAN。 */
float QuaternionINS_PitchRad(const QuaternionInsState *ins);
float QuaternionINS_RollRad(const QuaternionInsState *ins);
/* 原地检查角度与角速度的一致性。持续跳变锁存至重新初始化。 */
bool InsYawGuard_Update(InsYawGuard *guard, InsSample *sample, float dt_s);

/*
 * 输入：
 *   gyro_burst : 9 字节 BMI088 陀螺仪 0x00 突发帧（含首占位字节，gyro_burst[1]==0x0F）
 *   accel_burst: 8 字节 BMI088 加速度计 0x12 突发帧（含 2 字节前导：地址+dummy，accel_burst[2..7] 为 XYZ）
 *                校准时必须有效，运行期间短时缺测只用陀螺积分。
 *   dt_s       : 实车来自 DWT_GetDeltaT。无效步长或断采时不补算丢失的转角。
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
