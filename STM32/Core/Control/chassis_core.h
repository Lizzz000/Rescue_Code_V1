#ifndef RESCUE_CHASSIS_CORE_H
#define RESCUE_CHASSIS_CORE_H

/* 可移植的三轮全向控制核心。电机和 IMU 由调用方每拍送进来。 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "chassis_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CHASSIS_CORE_WATCHDOG_MS 250U
#define CHASSIS_YAW_RATE_FEEDBACK_KP 0.90f
#define CHASSIS_YAW_RATE_FILTER_S 0.025f
#define CHASSIS_YAW_RATE_DEADBAND_MRAD_S 25.0f
#define CHASSIS_YAW_RATE_MAX_REDUCTION_MRAD_S 300.0f
#define CHASSIS_YAW_RATE_MAX_REDUCTION_RATIO 0.40f
#define CHASSIS_YAW_ACCEL_MRAD_S2 1600.0f
#define CHASSIS_CONTROL_MAX_STEP_S 0.050f
#define CHASSIS_CORE_UNLOCK_FRAMES 3U
#define CHASSIS_CORE_GRIPPER_RETRY_MS 200U
#define CHASSIS_CORE_PI 3.14159265358979323846f
#define CHASSIS_CORE_TWO_PI 6.28318530717958647692f
#define CHASSIS_CORE_TX_BUF_BYTES (SERIAL_FRAME_MAX_BYTES * 4U)

typedef uint8_t (*ChassisCore_GripperHook)(
    void *user, const ChassisGripperCmd *cmd, int16_t *pos_01deg);

typedef struct ChassisGeometry
{
    float wheel_radius_mm[3];
    float body_to_wheel[3][3];
    float wheel_to_body[3][3];
} ChassisGeometry;

/* 三轮同一时间段的逻辑轮缘位移和 IMU 航向，等待新反馈时传全零步长。 */
typedef struct
{
    float wheel_mm[3];
    float start_yaw_rad;
    float end_yaw_rad;
} ChassisEncoderStep;

typedef struct ChassisCoreState
{
    SerialFrameParserC parser;
    ChassisGeometry geometry;
    float x_mm;
    float y_mm;
    float yaw_rad;
    float cmd_vx_mmps;
    float cmd_vy_mmps;
    float cmd_wz_mradps;
    float cmd_wheel_mmps[3];
    /* 与 cmd_wheel_mmps 同一控制拍，已经过偏航反馈和三轮等比例限幅。 */
    float applied_vx_mmps;
    float applied_vy_mmps;
    float applied_wz_mradps;
    float yaw_rate_filtered_mradps;
    float yaw_rate_reduction_mradps;
    bool yaw_rate_filter_valid;
    float meas_vx_mmps;
    float meas_vy_mmps;
    float meas_wz_mradps;
    uint8_t mode;
    uint8_t flags;
    uint8_t disable_streak;
    uint8_t cmd_seen;
    uint16_t last_cmd_seq;
    uint32_t last_cmd_ms;
    uint32_t last_tick_ms;
    uint8_t has_tick_ms;
    float max_wheel_mmps;
    float wheel_limit_mmps[3];
    uint16_t battery_mv;
    float gyro_z_mradps; /* 仅在串口编码时量化 */
    int16_t gripper_pos_01deg;
    uint8_t gripper_state;
    uint32_t gripper_req_id;
    uint8_t gripper_action;
    int16_t gripper_target_01deg;
    uint32_t gripper_start_ms;
    uint32_t gripper_timeout_ms;
    uint8_t gripper_busy;
    uint8_t tx_frame[CHASSIS_CORE_TX_BUF_BYTES];
    size_t tx_len;
    uint32_t tx_dropped;
    ChassisCore_GripperHook gripper_hook;
    void *gripper_user;
} ChassisCoreState;

/* 标定每行依次为轮半径（mm）、正转切向角（度）和力臂（mm）。Init 会清空原状态。 */
bool ChassisCore_Init(ChassisCoreState *st, const float calibration[3][3]);
/* 在线更新时，若标定矩阵退化则返回 false 并保留原几何矩阵。 */
bool ChassisCore_SetGeometry(ChassisCoreState *st, const float calibration[3][3]);

/* 车体 +X 向前、+Y 向左。轮速和车体线速度用 mm/s，角速度用 mrad/s。 */
void ChassisCore_InverseKinematics(
    const ChassisCoreState *st, float vx_mmps, float vy_mmps, float wz_mradps,
    float out_wheel_mmps[3]);
void ChassisCore_ForwardKinematics(
    const ChassisCoreState *st, const float wheel_mmps[3],
    float *vx_mmps, float *vy_mmps, float *wz_mradps);
/* 原地等比例限幅，并返回作用于三个车体速度分量的共同系数。 */
float ChassisCore_DesaturateWheels(const ChassisCoreState *st, float wheel_mmps[3]);

/* 同一状态的收帧、控制与发送操作须串行执行。每拍先处理命令，再调用一个 Tick 接口。 */
void ChassisCore_OnRxBytes(
    ChassisCoreState *st, const uint8_t *bytes, size_t len, uint32_t now_ms);
void ChassisCore_ApplyVelocity(ChassisCoreState *st, const ChassisVelocityCmd *cmd, uint32_t now_ms);
void ChassisCore_SetMotorFault(ChassisCoreState *st, bool fault);
void ChassisCore_ZeroCommand(ChassisCoreState *st);

/* 航向可用时传入弧度值，避免再次积分角速度。仅有角速度时可用 Tick1kHz。 */
void ChassisCore_TickWithHeading(
    ChassisCoreState *st, uint32_t now_ms,
    const float wheel_mmps_meas[3], bool imu_ready, float gyro_z_mradps, const float *yaw_rad);
void ChassisCore_TickWithEncoder(
    ChassisCoreState *st, uint32_t now_ms, const float wheel_mmps_meas[3],
    bool imu_ready, float gyro_z_mradps, const float *yaw_rad, const ChassisEncoderStep *step);
void ChassisCore_Tick1kHz(
    ChassisCoreState *st, uint32_t now_ms,
    const float wheel_mmps_meas[3], bool imu_ready, float gyro_z_mradps);
void ChassisCore_IntegrateOdometry(
    ChassisCoreState *st, const float wheel_mmps[3], bool imu_ready, float gyro_z_mradps, float dt_s);
void ChassisCore_ResetOdometry(ChassisCoreState *st);

/* 夹爪受理回执与终态回执共用当前请求号。 */
void ChassisCore_ApplyGripper(ChassisCoreState *st, const ChassisGripperCmd *cmd, uint32_t now_ms);
void ChassisCore_QueueGripperAck(ChassisCoreState *st, uint8_t status);
void ChassisCore_CompleteGripper(
    ChassisCoreState *st, uint8_t terminal_status, int16_t pos_01deg);

/* 发送端复制 tx_frame 后，按实际复制的字节数调用 ConsumeTx。 */
void ChassisCore_RefreshTelemetry(const ChassisCoreState *st, uint32_t now_ms, ChassisTelemetryFrame *out);
size_t ChassisCore_BuildTelemetryFrame(
    const ChassisCoreState *st, uint32_t now_ms, uint8_t *out_bytes);
void ChassisCore_QueueFrame(ChassisCoreState *st, const uint8_t *frame, size_t len);
void ChassisCore_ConsumeTx(ChassisCoreState *st, size_t sent_bytes);

/* 协议字段饱和量化与航向归一化。 */
int16_t ChassisCore_SaturateI16(float value);
int32_t ChassisCore_SaturateI32(float value);
float ChassisCore_WrapAngle(float rad);

#ifdef __cplusplus
}
#endif

#endif /* RESCUE_CHASSIS_CORE_H */
