#ifndef RESCUE_CHASSIS_CORE_H
#define RESCUE_CHASSIS_CORE_H

/* 可移植的三轮全向控制核心。电机和 IMU 由调用方每拍送进来。 */

#include <math.h>
#include <string.h>
#include "chassis_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CHASSIS_CORE_WATCHDOG_MS 250U
#define CHASSIS_YAW_RATE_KP 0.15f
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
    float min_wheel_mmps;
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

/* 使用有符号 32 位差值兼顾 UINT32_MAX 回绕与跨任务 1 ms 时钟轻微倒退。 */
static inline int ChassisCore_ElapsedAtLeast(uint32_t now_ms, uint32_t start_ms, uint32_t limit_ms)
{
    const int32_t diff = (int32_t)(now_ms - start_ms);
    return (diff >= 0) && ((uint32_t)diff >= limit_ms);
}

static inline int ChassisCore_ElapsedExceeds(uint32_t now_ms, uint32_t start_ms, uint32_t limit_ms)
{
    const int32_t diff = (int32_t)(now_ms - start_ms);
    return (diff >= 0) && ((uint32_t)diff > limit_ms);
}

static inline int16_t ChassisCore_SaturateI16(float value)
{
    long rounded = 0L;
    if (isnan(value))
    {
        return 0;
    }
    if (value >= 32767.0f)
    {
        return 32767;
    }
    if (value <= -32768.0f)
    {
        return -32768;
    }
    rounded = lroundf(value);
    if (rounded > 32767L)
    {
        return 32767;
    }
    if (rounded < -32768L)
    {
        return -32768;
    }
    return (int16_t)rounded;
}

static inline int32_t ChassisCore_SaturateI32(float value)
{
    if (isnan(value))
    {
        return 0;
    }
    if (value >= 2147483520.0f)
    {
        return INT32_MAX;
    }
    if (value <= -2147483648.0f)
    {
        return INT32_MIN;
    }
    return (int32_t)llroundf(value);
}

static inline float ChassisCore_WrapAngle(float rad)
{
    if (!isfinite(rad))
    {
        return 0.0f;
    }
    return remainderf(rad, CHASSIS_CORE_TWO_PI);
}

/* 标定时一次性构造正逆解。轮速为 mm/s，车体角速度为 mrad/s。 */
static inline bool ChassisCore_SetGeometry(ChassisCoreState *st, const float calibration[3][3])
{
    if (st == NULL || calibration == NULL)
    {
        return false;
    }
    ChassisGeometry geometry;
    for (size_t i = 0; i < 3; ++i)
    {
        const float radius = calibration[i][0];
        const float angle = calibration[i][1] * (CHASSIS_CORE_PI / 180.0f);
        const float arm = calibration[i][2];
        if (!isfinite(radius) || radius <= 0.0f || !isfinite(angle) || !isfinite(arm) || arm <= 0.0f)
        {
            return false;
        }
        geometry.wheel_radius_mm[i] = radius;
        geometry.body_to_wheel[i][0] = cosf(angle);
        geometry.body_to_wheel[i][1] = sinf(angle);
        geometry.body_to_wheel[i][2] = arm * 0.001f;
    }
    /* 逆矩阵各列是另外两行的叉积除以行列式。退化标定不能替换现有矩阵。 */
    const float *a = geometry.body_to_wheel[0];
    const float *b = geometry.body_to_wheel[1];
    const float *c = geometry.body_to_wheel[2];
    const float det = a[0] * (b[1] * c[2] - b[2] * c[1]) +
                      a[1] * (b[2] * c[0] - b[0] * c[2]) +
                      a[2] * (b[0] * c[1] - b[1] * c[0]);
    if (!isfinite(det) || fabsf(det) < 1.0e-6f)
    {
        return false;
    }
    for (size_t i = 0; i < 3; ++i)
    {
        const float *p = geometry.body_to_wheel[(i + 1) % 3];
        const float *q = geometry.body_to_wheel[(i + 2) % 3];
        geometry.wheel_to_body[0][i] = (p[1] * q[2] - p[2] * q[1]) / det;
        geometry.wheel_to_body[1][i] = (p[2] * q[0] - p[0] * q[2]) / det;
        geometry.wheel_to_body[2][i] = (p[0] * q[1] - p[1] * q[0]) / det;
    }
    st->geometry = geometry;
    return true;
}

static inline bool ChassisCore_Init(ChassisCoreState *st, const float calibration[3][3])
{
    if (st == NULL) {return false;}
    memset(st, 0, sizeof(*st));
    st->gripper_state = CHASSIS_GRIPPER_IDLE;
    SerialFrame_ParserInit(&st->parser);
    return ChassisCore_SetGeometry(st, calibration);
}

/* 等比例抬升三轮最小启动线速度，克服静摩擦同时保持运动方向不畸变。 */
static inline void ChassisCore_ApplyMinWheelSpeed(float wheel_mmps[3], float min_wheel_mmps)
{
    float peak = 0.0f;
    float scale = 1.0f;
    size_t i = 0U;
    if ((wheel_mmps == NULL) || !(min_wheel_mmps > 0.0f) || !isfinite(min_wheel_mmps))
    {
        return;
    }
    for (i = 0U; i < 3U; ++i)
    {
        const float mag = fabsf(wheel_mmps[i]);
        if (!isfinite(mag))
        {
            wheel_mmps[0] = 0.0f;
            wheel_mmps[1] = 0.0f;
            wheel_mmps[2] = 0.0f;
            return;
        }
        if (mag > peak)
        {
            peak = mag;
        }
    }
    if ((peak > 1.0f) && (peak < min_wheel_mmps))
    {
        scale = min_wheel_mmps / peak;
        wheel_mmps[0] *= scale;
        wheel_mmps[1] *= scale;
        wheel_mmps[2] *= scale;
    }
}

/* 等比例压缩三轮线速度，保证平移+旋转合成时方向不畸变。 */
static inline void ChassisCore_DesaturateWheels(const ChassisCoreState *st, float wheel_mmps[3])
{
    float scale = 1.0f;
    for (size_t i = 0; i < 3; ++i)
    {
        float limit = st->wheel_limit_mmps[i];
        if (st->max_wheel_mmps > 0.0f && (limit <= 0.0f || st->max_wheel_mmps < limit))
        {
            limit = st->max_wheel_mmps;
        }
        const float speed = fabsf(wheel_mmps[i]);
        if (!isfinite(speed))
        {
            wheel_mmps[0] = wheel_mmps[1] = wheel_mmps[2] = 0.0f;
            return;
        }
        if (limit > 0.0f && speed > limit)
        {
            scale = fminf(scale, limit / speed);
        }
    }
    for (size_t i = 0; i < 3; ++i)
    {
        wheel_mmps[i] *= scale;
    }
}

static inline void ChassisCore_ZeroCommand(ChassisCoreState *st)
{
    if (st == NULL)
    {
        return;
    }
    st->cmd_vx_mmps = 0.0f;
    st->cmd_vy_mmps = 0.0f;
    st->cmd_wz_mradps = 0.0f;
    st->cmd_wheel_mmps[0] = 0.0f;
    st->cmd_wheel_mmps[1] = 0.0f;
    st->cmd_wheel_mmps[2] = 0.0f;
}

static inline void ChassisCore_SetMotorFault(ChassisCoreState *st, bool fault)
{
    if (st == NULL)
    {
        return;
    }
    if (fault)
    {
        st->flags = (uint8_t)((st->flags | CHASSIS_FLAG_MOTOR_FAULT) & (uint8_t)~CHASSIS_FLAG_ENABLED);
        /* BSP 按 mode 驱动轮子，故障时立即失能，保留已经生效的主动刹车。 */
        if (st->mode != CHASSIS_MODE_ESTOP_BRAKE)
        {
            st->mode = CHASSIS_MODE_DISABLE;
        }
        ChassisCore_ZeroCommand(st);
    }
    else
    {
        st->flags = (uint8_t)(st->flags & (uint8_t)~CHASSIS_FLAG_MOTOR_FAULT);
    }
}

static inline void ChassisCore_ResetOdometry(ChassisCoreState *st)
{
    if (st == NULL)
    {
        return;
    }
    st->x_mm = 0.0f;
    st->y_mm = 0.0f;
    st->yaw_rad = 0.0f;
}

static inline void ChassisCore_ConsumeTx(ChassisCoreState *st, size_t sent_bytes)
{
    if ((st == NULL) || (sent_bytes == 0U))
    {
        return;
    }
    if (sent_bytes >= st->tx_len)
    {
        st->tx_len = 0U;
        return;
    }
    memmove(st->tx_frame, st->tx_frame + sent_bytes, st->tx_len - sent_bytes);
    st->tx_len -= sent_bytes;
}

/* 车体 +X 向前、+Y 向左，正轮速沿逆时针切向。 */
static inline void ChassisCore_InverseKinematics(
    const ChassisCoreState *st, float vx_mmps, float vy_mmps, float wz_mradps,
    float out_wheel_mmps[3])
{
    for (size_t i = 0; i < 3; ++i)
    {
        const float *row = st->geometry.body_to_wheel[i];
        out_wheel_mmps[i] = row[0] * vx_mmps + row[1] * vy_mmps + row[2] * wz_mradps;
    }
}

static inline void ChassisCore_ForwardKinematics(
    const ChassisCoreState *st, const float wheel_mmps[3],
    float *vx_mmps, float *vy_mmps, float *wz_mradps)
{
    float *const outputs[3] = {vx_mmps, vy_mmps, wz_mradps};
    for (size_t i = 0; i < 3; ++i)
    {
        const float *row = st->geometry.wheel_to_body[i];
        *outputs[i] = row[0] * wheel_mmps[0] + row[1] * wheel_mmps[1] + row[2] * wheel_mmps[2];
    }
}

static inline void ChassisCore_UpdateWheelCommand(ChassisCoreState *st)
{
    if (st->mode != CHASSIS_MODE_ENABLE ||
        (st->cmd_vx_mmps == 0.0f && st->cmd_vy_mmps == 0.0f && st->cmd_wz_mradps == 0.0f))
    {
        ChassisCore_ZeroCommand(st);
        return;
    }
    float wz = st->cmd_wz_mradps;
    if (st->flags & CHASSIS_FLAG_IMU_READY)
    {
        wz += CHASSIS_YAW_RATE_KP * (st->cmd_wz_mradps - st->gyro_z_mradps);
    }
    ChassisCore_InverseKinematics(st, st->cmd_vx_mmps, st->cmd_vy_mmps, wz, st->cmd_wheel_mmps);
    ChassisCore_ApplyMinWheelSpeed(st->cmd_wheel_mmps, st->min_wheel_mmps);
    ChassisCore_DesaturateWheels(st, st->cmd_wheel_mmps);
}

static inline void ChassisCore_RefreshTelemetry(const ChassisCoreState *st, uint32_t now_ms, ChassisTelemetryFrame *out)
{
    if ((st == NULL) || (out == NULL))
    {
        return;
    }
    memset(out, 0, sizeof(*out));
    out->stamp_ms = now_ms;
    out->odom_x_mm = ChassisCore_SaturateI32(st->x_mm);
    out->odom_y_mm = ChassisCore_SaturateI32(st->y_mm);
    out->yaw_mrad = ChassisCore_SaturateI16(st->yaw_rad * 1000.0f);
    out->vx_mmps = ChassisCore_SaturateI16(st->meas_vx_mmps);
    out->vy_mmps = ChassisCore_SaturateI16(st->meas_vy_mmps);
    out->wz_mradps = ChassisCore_SaturateI16(st->meas_wz_mradps);
    out->gyro_z_mradps = ChassisCore_SaturateI16(st->gyro_z_mradps);
    out->battery_mv = st->battery_mv;
    out->gripper_pos_01deg = st->gripper_pos_01deg;
    out->flags = st->flags;
    out->gripper_state = st->gripper_state;
}

/* 平移取三轮正解。传入航向时直接使用相邻航向的最短弧，不再积分同一拍角速度。 */
static inline void ChassisCore_AdvanceOdometry(
    ChassisCoreState *st, const float wheel_mmps[3],
    bool imu_ready, float gyro_z_mradps, const float *yaw_rad, float dt_s)
{
    if (st == NULL || !isfinite(dt_s) || dt_s <= 0.0f || dt_s > 0.5f)
    {
        return;
    }
    float dpsi = 0.0f;
    if (imu_ready && isfinite(gyro_z_mradps) && (!yaw_rad || isfinite(*yaw_rad)))
    {
        st->gyro_z_mradps = gyro_z_mradps;
        st->flags |= CHASSIS_FLAG_IMU_READY;
        dpsi = yaw_rad ? ChassisCore_WrapAngle(*yaw_rad - st->yaw_rad) : gyro_z_mradps * 0.001f * dt_s;
    }
    else
    {
        st->gyro_z_mradps = 0;
        st->flags &= (uint8_t)~CHASSIS_FLAG_IMU_READY;
    }

    if (wheel_mmps && isfinite(wheel_mmps[0]) && isfinite(wheel_mmps[1]) && isfinite(wheel_mmps[2]))
    {
        ChassisCore_ForwardKinematics(st, wheel_mmps,
            &st->meas_vx_mmps, &st->meas_vy_mmps, &st->meas_wz_mradps);
        const float mid = st->yaw_rad + 0.5f * dpsi;
        const float cosine = cosf(mid);
        const float sine = sinf(mid);
        st->x_mm += (cosine * st->meas_vx_mmps - sine * st->meas_vy_mmps) * dt_s;
        st->y_mm += (sine * st->meas_vx_mmps + cosine * st->meas_vy_mmps) * dt_s;
    }
    else
    {
        st->meas_vx_mmps = 0.0f;
        st->meas_vy_mmps = 0.0f;
        st->meas_wz_mradps = 0.0f;
    }
    st->yaw_rad = yaw_rad && (st->flags & CHASSIS_FLAG_IMU_READY) ?
        ChassisCore_WrapAngle(*yaw_rad) : ChassisCore_WrapAngle(st->yaw_rad + dpsi);
}

/* 仅有角速度的旧 C99 调用方沿用积分接口。 */
static inline void ChassisCore_IntegrateOdometry(
    ChassisCoreState *st, const float wheel_mmps[3], bool imu_ready, float gyro_z_mradps, float dt_s)
{
    ChassisCore_AdvanceOdometry(st, wheel_mmps, imu_ready, gyro_z_mradps, NULL, dt_s);
}

static inline void ChassisCore_QueueFrame(ChassisCoreState *st, const uint8_t *frame, size_t len)
{
    if ((st == NULL) || (frame == NULL) || (len == 0U) || (len > SERIAL_FRAME_MAX_BYTES))
    {
        return;
    }
    if ((st->tx_len + len) > sizeof(st->tx_frame))
    {
        st->tx_dropped += 1U;
        return;
    }
    memcpy(st->tx_frame + st->tx_len, frame, len);
    st->tx_len += len;
}

static inline void ChassisCore_QueueGripperAckFor(
    ChassisCoreState *st, uint32_t req_id, uint8_t status, int16_t pos_01deg)
{
    ChassisGripperAckFrame ack;
    uint8_t bytes[16];
    size_t len = 0U;
    if (st == NULL)
    {
        return;
    }
    ack.req_id = req_id;
    ack.status = status;
    ack.gripper_pos_01deg = pos_01deg;
    len = ChassisProtocol_EncodeGripperAck(&ack, bytes);
    ChassisCore_QueueFrame(st, bytes, len);
}

static inline void ChassisCore_QueueGripperAck(ChassisCoreState *st, uint8_t status)
{
    if (st == NULL)
    {
        return;
    }
    ChassisCore_QueueGripperAckFor(st, st->gripper_req_id, status, st->gripper_pos_01deg);
}

static inline void ChassisCore_CompleteGripper(
    ChassisCoreState *st, uint8_t terminal_status, int16_t pos_01deg)
{
    if ((st == NULL) || (st->gripper_busy == 0U))
    {
        return;
    }
    if ((terminal_status != CHASSIS_GRIPPER_REACHED) &&
        (terminal_status != CHASSIS_GRIPPER_STALLED) &&
        (terminal_status != CHASSIS_GRIPPER_TIMEOUT))
    {
        return;
    }
    st->gripper_busy = 0U;
    st->gripper_pos_01deg = pos_01deg;
    st->gripper_state = terminal_status;
    ChassisCore_QueueGripperAck(st, terminal_status);
}

static inline void ChassisCore_CheckWatchdog(ChassisCoreState *st, uint32_t now_ms)
{
    if (!st->cmd_seen || !ChassisCore_ElapsedExceeds(now_ms, st->last_cmd_ms, CHASSIS_CORE_WATCHDOG_MS))
    {
        return;
    }
    ChassisCore_ZeroCommand(st);
    if (st->mode != CHASSIS_MODE_ESTOP_BRAKE)
    {
        st->mode = CHASSIS_MODE_DISABLE;
    }
    st->flags = (uint8_t)((st->flags | CHASSIS_FLAG_WATCHDOG_LATCHED) & (uint8_t)~CHASSIS_FLAG_ENABLED);
    st->disable_streak = 0U;
}

static inline void ChassisCore_ApplyVelocity(ChassisCoreState *st, const ChassisVelocityCmd *cmd, uint32_t now_ms)
{
    uint8_t latched = 0U;
    if ((st == NULL) || (cmd == NULL) || (cmd->mode > CHASSIS_MODE_ESTOP_BRAKE))
    {
        return;
    }
    /* 控制拍先收帧再执行 Tick，必须在刷新时间戳前检查上一次命令。 */
    ChassisCore_CheckWatchdog(st, now_ms);
    latched = (uint8_t)((st->flags & CHASSIS_FLAG_WATCHDOG_LATCHED) != 0U);
    st->last_cmd_seq = cmd->seq;
    st->last_cmd_ms = now_ms;
    st->cmd_seen = 1U;
    /* 看门狗已锁存时仍应响应主动刹车，不允许使能命令降级制动。 */
    if (cmd->mode == CHASSIS_MODE_ESTOP_BRAKE)
    {
        st->mode = CHASSIS_MODE_ESTOP_BRAKE;
        st->disable_streak = 0U;
        st->flags = (uint8_t)(st->flags & (uint8_t)~CHASSIS_FLAG_ENABLED);
        ChassisCore_ZeroCommand(st);
        return;
    }
    if (latched)
    {
        if (cmd->mode == CHASSIS_MODE_DISABLE)
        {
            if (st->disable_streak < 255U)
            {
                st->disable_streak = (uint8_t)(st->disable_streak + 1U);
            }
            if (st->disable_streak >= CHASSIS_CORE_UNLOCK_FRAMES)
            {
                st->mode = CHASSIS_MODE_DISABLE;
                st->flags = (uint8_t)(st->flags & (uint8_t)~CHASSIS_FLAG_WATCHDOG_LATCHED);
                st->disable_streak = 0U;
            }
        }
        else
        {
            st->disable_streak = 0U;
        }
        ChassisCore_ZeroCommand(st);
        return;
    }
    st->disable_streak = 0U;
    /* 急停后先显式退出至失能。即使两帧在同一次串口解析中到达，
     * 排队的 Enable 也不能覆盖主动制动。看门狗解锁仍须上方三帧。 */
    if (st->mode == CHASSIS_MODE_ESTOP_BRAKE && cmd->mode == CHASSIS_MODE_ENABLE)
    {
        ChassisCore_ZeroCommand(st);
        return;
    }
    if ((st->flags & CHASSIS_FLAG_MOTOR_FAULT) != 0U)
    {
        st->mode = CHASSIS_MODE_DISABLE;
        ChassisCore_ZeroCommand(st);
        st->flags = (uint8_t)(st->flags & (uint8_t)~CHASSIS_FLAG_ENABLED);
        return;
    }
    st->mode = cmd->mode;
    if (cmd->mode == CHASSIS_MODE_ENABLE)
    {
        st->cmd_vx_mmps = (float)cmd->vx_mmps;
        st->cmd_vy_mmps = (float)cmd->vy_mmps;
        st->cmd_wz_mradps = (float)cmd->wz_mradps;
        st->flags = (uint8_t)(st->flags | CHASSIS_FLAG_ENABLED);
    }
    else
    {
        st->cmd_vx_mmps = 0.0f;
        st->cmd_vy_mmps = 0.0f;
        st->cmd_wz_mradps = 0.0f;
        st->flags = (uint8_t)(st->flags & (uint8_t)~CHASSIS_FLAG_ENABLED);
    }
    ChassisCore_UpdateWheelCommand(st);
}

static inline void ChassisCore_ApplyGripper(ChassisCoreState *st, const ChassisGripperCmd *cmd, uint32_t now_ms)
{
    uint8_t status = CHASSIS_GRIPPER_REJECTED;
    int16_t pos = 0;
    uint32_t timeout_ms;
    if ((st == NULL) || (cmd == NULL))
    {
        return;
    }
    if ((st->mode == CHASSIS_MODE_ESTOP_BRAKE) || ((st->flags & CHASSIS_FLAG_WATCHDOG_LATCHED) != 0U))
    {
        /* 拒绝本次请求，不覆盖已交给执行器的事务及其终态回执。 */
        ChassisCore_QueueGripperAckFor(st, cmd->req_id, CHASSIS_GRIPPER_REJECTED, st->gripper_pos_01deg);
        return;
    }
    /* 上位机每 50 ms 最多重发两次。短窗口内只补回执，重启后允许复用序号。 */
    timeout_ms = cmd->timeout_ms > 0U ? (uint32_t)cmd->timeout_ms : 1500U;
    if ((st->gripper_req_id == cmd->req_id) &&
        (st->gripper_action == cmd->action) &&
        (st->gripper_target_01deg == cmd->target_01deg) &&
        (st->gripper_timeout_ms == timeout_ms) &&
        !ChassisCore_ElapsedExceeds(now_ms, st->gripper_start_ms, CHASSIS_CORE_GRIPPER_RETRY_MS))
    {
        ChassisCore_QueueGripperAck(st, st->gripper_state);
        return;
    }
    pos = st->gripper_pos_01deg;
    if (cmd->action > CHASSIS_GRIPPER_RESET)
    {
        if (st->gripper_busy != 0U)
        {
            ChassisCore_QueueGripperAckFor(st, cmd->req_id, CHASSIS_GRIPPER_REJECTED, pos);
            return;
        }
        st->gripper_req_id = cmd->req_id;
        st->gripper_action = cmd->action;
        st->gripper_target_01deg = cmd->target_01deg;
        st->gripper_start_ms = now_ms;
        st->gripper_timeout_ms = timeout_ms;
        st->gripper_state = CHASSIS_GRIPPER_REJECTED;
        ChassisCore_QueueGripperAck(st, CHASSIS_GRIPPER_REJECTED);
        return;
    }
    status = CHASSIS_GRIPPER_MOVING;
    if (st->gripper_hook != NULL)
    {
        status = st->gripper_hook(st->gripper_user, cmd, &pos);
    }
    if ((status == CHASSIS_GRIPPER_REJECTED) && (st->gripper_busy != 0U))
    {
        ChassisCore_QueueGripperAckFor(st, cmd->req_id, CHASSIS_GRIPPER_REJECTED, st->gripper_pos_01deg);
        return;
    }
    st->gripper_req_id = cmd->req_id;
    st->gripper_action = cmd->action;
    st->gripper_target_01deg = cmd->target_01deg;
    st->gripper_start_ms = now_ms;
    st->gripper_timeout_ms = timeout_ms;
    st->gripper_pos_01deg = pos;
    st->gripper_state = status;
    st->gripper_busy = (status == CHASSIS_GRIPPER_MOVING) ? 1U : 0U;
    ChassisCore_QueueGripperAck(st, status);
}

static inline void ChassisCore_DispatchFrame(
    ChassisCoreState *st, const SerialFrame *frame, uint32_t now_ms)
{
    if (frame->msg_id == CHASSIS_MSG_VELOCITY_CMD)
    {
        ChassisVelocityCmd cmd;
        if (ChassisProtocol_DecodeVelocityCmd(frame, &cmd))
        {
            ChassisCore_ApplyVelocity(st, &cmd, now_ms);
        }
    }
    else if (frame->msg_id == CHASSIS_MSG_GRIPPER_CMD)
    {
        ChassisGripperCmd cmd;
        if (ChassisProtocol_DecodeGripperCmd(frame, &cmd))
        {
            ChassisCore_ApplyGripper(st, &cmd, now_ms);
        }
    }
}

static inline void ChassisCore_OnRxBytes(
    ChassisCoreState *st, const uint8_t *bytes, size_t len, uint32_t now_ms)
{
    size_t i = 0U;
    if ((st == NULL) || (bytes == NULL))
    {
        return;
    }
    for (i = 0U; i < len; ++i)
    {
        SerialFrame frame;
        if (SerialFrame_ParserFeedByte(&st->parser, bytes[i], &frame) == 0)
        {
            continue;
        }
        do
        {
            ChassisCore_DispatchFrame(st, &frame, now_ms);
        } while (SerialFrame_ParserTryPop(&st->parser, &frame) != 0);
    }
}

static inline void ChassisCore_TickWithHeading(
    ChassisCoreState *st, uint32_t now_ms,
    const float wheel_mmps_meas[3], bool imu_ready, float gyro_z_mradps, const float *yaw_rad)
{
    float dt_s = 0.001f;
    bool integrate = true;
    if (st == NULL)
    {
        return;
    }
    if (st->has_tick_ms == 0U)
    {
        st->last_tick_ms = now_ms;
        st->has_tick_ms = 1U;
        dt_s = 0.001f;
    }
    else
    {
        const int32_t diff = (int32_t)(now_ms - st->last_tick_ms);
        if ((diff >= 1) && (diff <= 50))
        {
            dt_s = (float)diff * 0.001f;
            st->last_tick_ms = now_ms;
        }
        else if (diff > 50)
        {
            dt_s = 0.001f;
            st->last_tick_ms = now_ms;
        }
        else
        {
            integrate = false;
        }
    }
    if (integrate)
    {
        ChassisCore_AdvanceOdometry(st, wheel_mmps_meas, imu_ready, gyro_z_mradps, yaw_rad, dt_s);
    }
    else if (imu_ready && isfinite(gyro_z_mradps) && (!yaw_rad || isfinite(*yaw_rad)))
    {
        st->gyro_z_mradps = gyro_z_mradps;
        st->flags |= CHASSIS_FLAG_IMU_READY;
    }
    else
    {
        st->gyro_z_mradps = 0;
        st->flags &= (uint8_t)~CHASSIS_FLAG_IMU_READY;
    }
    if ((st->flags & CHASSIS_FLAG_MOTOR_FAULT) != 0U)
    {
        ChassisCore_ZeroCommand(st);
        st->flags = (uint8_t)(st->flags & (uint8_t)~CHASSIS_FLAG_ENABLED);
    }
    ChassisCore_CheckWatchdog(st, now_ms);
    ChassisCore_UpdateWheelCommand(st);
    if ((st->gripper_busy != 0U) &&
        ChassisCore_ElapsedAtLeast(now_ms, st->gripper_start_ms, st->gripper_timeout_ms))
    {
        ChassisCore_CompleteGripper(st, CHASSIS_GRIPPER_TIMEOUT, st->gripper_pos_01deg);
    }
}

static inline void ChassisCore_Tick1kHz(
    ChassisCoreState *st, uint32_t now_ms,
    const float wheel_mmps_meas[3], bool imu_ready, float gyro_z_mradps)
{
    ChassisCore_TickWithHeading(st, now_ms, wheel_mmps_meas, imu_ready, gyro_z_mradps, NULL);
}

static inline size_t ChassisCore_BuildTelemetryFrame(
    const ChassisCoreState *st, uint32_t now_ms, uint8_t *out_bytes)
{
    ChassisTelemetryFrame frame;
    if ((st == NULL) || (out_bytes == NULL))
    {
        return 0U;
    }
    ChassisCore_RefreshTelemetry(st, now_ms, &frame);
    return ChassisProtocol_EncodeTelemetry(&frame, out_bytes);
}

#ifdef __cplusplus
}
#endif

#endif /* RESCUE_CHASSIS_CORE_H */
