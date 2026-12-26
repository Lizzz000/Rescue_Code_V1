#ifndef RESCUE_CHASSIS_CORE_H
#define RESCUE_CHASSIS_CORE_H

/* 可移植的三轮全向控制核心。只依赖协议头，电机和 IMU 由调用方每拍送进来。 */

#include <math.h>
#include <string.h>
#include "chassis_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CHASSIS_CORE_WATCHDOG_MS 250U
#define CHASSIS_CORE_UNLOCK_FRAMES 3U
#define CHASSIS_CORE_GRIPPER_RETRY_MS 200U
#define CHASSIS_CORE_PI 3.14159265358979323846f
#define CHASSIS_CORE_TWO_PI 6.28318530717958647692f
#define CHASSIS_CORE_TX_BUF_BYTES (SERIAL_FRAME_MAX_BYTES * 4U)

typedef uint8_t (*ChassisCore_GripperHook)(
    void *user, const ChassisGripperCmd *cmd, int16_t *pos_01deg);

typedef struct ChassisCoreState
{
    SerialFrameParserC parser;
    float radius_mm;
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
    uint32_t last_cmd_ms;
    uint32_t last_tick_ms;
    uint8_t has_tick_ms;
    float gyro_z_bias_mradps;
    float gyro_z_deadband_mradps;
    float max_wheel_mmps;
    float min_wheel_mmps;
    uint16_t battery_mv;
    int16_t gyro_z_mradps;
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

static inline void ChassisCore_Init(ChassisCoreState *st, float radius_mm)
{
    if (st == NULL)
    {
        return;
    }
    memset(st, 0, sizeof(*st));
    st->radius_mm = radius_mm > 1.0f ? radius_mm : 160.0f;
    st->gripper_state = CHASSIS_GRIPPER_IDLE;
    SerialFrame_ParserInit(&st->parser);
}

static inline void ChassisCore_SetGyroCalibration(
    ChassisCoreState *st, float bias_mradps, float deadband_mradps)
{
    if (st == NULL)
    {
        return;
    }
    st->gyro_z_bias_mradps = isfinite(bias_mradps) ? bias_mradps : 0.0f;
    st->gyro_z_deadband_mradps =
        (isfinite(deadband_mradps) && deadband_mradps > 0.0f) ? deadband_mradps : 0.0f;
}

static inline void ChassisCore_UpdateGyroBiasSample(
    ChassisCoreState *st, int16_t gyro_z_mradps, float alpha)
{
    float a = alpha;
    if ((st == NULL) || !isfinite(a))
    {
        return;
    }
    if (a < 0.0f)
    {
        a = 0.0f;
    }
    else if (a > 1.0f)
    {
        a = 1.0f;
    }
    st->gyro_z_bias_mradps += a * ((float)gyro_z_mradps - st->gyro_z_bias_mradps);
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
static inline void ChassisCore_DesaturateWheels(float wheel_mmps[3], float max_wheel_mmps)
{
    float peak = 0.0f;
    float scale = 1.0f;
    size_t i = 0U;
    if ((wheel_mmps == NULL) || !(max_wheel_mmps > 0.0f) || !isfinite(max_wheel_mmps))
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
    if (peak > max_wheel_mmps)
    {
        scale = max_wheel_mmps / peak;
        wheel_mmps[0] *= scale;
        wheel_mmps[1] *= scale;
        wheel_mmps[2] *= scale;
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

/* 车体 +X 向前、+Y 向左。轮序为后 180°、右前 -60°、左前 60°，正轮速沿逆时针切向。 */
static inline void ChassisCore_InverseKinematics(
    float vx_mmps, float vy_mmps, float wz_mradps, float radius_mm, float out_wheel_mmps[3])
{
    const float tangential = radius_mm * wz_mradps * 0.001f;
    if (out_wheel_mmps == NULL)
    {
        return;
    }
    out_wheel_mmps[0] = -vy_mmps + tangential;
    out_wheel_mmps[1] = (0.8660254037844386f * vx_mmps) + (0.5f * vy_mmps) + tangential;
    out_wheel_mmps[2] = (-0.8660254037844386f * vx_mmps) + (0.5f * vy_mmps) + tangential;
}

static inline void ChassisCore_ForwardKinematics(
    const float wheel_mmps[3], float radius_mm,
    float *vx_mmps, float *vy_mmps, float *wz_mradps)
{
    if (wheel_mmps == NULL)
    {
        return;
    }
    const float rear = wheel_mmps[0];
    const float right = wheel_mmps[1];
    const float left = wheel_mmps[2];
    if (vx_mmps != NULL)
    {
        *vx_mmps = (right - left) / 1.7320508075688772f;
    }
    if (vy_mmps != NULL)
    {
        *vy_mmps = (right + left - 2.0f * rear) / 3.0f;
    }
    if (wz_mradps != NULL)
    {
        if (radius_mm > 1.0e-3f)
        {
            *wz_mradps = ((rear + right + left) / (3.0f * radius_mm)) * 1000.0f;
        }
        else
        {
            *wz_mradps = 0.0f;
        }
    }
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
    out->gyro_z_mradps = st->gyro_z_mradps;
    out->battery_mv = st->battery_mv;
    out->gripper_pos_01deg = st->gripper_pos_01deg;
    out->flags = st->flags;
    out->gripper_state = st->gripper_state;
}

/* 用轮速正解得到车体速度，再用中点航向把它旋到里程计坐标。 */
static inline void ChassisCore_IntegrateOdometry(
    ChassisCoreState *st, const float wheel_mmps[3],
    bool imu_ready, int16_t gyro_z_mradps, float dt_s)
{
    float vx = 0.0f;
    float vy = 0.0f;
    float wz = 0.0f;
    float yaw_rate = 0.0f;
    float dpsi = 0.0f;
    float mid = 0.0f;
    float cosine = 0.0f;
    float sine = 0.0f;
    if ((st == NULL) || !isfinite(dt_s) ||
        !(dt_s > 0.0f && dt_s <= 0.5f))
    {
        return;
    }
    /* 轮速缺失时冻结位姿，避免将目标速度或上一拍速度当作反馈。 */
    if ((wheel_mmps == NULL) || !isfinite(wheel_mmps[0]) ||
        !isfinite(wheel_mmps[1]) || !isfinite(wheel_mmps[2]))
    {
        st->meas_vx_mmps = 0.0f;
        st->meas_vy_mmps = 0.0f;
        st->meas_wz_mradps = 0.0f;
        return;
    }
    ChassisCore_ForwardKinematics(wheel_mmps, st->radius_mm, &vx, &vy, &wz);
    st->meas_vx_mmps = vx;
    st->meas_vy_mmps = vy;
    st->meas_wz_mradps = wz;
    if (imu_ready)
    {
        float corr_gyro = (float)gyro_z_mradps - st->gyro_z_bias_mradps;
        if ((st->gyro_z_deadband_mradps > 0.0f) && (fabsf(corr_gyro) < st->gyro_z_deadband_mradps))
        {
            corr_gyro = 0.0f;
        }
        st->gyro_z_mradps = ChassisCore_SaturateI16(corr_gyro);
        yaw_rate = corr_gyro * 0.001f;
    }
    else
    {
        st->gyro_z_mradps = gyro_z_mradps;
        yaw_rate = wz * 0.001f;
    }
    dpsi = yaw_rate * dt_s;
    mid = st->yaw_rad + (0.5f * dpsi);
    cosine = cosf(mid);
    sine = sinf(mid);
    st->x_mm += ((cosine * vx) - (sine * vy)) * dt_s;
    st->y_mm += ((sine * vx) + (cosine * vy)) * dt_s;
    st->yaw_rad = ChassisCore_WrapAngle(st->yaw_rad + dpsi);
    if (imu_ready)
    {
        st->flags = (uint8_t)(st->flags | CHASSIS_FLAG_IMU_READY);
    }
    else
    {
        st->flags = (uint8_t)(st->flags & (uint8_t)~CHASSIS_FLAG_IMU_READY);
    }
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

static inline void ChassisCore_ApplyVelocity(ChassisCoreState *st, const ChassisVelocityCmd *cmd, uint32_t now_ms)
{
    uint8_t latched = 0U;
    if ((st == NULL) || (cmd == NULL) || (cmd->mode > CHASSIS_MODE_ESTOP_BRAKE))
    {
        return;
    }
    latched = (uint8_t)((st->flags & CHASSIS_FLAG_WATCHDOG_LATCHED) != 0U);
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
    ChassisCore_InverseKinematics(
        st->cmd_vx_mmps, st->cmd_vy_mmps, st->cmd_wz_mradps, st->radius_mm, st->cmd_wheel_mmps);
    ChassisCore_ApplyMinWheelSpeed(st->cmd_wheel_mmps, st->min_wheel_mmps);
    ChassisCore_DesaturateWheels(st->cmd_wheel_mmps, st->max_wheel_mmps);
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

static inline void ChassisCore_Tick1kHz(
    ChassisCoreState *st, uint32_t now_ms,
    const float wheel_mmps_meas[3], bool imu_ready, int16_t gyro_z_mradps)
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
        ChassisCore_IntegrateOdometry(st, wheel_mmps_meas, imu_ready, gyro_z_mradps, dt_s);
    }
    if ((st->flags & CHASSIS_FLAG_MOTOR_FAULT) != 0U)
    {
        ChassisCore_ZeroCommand(st);
        st->flags = (uint8_t)(st->flags & (uint8_t)~CHASSIS_FLAG_ENABLED);
    }
    if ((st->cmd_seen != 0U) && ChassisCore_ElapsedExceeds(now_ms, st->last_cmd_ms, CHASSIS_CORE_WATCHDOG_MS))
    {
        ChassisCore_ZeroCommand(st);
        if (st->mode != CHASSIS_MODE_ESTOP_BRAKE)
        {
            st->mode = CHASSIS_MODE_DISABLE;
        }
        st->flags = (uint8_t)((st->flags | CHASSIS_FLAG_WATCHDOG_LATCHED) & (uint8_t)~CHASSIS_FLAG_ENABLED);
        st->disable_streak = 0U;
    }
    if ((st->gripper_busy != 0U) &&
        ChassisCore_ElapsedAtLeast(now_ms, st->gripper_start_ms, st->gripper_timeout_ms))
    {
        ChassisCore_CompleteGripper(st, CHASSIS_GRIPPER_TIMEOUT, st->gripper_pos_01deg);
    }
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
