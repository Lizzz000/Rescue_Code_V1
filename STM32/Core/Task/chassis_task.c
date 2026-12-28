#include "chassis_task.h"

#include <math.h>
#include <string.h>

#include "BMI088driver.h"
#include "heading_eskf.h"
#include "bsp_adc.h"
#include "bsp_led.h"
#include "bsp_usart.h"
#include "chassis_calibration.h"
#include "chassis_core.h"
#include "dm_motor_ctrl.h"
#include "wheel_encoder.h"

#ifndef CHASSIS_MOTOR_DIAGNOSTICS
#define CHASSIS_MOTOR_DIAGNOSTICS 1
#endif

/* 与 robot.yaml 的 chassis 一致，轮缘合速上限按各轮标定旋臂计算。 */
#define MAX_LINEAR_MMPS        800.0f
#define MAX_YAW_RAD_S          3.5f
#define CHASSIS_CTRL_PERIOD_MS 2U    /* 500 Hz 速度环下发 */
#define CHASSIS_POLL_PERIOD_MS 10U   /* 100 Hz 失能轮速查询与遥测 */
#define CHASSIS_AUX_PERIOD_MS  100U  /* 10 Hz 电池电压与 RGB 灯状态 */
#define MOTOR_POWER_RETRY_MS   500U  /* 电机独立供电，首轮未应答时低频重试 */
#define MOTOR_CONFIG_RETRIES   3U    /* 握手后每个步骤的额外发送次数 */
#define MOTOR_TIMEOUT          2000U /* RID_TIMEOUT 寄存器原值 */
#define MOTOR_KP_ASR           0.013f
#define MOTOR_KI_ASR           0.002f
#define WHEEL_QUIET_MS         120U
#define WHEEL_QUIET_COUNTS     7  /* PMAX=12.5 时实测静置峰峰 4~5 码，保留余量 */
#define WHEEL_NOISE_RAD_S      0.12f
#define WHEEL_FILTER_MS        2.0f
#define TRACK_SPEED_RAD_S      2.0f   /* 仅在三轮均低速时按实际轮角修正 */
#define TRACK_KP_PER_S         2.0f
#define TRACK_DEADBAND_RAD     0.003f
#define TRACK_MAX_ERROR_RAD    0.05f
#define TRACK_MAX_FRACTION     0.15f
#define TRACK_FRESH_MS         6U
#define TRACK_YAW_MARGIN_MRAD_S 25.0f /* 角速度微小波动不切换轮角补偿 */
#define WHEEL_SLEW_RAD_S2      150.0f

/* 大疆 C 板 RGB 状态指示色 (0xAARRGGBB) */
#define LED_COLOR_CONFIGURE    0x80800080U /* 紫：配置 DM-H3510 寄存器 */
#define LED_COLOR_IMU_WAIT     0x800000FFU /* 蓝：等待 BMI088 静止零偏 */
#define LED_COLOR_DISABLED     0x8000FFFFU /* 青：就绪待命 */
#define LED_COLOR_RUNNING      0x8000FF00U /* 绿：使能运行 */
#define LED_COLOR_WARN         0x80FFFF00U /* 黄：看门狗锁存或急停 */
#define LED_COLOR_FAULT        0xFFFF0000U /* 红：电机/总线故障 */

/* 运动学、静止观测和 0x12 统一按后、右前、左前排列。底盘逆时针自转时
 * 逻辑轮速为正。反馈和命令在此共用同一映射，驱动仍按 CAN ID 收发。 */
static const struct
{
    motor_t *motor;
    float sign;
} wheel_drive[num] = {
    {&motor[MOTOR_REAR],        -1.0f},
    {&motor[MOTOR_FRONT_RIGHT], -1.0f},
    {&motor[MOTOR_FRONT_LEFT],  -1.0f}
};

typedef enum
{
    CHASSIS_DRV_CONFIGURE = 0,
    CHASSIS_DRV_WAIT_POWER,
    CHASSIS_DRV_DISABLED,
    CHASSIS_DRV_ENABLING,
    CHASSIS_DRV_RUNNING,
    CHASSIS_DRV_FAILED
} chassis_drive_state_e;

typedef struct
{
    ChassisCoreState core;
    HeadingEskf heading;
    uint32_t stop_rx_count[num];
    uint32_t sample_ms[num];
    int32_t angle_mrad[num];
    int32_t reported_mrad[num];
    int32_t rate_mradps[num];
    float remainder_mrad[num];
    bool sampled[num];
    bool wheels_valid;
    chassis_drive_state_e state;
    size_t config_step;
    uint8_t config_unsent;
    uint8_t config_retries;
    uint32_t last_send_ms;
    uint32_t last_report_ms;
    uint32_t last_aux_ms;
    uint32_t enable_ms;
    bool send_failed;
    bool fault_reported;
    uint32_t motion_ms[num];
    int encoder_anchor[num];
    uint32_t disabled_ms;
    float correction_rad_s[num]; /* 与 motor[] 一样按 CAN ID 排列 */
    uint8_t scale_index;
    EncoderTracker encoder;
    float common_yaw_rad;
    bool common_yaw_valid;
    float reference_rad_s[num]; /* 逻辑轮序，数值沿用电机轴正向 */
    float error_rad[num];
    bool tracking;
} chassis_move_t;

static chassis_move_t chassis_move;

static uint8_t reject_gripper(void *user, const ChassisGripperCmd *cmd, int16_t *pos)
{
    (void)user;
    (void)cmd;
    (void)pos;
    return CHASSIS_GRIPPER_REJECTED;
}

void chassis_task_init(void)
{
    memset(&chassis_move, 0, sizeof(chassis_move));
    bsp_led_init();
    bsp_adc_init();
    BMI088_gyro_init();
    if (!ChassisCore_Init(&chassis_move.core, chassis_calibration))
    {
        chassis_move.state = CHASSIS_DRV_FAILED;
    }
    chassis_move.core.gripper_hook = reject_gripper;
    chassis_move.core.battery_mv = bsp_adc_read_battery_mv();
    dm_motor_init();
    for (unsigned i = 0; i < num; ++i)
    {
        dm_motor_set_vel((motor_num)i, 0.0f);
        /* 必须由本次上电读回，不能用预设映射值代替反馈标定。 */
        motor[i].tmp.PMAX = motor[i].tmp.VMAX = motor[i].tmp.TMAX = 0.0f;
    }
    aRGB_led_show(LED_COLOR_CONFIGURE);
}

static uint8_t write_motor_setting(const motor_t *m, uint8_t rid)
{
    float_type_u value;
    switch (rid)
    {
        case RID_MST_ID:  value.u_val = m->mst_id; break;
        case RID_CMODE:   value.u_val = spd_mode; break;
        case RID_TIMEOUT: value.u_val = MOTOR_TIMEOUT; break;
        case RID_KP_ASR:  value.f_val = MOTOR_KP_ASR; break;
        case RID_KI_ASR:  value.f_val = MOTOR_KI_ASR; break;
        default: return 1U;
    }
    return write_motor_data(m->id, rid, value.b_val[0], value.b_val[1], value.b_val[2], value.b_val[3]);
}

/* 每台电机只挂一个请求。写入只改 RAM，紧接着读回核验。 */
static const struct
{
    uint8_t rid;
    bool write;
} motor_config[] = {
    {RID_MST_ID, true},  {RID_MST_ID, false},
    {RID_CMODE, true},   {RID_CMODE, false},
    {RID_TIMEOUT, true}, {RID_TIMEOUT, false},
    {RID_KP_ASR, true},  {RID_KP_ASR, false},
    {RID_KI_ASR, true},  {RID_KI_ASR, false},
    {RID_PMAX, false},   {RID_VMAX, false}, {RID_TMAX, false}
};

static bool config_readback_ok(const motor_t *m, uint8_t rid)
{
    const esc_inf_t *p = &m->tmp;
    switch (rid)
    {
        case RID_MST_ID:  return p->MST_ID == m->mst_id;
        case RID_CMODE:   return p->cmode == spd_mode;
        case RID_TIMEOUT: return p->TIMEOUT == MOTOR_TIMEOUT;
        case RID_KP_ASR:  return isfinite(p->KP_ASR) && fabsf(p->KP_ASR - MOTOR_KP_ASR) <= 1e-6f;
        case RID_KI_ASR:  return isfinite(p->KI_ASR) && fabsf(p->KI_ASR - MOTOR_KI_ASR) <= 1e-6f;
        case RID_PMAX:    return isfinite(p->PMAX) && p->PMAX > 0.0f;
        case RID_VMAX:    return isfinite(p->VMAX) && p->VMAX > 0.0f;
        case RID_TMAX:    return isfinite(p->TMAX) && p->TMAX > 0.0f;
        default:          return false;
    }
}

static void send_config_step(uint32_t now, unsigned mask)
{
    const size_t index = chassis_move.config_step - 1U;
    const uint8_t rid = motor_config[index].rid;
    chassis_move.last_send_ms = now;
    chassis_move.config_unsent = 0U;
    for (unsigned i = 0; i < num; ++i)
    {
        if ((mask & (1U << i)) == 0U) {continue;}
        const uint8_t failed = motor_config[index].write ?
            write_motor_setting(&motor[i], rid) : read_motor_data(motor[i].id, rid);
        if (!failed) {continue;}
        /* 首次握手发送失败不能当成电机未上电。后续入队失败也计入本步重试。 */
        if (index == 0U)
        {
            chassis_move.state = CHASSIS_DRV_FAILED;
            return;
        }
        chassis_move.config_unsent |= 1U << i;
    }
}

static void chassis_configure_motors(uint32_t now)
{
    const size_t step = chassis_move.config_step; /* 0 表示尚未握手，其余为当前步骤号 */
    if (step != 0U)
    {
        unsigned missing = chassis_move.config_unsent;
        for (unsigned i = 0; i < num; ++i)
        {
            if (motor[i].tmp.pending_reg_cmd || (!motor_config[step - 1U].write &&
                !config_readback_ok(&motor[i], motor_config[step - 1U].rid)))
            {
                missing |= 1U << i;
            }
        }
        if (missing)
        {
            const uint32_t elapsed = now - chassis_move.last_send_ms;
            if (elapsed <= DM_MOTOR_OFFLINE_MS) {return;}
            if (step == 1U)
            {
                chassis_move.state = CHASSIS_DRV_WAIT_POWER;
                if (elapsed < MOTOR_POWER_RETRY_MS) {return;}
            }
            else
            {
                if (chassis_move.config_retries >= MOTOR_CONFIG_RETRIES)
                {
                    chassis_move.state = CHASSIS_DRV_FAILED;
                    return;
                }
                ++chassis_move.config_retries;
            }
            send_config_step(now, missing);
            return;
        }
    }
    if (step == sizeof(motor_config) / sizeof(motor_config[0]))
    {
        for (unsigned i = 0; i < num; ++i)
        {
            motor_t *m = wheel_drive[i].motor;
            const float drive_limit = m->tmp.VMAX * chassis_move.core.geometry.wheel_radius_mm[i];
            const float body_limit = MAX_LINEAR_MMPS + MAX_YAW_RAD_S * chassis_calibration[i][2];
            chassis_move.core.wheel_limit_mmps[i] = fminf(drive_limit, body_limit);
            m->para.online = 0U;
        }
        chassis_move.state = CHASSIS_DRV_DISABLED;
        chassis_move.disabled_ms = now;
        /* 本拍查询三轮，不能拿寄存器应答当作在线反馈。 */
        chassis_move.last_send_ms = now - CHASSIS_POLL_PERIOD_MS;
        chassis_move.last_report_ms = now;
        chassis_move.last_aux_ms = now;
        return;
    }
    chassis_move.state = CHASSIS_DRV_CONFIGURE;
    chassis_move.config_retries = 0U;
    ++chassis_move.config_step;
    send_config_step(now, (1U << num) - 1U);
}

static void reset_tracking(void)
{
    chassis_move.tracking = false;
    memset(chassis_move.error_rad, 0, sizeof(chassis_move.error_rad));
}

/* 每个 CAN 样本只计算一次位置差。失能后保留测量，停车或重新使能时不追赶旧目标。 */
static ChassisEncoderStep measure_travel(uint32_t now, bool enabled, bool imu_ready,
                                         float yaw, float gyro)
{
    ChassisEncoderStep odom = {0};
    EncoderTracker *s = &chassis_move.encoder;
    if (!chassis_move.wheels_valid || (chassis_move.state == CHASSIS_DRV_ENABLING && !enabled))
    {
        s->initialized = false;
        chassis_move.common_yaw_valid = false;
        reset_tracking();
        return odom;
    }
    /* 与核心重复拍的跳过规则一致，保留尚未计入车体位移的编码器样本。 */
    if (chassis_move.core.has_tick_ms && (int32_t)(now - chassis_move.core.last_tick_ms) <= 0)
    {
        return odom;
    }
    EncoderSample samples[num];
    for (unsigned i = 0; i < num; ++i)
    {
        const motor_t *m = wheel_drive[i].motor;
        samples[i] = (EncoderSample){m->para.last_rx_tick, (uint16_t)m->para.p_int,
                                     m->tmp.PMAX, m->tmp.VMAX};
    }
    EncoderStep step;
    const bool continuous = WheelEncoder_Update(s, samples, now, &step);
    const uint32_t age = now - s->common_ms;
    if (!continuous || !enabled || !imu_ready || age > TRACK_FRESH_MS ||
        step.elapsed_ms > TRACK_FRESH_MS)
    {
        reset_tracking();
    }
    if (!imu_ready) {chassis_move.common_yaw_valid = false;}
    if (continuous && !step.elapsed_ms) {return odom;}
    const float end = yaw - gyro * (float)age * 0.001f;
    const bool integrate = continuous && chassis_move.common_yaw_valid && imu_ready;
    odom.start_yaw_rad = chassis_move.common_yaw_rad;
    odom.end_yaw_rad = end;
    chassis_move.common_yaw_rad = end;
    chassis_move.common_yaw_valid = imu_ready && s->initialized;
    for (unsigned i = 0; i < num; ++i)
    {
        const float measured = step.delta_rad[i];
        const float logical = wheel_drive[i].sign * measured;
        if (integrate) {odom.wheel_mm[i] = logical * chassis_move.core.geometry.wheel_radius_mm[i];}
        const float mrad = logical * 1000.0f + chassis_move.remainder_mrad[i];
        const int32_t whole = (int32_t)lroundf(mrad);
        chassis_move.angle_mrad[i] = (int32_t)((uint32_t)chassis_move.angle_mrad[i] + (uint32_t)whole);
        chassis_move.remainder_mrad[i] = mrad - whole;
        /* 静置小幅跳码仅冻结显示值，真实增量始终保留，慢动越出静置窗后追平。 */
        if (chassis_move.rate_mradps[i] || now - chassis_move.motion_ms[i] < WHEEL_QUIET_MS)
        {
            chassis_move.reported_mrad[i] = chassis_move.angle_mrad[i];
        }
        if (chassis_move.tracking)
        {
            const float expected = chassis_move.reference_rad_s[i] * (float)step.elapsed_ms * 0.001f;
            const float error = chassis_move.error_rad[i] + expected - measured;
            chassis_move.error_rad[i] = fmaxf(-TRACK_MAX_ERROR_RAD, fminf(TRACK_MAX_ERROR_RAD, error));
        }
    }
    return odom;
}

/* 架空时速度码会在零点周围抖动。仅在同一只轮的编码器持续静止时抑制
 * 低速噪声，保持对慢转、失能滑行与回弹的响应。用 CAN 时间，不以缓存续期。 */
static float measured_wheel_rate(unsigned i, const motor_fbpara_t *fb)
{
    const int32_t delta = WheelEncoder_Difference((uint16_t)fb->p_int,
                                                 (uint16_t)chassis_move.encoder_anchor[i]);
    if (!chassis_move.sampled[i] || delta < -WHEEL_QUIET_COUNTS || delta > WHEEL_QUIET_COUNTS ||
        fabsf(fb->vel) > WHEEL_NOISE_RAD_S ||
        fb->last_rx_tick - chassis_move.sample_ms[i] > DM_MOTOR_OFFLINE_MS)
    {
        chassis_move.motion_ms[i] = fb->last_rx_tick;
        chassis_move.encoder_anchor[i] = fb->p_int;
    }
    if (fb->v_int == 2047 || fb->v_int == 2048 ||
        fb->last_rx_tick - chassis_move.motion_ms[i] >= WHEEL_QUIET_MS)
    {
        return 0.0f;
    }
    return fb->vel;
}

static bool chassis_feedback_update(uint32_t now, float wheels[num], bool *enabled)
{
    *enabled = true;
    bool all_ok = true;
    for (unsigned i = 0; i < num; ++i)
    {
        const motor_fbpara_t *fb = &motor[i].para;
        const bool faulted = !fb->online || fb->state > DM_STATE_ENABLE;
        if (faulted) {all_ok = false;}
    }
    if (!all_ok) {return false;}

    for (unsigned i = 0; i < num; ++i)
    {
        const motor_fbpara_t *fb = &wheel_drive[i].motor->para;
        const bool enabling = chassis_move.state == CHASSIS_DRV_ENABLING;
        const bool confirmed = fb->state == DM_STATE_ENABLE && (!enabling || fb->after_enable);
        if (!confirmed) {*enabled = false;}
        const float vel = wheel_drive[i].sign * measured_wheel_rate(i, fb);
        chassis_move.sampled[i] = !enabling || confirmed;
        chassis_move.sample_ms[i] = fb->last_rx_tick;
        chassis_move.rate_mradps[i] = (int32_t)lroundf(vel * 1000.0f);
        wheels[i] = vel * chassis_move.core.geometry.wheel_radius_mm[i];
    }
    (void)now;
    return true;
}

/* 速度码为零时编码器仍可能缓慢移动。三轮均须通过位置静止窗口，
 * 且反馈来自同一轮询周期并未消费，才可用于陀螺仪零偏观测。 */
static WheelObservation wheel_observation(uint32_t now, bool healthy, const float wheels[num])
{
    const ChassisCoreState *c = &chassis_move.core;
    if (chassis_move.state == CHASSIS_DRV_ENABLING ||
        c->cmd_vx_mmps != 0.0f || c->cmd_vy_mmps != 0.0f || c->cmd_wz_mradps != 0.0f)
    {
        return WHEELS_UNCERTAIN;
    }
    /* 仅首轮配置全部超时才允许单板观测。任何电机应答或运行中掉线均不适用。 */
    if (!healthy)
    {
        if (chassis_move.state != CHASSIS_DRV_WAIT_POWER ||
            c->mode != CHASSIS_MODE_DISABLE) {return WHEELS_UNCERTAIN;}
        for (unsigned i = 0; i < num; ++i)
        {
            if (!motor[i].tmp.pending_reg_cmd || motor[i].para.rx_cnt || motor[i].para.online)
            {
                return WHEELS_UNCERTAIN;
            }
        }
        return WHEELS_ABSENT;
    }
    bool fresh = true;
    for (unsigned i = 0; i < num; ++i)
    {
        const motor_fbpara_t *fb = &wheel_drive[i].motor->para;
        if (wheels[i] != 0.0f || fb->last_rx_tick - chassis_move.motion_ms[i] < WHEEL_QUIET_MS)
        {
            return WHEELS_UNCERTAIN;
        }
        if (fb->rx_cnt == chassis_move.stop_rx_count[i] || now - fb->last_rx_tick > 2U)
        {
            fresh = false;
        }
    }
    if (!fresh) {return WHEELS_WAITING;}
    for (unsigned i = 0; i < num; ++i)
    {
        chassis_move.stop_rx_count[i] = wheel_drive[i].motor->para.rx_cnt;
    }
    return WHEELS_STOPPED;
}

static void chassis_read_command(uint32_t now)
{
    uint8_t rx[128];
    const size_t len = bsp_usart_read(rx, sizeof(rx));
    if (len == BSP_USART_RX_LOST)
    {
        SerialFrame_ParserInit(&chassis_move.core.parser);
        ChassisCore_ZeroCommand(&chassis_move.core);
        return;
    }
    ChassisCore_OnRxBytes(&chassis_move.core, rx, len, now);
}

static void chassis_update_aux(uint32_t now)
{
    if (now - chassis_move.last_aux_ms < CHASSIS_AUX_PERIOD_MS)
    {
        return;
    }
    chassis_move.last_aux_ms = now;
    chassis_move.core.battery_mv = bsp_adc_read_battery_mv();

    uint32_t color = LED_COLOR_DISABLED;
    const uint8_t flags = chassis_move.core.flags;
    if (chassis_move.state == CHASSIS_DRV_CONFIGURE)
    {
        color = LED_COLOR_CONFIGURE;
    }
    else if (chassis_move.state == CHASSIS_DRV_FAILED || (flags & CHASSIS_FLAG_MOTOR_FAULT) != 0U)
    {
        color = LED_COLOR_FAULT;
    }
    else if (chassis_move.core.mode == CHASSIS_MODE_ESTOP_BRAKE ||
             (flags & CHASSIS_FLAG_WATCHDOG_LATCHED) != 0U)
    {
        color = LED_COLOR_WARN;
    }
    else if ((flags & CHASSIS_FLAG_IMU_READY) == 0U)
    {
        color = LED_COLOR_IMU_WAIT;
    }
    else if ((flags & CHASSIS_FLAG_ENABLED) != 0U)
    {
        color = LED_COLOR_RUNNING;
    }
    aRGB_led_show(color);
}

#if CHASSIS_MOTOR_DIAGNOSTICS
/* 仅 USART6。两个帧和主口的轮帧属于同一个主循环快照，不发额外 CAN 请求。
 * 每帧轮换一台电机的实际量程，避免把三台的 TMAX 或 VMAX 假设为相同。 */
static void motor_debug_report(uint32_t now, uint16_t seq, uint8_t mode)
{
    uint8_t raw[32], set[30], batch[sizeof(raw) + sizeof(set) + 12U];
    ChassisProtocol_PutU32(raw, now);
    ChassisProtocol_PutU16(raw + 4, seq);
    memcpy(set, raw, 6U);
    raw[6] = mode;
    raw[7] = motor[chassis_move.scale_index].id;
    for (unsigned i = 0; i < num; ++i)
    {
        const motor_fbpara_t *fb = &motor[i].para;
        const uint32_t age = now - fb->last_rx_tick;
        uint8_t *data = raw + 8U + 8U * i;
        /* 按电调原始前 6 字节恢复。速度码不做零点抑噪，也不反转极性。 */
        data[0] = (uint8_t)((fb->state << 4) | fb->id);
        data[1] = (uint8_t)(fb->p_int >> 8);
        data[2] = (uint8_t)fb->p_int;
        data[3] = (uint8_t)(fb->v_int >> 4);
        data[4] = (uint8_t)((fb->v_int << 4) | (fb->t_int >> 8));
        data[5] = (uint8_t)fb->t_int;
        data[6] = fb->online && age <= DM_MOTOR_OFFLINE_MS ? (uint8_t)age : UINT8_MAX;
        data[7] = (uint8_t)fb->rx_cnt;
        ChassisProtocol_PutI16(set + 6U + 2U * i, ChassisCore_SaturateI16(motor[i].ctrl.vel_set * 500.0f));
        ChassisProtocol_PutI16(set + 12U + 2U * i, ChassisCore_SaturateI16(chassis_move.correction_rad_s[i] * 1000.0f));
    }
    const esc_inf_t *m = &motor[chassis_move.scale_index].tmp;
    const float scale[3] = {m->PMAX, m->VMAX, m->TMAX};
    for (unsigned i = 0U; i < 3U; ++i)
    {
        uint32_t bits;
        memcpy(&bits, &scale[i], sizeof(bits));
        ChassisProtocol_PutU32(set + 18U + 4U * i, bits);
    }
    size_t n = SerialFrame_Encode(0x13U, raw, sizeof(raw), batch);
    n += SerialFrame_Encode(0x14U, set, sizeof(set), batch + n);
    if (n == sizeof(batch) && bsp_usart_debug_write(batch, n))
    {
        chassis_move.scale_index = (uint8_t)((chassis_move.scale_index + 1U) % num);
    }
}
#endif

static void chassis_telemetry_report(uint32_t now)
{
    ChassisCoreState *core = &chassis_move.core;
    const bool fault = (core->flags & CHASSIS_FLAG_MOTOR_FAULT) != 0U;
    const bool report_wheels = chassis_move.wheels_valid && !fault &&
        now - chassis_move.last_report_ms >= CHASSIS_POLL_PERIOD_MS;
#if CHASSIS_MOTOR_DIAGNOSTICS
    const bool debug_ready = report_wheels && core->tx_len == 0U;
#endif
    if (now - chassis_move.last_report_ms >= CHASSIS_POLL_PERIOD_MS ||
        (fault && !chassis_move.fault_reported))
    {
        uint8_t frame[SERIAL_FRAME_MAX_BYTES];
        if (report_wheels)
        {
            const size_t wheel_len = ChassisProtocol_EncodeWheels(
                now, core->last_cmd_seq, chassis_move.reported_mrad,
                chassis_move.rate_mradps, frame);
            ChassisCore_QueueFrame(core, frame, wheel_len);
        }
        const size_t len = ChassisCore_BuildTelemetryFrame(core, now, frame);
        ChassisCore_QueueFrame(core, frame, len);
        chassis_move.last_report_ms = now;
        chassis_move.fault_reported = fault;
    }
    if (core->tx_len && bsp_usart_write(core->tx_frame, core->tx_len))
    {
#if CHASSIS_MOTOR_DIAGNOSTICS
        /* 主口积压或丢弃了本拍的帧时，不把旧轮帧配上新的原始反馈。 */
        if (debug_ready && core->tx_len == CHASSIS_WHEELS_LEN + CHASSIS_TELEMETRY_LEN + 12U)
        {
            motor_debug_report(now, core->last_cmd_seq, core->mode);
        }
#endif
        ChassisCore_ConsumeTx(core, core->tx_len);
    }
}

static void chassis_disable_wheels(uint32_t now)
{
    reset_tracking();
    memset(chassis_move.reference_rad_s, 0, sizeof(chassis_move.reference_rad_s));
    memset(chassis_move.correction_rad_s, 0, sizeof(chassis_move.correction_rad_s));
    for (unsigned i = 0; i < num; ++i)
    {
        motor[i].ctrl.vel_set = 0.0f;
        chassis_move.send_failed |= disable_motor_mode(&hcan1, motor[i].id, SPD_MODE) != 0U;
    }
    chassis_move.state = CHASSIS_DRV_DISABLED;
    chassis_move.disabled_ms = now;
}

/* 失能重试不能刷新期限。只看电调状态，已失能车轮的滑行仍是有效反馈。 */
static bool disable_timed_out(uint32_t now)
{
    if (chassis_move.state != CHASSIS_DRV_DISABLED ||
        now - chassis_move.disabled_ms <= DM_MOTOR_OFFLINE_MS) {return false;}
    for (unsigned i = 0; i < num; ++i)
    {
        if (motor[i].para.online && motor[i].para.state == DM_STATE_ENABLE) {return true;}
    }
    return false;
}

/* Jetson 负责轨迹规划。这里在 500 Hz 发送拍上平滑串口阶跃，三轮共用
 * 增量系数以保留逆解方向。电机内部已经闭环，板上不再叠加速度积分器。 */
static bool update_speed_targets(const ChassisCoreState *core, bool enabled, uint32_t now)
{
    const bool drive = enabled && core->mode == CHASSIS_MODE_ENABLE;
    float target[num];
    float max_delta = 0.0f;
    bool moving = false;
    bool track = drive && chassis_move.encoder.initialized &&
        now - chassis_move.encoder.common_ms <= TRACK_FRESH_MS;
    for (unsigned i = 0; i < num; ++i)
    {
        target[i] = drive ? wheel_drive[i].sign * core->cmd_wheel_mmps[i] /
            core->geometry.wheel_radius_mm[i] : 0.0f;
        const float prev = chassis_move.reference_rad_s[i];
        const float delta = target[i] - prev;
        if (!isfinite(delta)) {return false;}
        if (fabsf(target[i]) > TRACK_SPEED_RAD_S || fabsf(prev) > TRACK_SPEED_RAD_S) {track = false;}
        if (target[i] * prev <= 0.0f) {chassis_move.error_rad[i] = 0.0f;}
        max_delta = fmaxf(max_delta, fabsf(delta));
        moving |= target[i] != 0.0f;
    }
    /* 零速、急停和未确认使能一拍清零。失能和故障另走直接关断路径。 */
    float alpha = 1.0f;
    const float step = WHEEL_SLEW_RAD_S2 * CHASSIS_CTRL_PERIOD_MS * 0.001f;
    if (moving && max_delta > 0.001f)
    {
        alpha = fminf(CHASSIS_CTRL_PERIOD_MS / (WHEEL_FILTER_MS + CHASSIS_CTRL_PERIOD_MS),
                      step / max_delta);
    }
    if (!track || !moving) {reset_tracking();}
    else {chassis_move.tracking = true;}
    const bool yaw_braking = core->cmd_vx_mmps == 0.0f && core->cmd_vy_mmps == 0.0f &&
        core->cmd_wz_mradps * core->gyro_z_mradps > 0.0f &&
        fabsf(core->gyro_z_mradps) > fabsf(core->cmd_wz_mradps) + TRACK_YAW_MARGIN_MRAD_S;
    for (unsigned i = 0; i < num; ++i)
    {
        motor_t *m = wheel_drive[i].motor;
        const float prev = chassis_move.reference_rad_s[i];
        const float base = alpha == 1.0f ? target[i] : prev + alpha * (target[i] - prev);
        chassis_move.reference_rad_s[i] = base;
        /* 串口给出速度轨迹。只比较平滑后基准的行程与实测位移，修正量不再积分。 */
        float desired = base;
        if (chassis_move.tracking && base * target[i] > 0.0f)
        {
            const float error = chassis_move.error_rad[i];
            const float limit = TRACK_MAX_FRACTION * fabsf(base);
            const float trim = TRACK_KP_PER_S * fmaxf(fabsf(error) - TRACK_DEADBAND_RAD, 0.0f);
            /* 纯旋转超速时不能用轮角追赶抵消 IMU 的降速修正。 */
            if (!yaw_braking || base * error < 0.0f) {desired += copysignf(fminf(trim, limit), error);}
        }
        const float speed_limit = core->wheel_limit_mmps[i] / core->geometry.wheel_radius_mm[i];
        const float actual = m->ctrl.vel_set;
        desired = fmaxf(-speed_limit, fminf(speed_limit, desired));
        m->ctrl.vel_set = moving ? fmaxf(actual - step, fminf(actual + step, desired)) : 0.0f;
        /* 反向/快速切换时，斜率限制留下的旧修正不能跨过基准零点。 */
        if (m->ctrl.vel_set != desired)
        {
            chassis_move.reference_rad_s[i] = m->ctrl.vel_set;
            chassis_move.error_rad[i] = 0.0f;
        }
        chassis_move.correction_rad_s[m - motor] = m->ctrl.vel_set - chassis_move.reference_rad_s[i];
    }
    return true;
}

static void chassis_control_loop(uint32_t now, bool healthy, bool enabled)
{
    const ChassisCoreState *core = &chassis_move.core;
    if (!healthy || core->mode == CHASSIS_MODE_DISABLE)
    {
        if (chassis_move.state != CHASSIS_DRV_DISABLED)
        {
            chassis_disable_wheels(now);
        }
        else if (now - chassis_move.last_send_ms >= CHASSIS_POLL_PERIOD_MS)
        {
            /* 失能期间仍查询实测转速，轮子滑行时里程计继续更新。 */
            for (unsigned i = 0; i < num; ++i)
            {
                if (motor[i].para.online && motor[i].para.state == DM_STATE_ENABLE)
                {
                    chassis_move.send_failed |=
                        disable_motor_mode(&hcan1, motor[i].id, SPD_MODE) != 0U;
                }
                else
                {
                    chassis_move.send_failed |= read_motor_ctrl_fbdata(motor[i].id) != 0U;
                }
            }
        }
        else {return;}
    }
    else if (chassis_move.state == CHASSIS_DRV_DISABLED)
    {
        for (unsigned i = 0; i < num; ++i)
        {
            chassis_move.send_failed |= enable_motor_mode(&hcan1, motor[i].id, SPD_MODE) != 0U;
        }
        dm_motor_begin_enable();
        /* 失能查询与使能后的高速反馈跨越不同采样周期，首帧只建立积分起点。 */
        memset(chassis_move.sampled, 0, sizeof(chassis_move.sampled));
        chassis_move.encoder.initialized = false;
        chassis_move.enable_ms = now;
        chassis_move.state = CHASSIS_DRV_ENABLING;
    }
    else if (now - chassis_move.last_send_ms >= CHASSIS_CTRL_PERIOD_MS)
    {
        /* 三轮均已使能才给非零速度。急停时保持速度环主动制动。 */
        if (enabled) {chassis_move.state = CHASSIS_DRV_RUNNING;}
        if (!update_speed_targets(core, enabled, now))
        {
            chassis_move.send_failed = true;
            chassis_disable_wheels(now);
            chassis_move.last_send_ms = now;
            return;
        }
        for (unsigned i = 0; i < num; ++i)
        {
            chassis_move.send_failed |= spd_ctrl(&hcan1, motor[i].id, motor[i].ctrl.vel_set) != 0U;
        }
    }
    else {return;}
    chassis_move.last_send_ms = now;
}

void chassis_task_tick(uint32_t now)
{
    /* CAN 断线后不能把旧速度带到下一个控制拍。 */
    if (bsp_can_abort_pending()) {chassis_move.send_failed = true;}
    if (chassis_move.state == CHASSIS_DRV_CONFIGURE || chassis_move.state == CHASSIS_DRV_WAIT_POWER)
    {
        chassis_configure_motors(now);
        if (chassis_move.state == CHASSIS_DRV_DISABLED)
        {
            chassis_move.fault_reported = true; /* 给首批反馈留出一个遥测周期。 */
        }
    }
    /* 配置时照常检查 IMU、解析指令、更新 LED 和遥测，禁止下发控制帧。 */
    const bool configured = chassis_move.state == CHASSIS_DRV_DISABLED ||
        chassis_move.state == CHASSIS_DRV_ENABLING || chassis_move.state == CHASSIS_DRV_RUNNING;
    dm_motor_poll_online(now);
    float wheels[num];
    bool enabled = false;
    const bool valid = configured && chassis_feedback_update(now, wheels, &enabled);
    chassis_move.wheels_valid = valid;
    if (!valid) {memset(chassis_move.sampled, 0, sizeof(chassis_move.sampled));}
    const bool lost_enable = !enabled && (chassis_move.state == CHASSIS_DRV_RUNNING ||
        (chassis_move.state == CHASSIS_DRV_ENABLING &&
         now - chassis_move.enable_ms > DM_MOTOR_OFFLINE_MS));
    const bool healthy = valid && !lost_enable && !disable_timed_out(now) && !chassis_move.send_failed;
    chassis_move.send_failed = false;
    ChassisCore_SetMotorFault(&chassis_move.core, !healthy);

    chassis_read_command(now);
    InsSample imu = {0};
    const bool fresh = BMI088_ins_read(&imu);
    HeadingEskf *heading = &chassis_move.heading;
    const bool imu_ready = HeadingEskf_Update(heading, fresh ? &imu : NULL,
        wheel_observation(now, healthy, wheels));
    if (!imu_ready && chassis_move.core.mode == CHASSIS_MODE_ENABLE)
    {
        ChassisCore_ZeroCommand(&chassis_move.core);
        chassis_move.core.mode = CHASSIS_MODE_DISABLE;
    }

    const float gyro = imu.yaw_rate_rad_s - heading->bias_rad_s;
    const ChassisEncoderStep travel = measure_travel(now, enabled, imu_ready, heading->yaw_rad, gyro);
    ChassisCore_TickWithEncoder(&chassis_move.core, now, valid ? wheels : NULL,
        imu_ready, gyro * 1000.0f, &heading->yaw_rad, &travel);
    if (configured) {chassis_control_loop(now, healthy, enabled);}
    if (chassis_move.send_failed) {ChassisCore_SetMotorFault(&chassis_move.core, true);}
    if (chassis_move.state == CHASSIS_DRV_RUNNING &&
        chassis_move.core.mode == CHASSIS_MODE_ENABLE)
    {
        chassis_move.core.flags |= CHASSIS_FLAG_ENABLED;
    }
    else
    {
        chassis_move.core.flags &= (uint8_t)~CHASSIS_FLAG_ENABLED;
    }
    chassis_update_aux(now);
    chassis_telemetry_report(now);
}
