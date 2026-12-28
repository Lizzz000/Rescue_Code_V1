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
#include "chassis_mit.h"
#include "dm_motor_ctrl.h"
#include "wheel_encoder.h"

#ifndef CHASSIS_MOTOR_DIAGNOSTICS
#define CHASSIS_MOTOR_DIAGNOSTICS 1
#endif

/* 与 robot.yaml 的 chassis 一致，轮缘合速上限按各轮标定旋臂计算。 */
#define MAX_LINEAR_MMPS        800.0f
#define MAX_YAW_RAD_S          3.5f
#define CHASSIS_CTRL_PERIOD_MS 10U   /* 三轮 MIT、失能轮询和遥测均为 100 Hz */
#define CHASSIS_AUX_PERIOD_MS  100U
#define CAN_BUSY_LIMIT_MS      250U
#define DISABLE_RETRY_MS       50U
#define STOP_RATE_RAD_S        0.06f /* 仅供陀螺零偏观测，不改变上报轮速 */

/* 大疆 C 板 RGB 状态指示色 (0xAARRGGBB) */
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

static const float chassis_kd[num] = {0.22f, 0.27f, 0.22f};
static const float chassis_friction_nm[num] = {0.0f, 0.015f, 0.015f};

typedef enum
{
    CHASSIS_DRV_DISABLED = 0,
    CHASSIS_DRV_ENABLING,
    CHASSIS_DRV_RUNNING
} chassis_drive_state_e;

typedef struct
{
    ChassisCoreState core;
    HeadingEskf heading;
    EncoderTracker encoder;
    float common_yaw_rad;
    bool common_yaw_valid;
    uint32_t stop_rx_count[num];
    int32_t angle_mrad[num];
    int32_t rate_mradps[num];
    float remainder_mrad[num];
    bool wheels_valid;
    chassis_drive_state_e state;
    uint32_t last_send_ms;
    uint32_t last_disable_ms[num];
    uint32_t enable_ms;
    uint32_t last_report_ms;
    uint32_t last_aux_ms;
    uint32_t busy_since_ms;
    bool can_busy;
    uint8_t disable_pending; /* 按物理 CAN ID 索引记录尚未提交成功的失能帧 */
    bool fault_reported;
    uint8_t scale_index;
    uint32_t previous_ff_ms;
    float previous_vx_mps;
    float previous_vy_mps;
    bool ff_history_valid;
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
    ChassisCoreState *core = &chassis_move.core;
    if (!ChassisCore_Init(core, chassis_calibration))
    {
        ChassisCore_SetMotorFault(core, true);
        return;
    }
    core->gripper_hook = reject_gripper;
    core->battery_mv = bsp_adc_read_battery_mv();
    dm_motor_init();
    for (unsigned i = 0; i < num; ++i)
    {
        const float drive_limit = DM_H3510_VMAX * core->geometry.wheel_radius_mm[i];
        const float body_limit = MAX_LINEAR_MMPS + MAX_YAW_RAD_S * chassis_calibration[i][2];
        core->wheel_limit_mmps[i] = fminf(drive_limit, body_limit);
    }
    chassis_move.state = CHASSIS_DRV_DISABLED;
    aRGB_led_show(LED_COLOR_IMU_WAIT);
}

/* 编码器只更新轮角和 SE(2) 里程，不改变轮速目标或 MIT 力矩。 */
static ChassisEncoderStep measure_travel(uint32_t now, bool imu_ready, float yaw, float gyro)
{
    ChassisEncoderStep odom = {0};
    EncoderTracker *s = &chassis_move.encoder;
    if (!chassis_move.wheels_valid)
    {
        s->initialized = false;
        chassis_move.common_yaw_valid = false;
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
    }
    return odom;
}

static bool chassis_feedback_update(float wheels[num], bool *enabled)
{
    *enabled = false;
    bool all_enabled = true;
    for (unsigned i = 0; i < num; ++i)
    {
        const motor_fbpara_t *fb = &wheel_drive[i].motor->para;
        if (!fb->online || fb->state > DM_STATE_ENABLE) {return false;}
        if (fb->state != DM_STATE_ENABLE ||
            (chassis_move.state == CHASSIS_DRV_ENABLING && !fb->after_enable))
        {
            all_enabled = false;
        }
        const float vel = wheel_drive[i].sign * fb->vel;
        chassis_move.rate_mradps[i] = (int32_t)lroundf(vel * 1000.0f);
        wheels[i] = vel * chassis_move.core.geometry.wheel_radius_mm[i];
    }
    *enabled = all_enabled;
    return true;
}

static WheelObservation wheel_observation(bool healthy)
{
    const ChassisCoreState *c = &chassis_move.core;
    if (!healthy || c->cmd_vx_mmps != 0.0f || c->cmd_vy_mmps != 0.0f || c->cmd_wz_mradps != 0.0f)
    {
        return WHEELS_UNCERTAIN;
    }
    bool fresh = true;
    for (unsigned i = 0; i < num; ++i)
    {
        const motor_fbpara_t *fb = &motor[i].para;
        if (fabsf(fb->vel) > STOP_RATE_RAD_S) {return WHEELS_UNCERTAIN;}
        if (fb->rx_cnt == chassis_move.stop_rx_count[i]) {fresh = false;}
    }
    if (!fresh) {return WHEELS_WAITING;}
    for (unsigned i = 0; i < num; ++i) {chassis_move.stop_rx_count[i] = motor[i].para.rx_cnt;}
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
    if ((flags & CHASSIS_FLAG_MOTOR_FAULT) != 0U)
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
 * 最高位区分 MIT 与旧版速度诊断，轮换上报固件采用的映射量程。 */
static void motor_debug_report(uint32_t now, uint16_t seq, uint8_t mode)
{
    uint8_t raw[32], set[30], batch[sizeof(raw) + sizeof(set) + 12U];
    ChassisProtocol_PutU32(raw, now);
    ChassisProtocol_PutU16(raw + 4, seq);
    memcpy(set, raw, 6U);
    raw[6] = mode;
    raw[7] = 0x80U | motor[chassis_move.scale_index].id;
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
        ChassisProtocol_PutI16(set + 12U + 2U * i, ChassisCore_SaturateI16(motor[i].ctrl.tor_set * 100000.0f));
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
        now - chassis_move.last_report_ms >= CHASSIS_CTRL_PERIOD_MS;
#if CHASSIS_MOTOR_DIAGNOSTICS
    const bool debug_ready = report_wheels && core->tx_len == 0U;
#endif
    if (now - chassis_move.last_report_ms >= CHASSIS_CTRL_PERIOD_MS ||
        (fault && !chassis_move.fault_reported))
    {
        uint8_t frame[SERIAL_FRAME_MAX_BYTES];
        if (report_wheels)
        {
            const size_t wheel_len = ChassisProtocol_EncodeWheels(
                now, core->last_cmd_seq, chassis_move.angle_mrad,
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

/* 只在退出驱动时撤回尚未发出的上一组命令。硬件撤销异步完成，
 * 三个邮箱全部可用后才发失能，期间不接受新一组速度。 */
static void chassis_disable_wheels(uint32_t now)
{
    bsp_can_abort_pending();
    chassis_move.state = CHASSIS_DRV_DISABLED;
    chassis_move.disable_pending = (1U << num) - 1U;
    chassis_move.last_send_ms = now - CHASSIS_CTRL_PERIOD_MS;
    chassis_move.ff_history_valid = false;
    for (unsigned i = 0; i < num; ++i) {dm_motor_clear_para(&motor[i]);}
}

static bool can_stalled(uint32_t now)
{
    if (!chassis_move.can_busy) {return false;}
    if (bsp_can_batch_ready())
    {
        chassis_move.can_busy = false;
        return false;
    }
    return now - chassis_move.busy_since_ms >= CAN_BUSY_LIMIT_MS;
}

static bool begin_batch(uint32_t now)
{
    if (bsp_can_batch_ready())
    {
        chassis_move.can_busy = false;
        return true;
    }
    if (!chassis_move.can_busy)
    {
        chassis_move.can_busy = true;
        chassis_move.busy_since_ms = now;
    }
    return false;
}

static bool poll_disabled(uint32_t now)
{
    bool ok = true;
    for (unsigned i = 0; i < num; ++i)
    {
        const motor_t *m = &motor[i];
        const uint8_t bit = (uint8_t)(1U << i);
        const bool retry = now - chassis_move.last_disable_ms[i] >= DISABLE_RETRY_MS;
        if ((chassis_move.disable_pending & bit) ||
            (retry && m->para.online && m->para.state == DM_STATE_ENABLE))
        {
            if (disable_motor_mode(&hcan1, m->id, MIT_MODE) == 0U)
            {
                chassis_move.disable_pending &= (uint8_t)~bit;
                chassis_move.last_disable_ms[i] = now;
            }
            else {ok = false;}
        }
        else
        {
            ok &= read_motor_ctrl_fbdata(m->id) == 0U;
        }
    }
    return ok;
}

static bool send_mit(uint32_t now, bool enabled)
{
    const ChassisCoreState *core = &chassis_move.core;
    const bool drive = enabled && core->mode == CHASSIS_MODE_ENABLE;
    const float vx = drive ? core->applied_vx_mmps * 0.001f : 0.0f;
    const float vy = drive ? core->applied_vy_mmps * 0.001f : 0.0f;
    const bool translating = vx != 0.0f || vy != 0.0f;
    float torque[num] = {0};
    if (drive && chassis_move.ff_history_valid)
    {
        /* 按真正成功发送的两拍做差，跳帧时不把时间间隔假设成 10 ms。 */
        const float dt = (float)(now - chassis_move.previous_ff_ms) * 0.001f;
        ChassisMit_Inertia(vx - chassis_move.previous_vx_mps, vy - chassis_move.previous_vy_mps,
                           dt, core->geometry.wheel_radius_mm, torque);
    }
    for (unsigned i = 0; i < num; ++i)
    {
        motor_t *m = wheel_drive[i].motor;
        const float sign = wheel_drive[i].sign;
        const float target = drive ? sign * core->cmd_wheel_mmps[i] /
                                     core->geometry.wheel_radius_mm[i] : 0.0f;
        const float ff = ChassisMit_Feedforward(torque[i] * sign,
                                                 translating ? chassis_friction_nm[i] : 0.0f, target);
        if (mit_ctrl(&hcan1, m, m->id, 0.0f, target, 0.0f, chassis_kd[i], ff) != 0U)
        {
            return false;
        }
        m->ctrl.vel_set = target;
        m->ctrl.kd_set = chassis_kd[i];
        m->ctrl.tor_set = ff;
    }
    chassis_move.previous_ff_ms = now;
    chassis_move.previous_vx_mps = vx;
    chassis_move.previous_vy_mps = vy;
    chassis_move.ff_history_valid = drive;
    return true;
}

static bool chassis_control_loop(uint32_t now, bool healthy, bool enabled)
{
    const ChassisCoreState *core = &chassis_move.core;
    const bool drive = healthy && core->mode != CHASSIS_MODE_DISABLE;
    if (!drive && chassis_move.state != CHASSIS_DRV_DISABLED) {chassis_disable_wheels(now);}
    if (core->mode != CHASSIS_MODE_ENABLE || !enabled) {chassis_move.ff_history_valid = false;}
    const bool start = drive && chassis_move.state == CHASSIS_DRV_DISABLED && !chassis_move.disable_pending;
    if (!start && now - chassis_move.last_send_ms < CHASSIS_CTRL_PERIOD_MS)
    {
        return true;
    }
    if (!begin_batch(now))
    {
        if (!chassis_move.disable_pending) {chassis_move.last_send_ms = now;}
        return true;
    }
    chassis_move.last_send_ms = now;
    if (!drive || chassis_move.disable_pending) {return poll_disabled(now);}
    if (start)
    {
        chassis_move.state = CHASSIS_DRV_ENABLING;
        for (unsigned i = 0; i < num; ++i)
        {
            if (enable_motor_mode(&hcan1, motor[i].id, MIT_MODE) != 0U) {return false;}
        }
        dm_motor_begin_enable();
        chassis_move.enable_ms = now;
        return true;
    }
    /* 等待本次三轮使能反馈和主动刹车时，都只给零速阻尼。 */
    if (enabled) {chassis_move.state = CHASSIS_DRV_RUNNING;}
    return send_mit(now, enabled);
}

void chassis_task_tick(uint32_t now)
{
    ChassisCoreState *core = &chassis_move.core;
    dm_motor_poll_online(now);
    float wheels[num];
    bool enabled;
    const bool valid = chassis_feedback_update(wheels, &enabled);
    chassis_move.wheels_valid = valid;
    /* 保留首次使能的确认期限，避免迟到的确认启动旧目标。失能回执没有此期限。 */
    const bool lost_enable = !enabled && (chassis_move.state == CHASSIS_DRV_RUNNING ||
        (chassis_move.state == CHASSIS_DRV_ENABLING && now - chassis_move.enable_ms > DM_MOTOR_OFFLINE_MS));
    const bool stalled = can_stalled(now);
    const bool healthy = valid && !lost_enable && !stalled;
    ChassisCore_SetMotorFault(core, !healthy);

    chassis_read_command(now);
    InsSample imu = {0};
    const bool fresh = BMI088_ins_read(&imu);
    HeadingEskf *heading = &chassis_move.heading;
    const bool imu_ready = HeadingEskf_Update(heading, fresh ? &imu : NULL, wheel_observation(healthy));
    if (!imu_ready && core->mode == CHASSIS_MODE_ENABLE)
    {
        ChassisCore_ZeroCommand(core);
        core->mode = CHASSIS_MODE_DISABLE;
    }

    const float gyro = imu.yaw_rate_rad_s - heading->bias_rad_s;
    const ChassisEncoderStep travel = measure_travel(now, imu_ready, heading->yaw_rad, gyro);
    ChassisCore_TickWithEncoder(core, now, valid ? wheels : NULL,
                                imu_ready, gyro * 1000.0f, &heading->yaw_rad, &travel);
    if (!chassis_control_loop(now, healthy, enabled))
    {
        ChassisCore_SetMotorFault(core, true);
        if (chassis_move.state != CHASSIS_DRV_DISABLED) {chassis_disable_wheels(now);}
    }
    if (chassis_move.state == CHASSIS_DRV_RUNNING && core->mode == CHASSIS_MODE_ENABLE)
    {
        core->flags |= CHASSIS_FLAG_ENABLED;
    }
    else
    {
        core->flags &= (uint8_t)~CHASSIS_FLAG_ENABLED;
    }
    chassis_update_aux(now);
    chassis_telemetry_report(now);
}
