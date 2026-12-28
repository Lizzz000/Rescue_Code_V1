#include "chassis_task.h"

#include "BMI088driver.h"
#include "heading_eskf.h"
#include "bsp_adc.h"
#include "bsp_led.h"
#include "bsp_usart.h"
#include "chassis_calibration.h"
#include "chassis_core.h"
#include "detect_task.h"
#include "dm_motor_ctrl.h"

/* 与 robot.yaml 的 chassis 一致。正轮速为底盘逆时针旋转时的切向速度。 */
#define CHASSIS_RADIUS_MM      115.0f
#define MAX_WHEEL_MMPS         (800.0f + CHASSIS_RADIUS_MM * 3.5f)
#define CHASSIS_CTRL_PERIOD_MS 2U    /* 500 Hz 速度环下发 */
#define CHASSIS_POLL_PERIOD_MS 10U   /* 100 Hz 失能轮速查询与遥测 */
#define CHASSIS_AUX_PERIOD_MS  100U  /* 10 Hz 电池电压与 RGB 灯状态 */
#define MOTOR_TIMEOUT          2000U /* RID_TIMEOUT 寄存器原值 */
#define MOTOR_KP_ASR           0.009f
#define MOTOR_KI_ASR           0.002f

/* 大疆 C 板 RGB 状态指示色 (0xAARRGGBB) */
#define LED_COLOR_CONFIGURE    0x80800080U /* 紫：配置 DM-H3510 寄存器 */
#define LED_COLOR_IMU_WAIT     0x800000FFU /* 蓝：等待 BMI088 静止零偏 */
#define LED_COLOR_DISABLED     0x8000FFFFU /* 青：就绪待命 */
#define LED_COLOR_RUNNING      0x8000FF00U /* 绿：使能运行 */
#define LED_COLOR_WARN         0x80FFFF00U /* 黄：看门狗锁存或急停 */
#define LED_COLOR_FAULT        0xFFFF0000U /* 红：电机/总线故障 */

static const float wheel_sign[num] = {1.0f, 1.0f, 1.0f}; /* 后、右前、左前 */

typedef enum
{
    CHASSIS_DRV_CONFIGURE = 0,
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
    int32_t rate_mradps[num];
    float remainder_mrad[num];
    bool sampled[num];
    bool wheels_valid;
    chassis_drive_state_e state;
    size_t config_step;
    uint32_t last_send_ms;
    uint32_t last_report_ms;
    uint32_t last_aux_ms;
    uint32_t enable_ms;
    uint32_t rx_count_at_enable[num];
    bool send_failed;
    bool fault_reported;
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
    detect_init(0U);
    bsp_led_init();
    bsp_adc_init();
    BMI088_gyro_init();
    if (!ChassisCore_Init(&chassis_move.core, chassis_calibration))
    {
        chassis_move.state = CHASSIS_DRV_FAILED;
    }
    chassis_move.core.max_wheel_mmps = MAX_WHEEL_MMPS;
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

static void write_motor_setting(const motor_t *m, uint8_t rid)
{
    float_type_u value;
    switch (rid)
    {
        case RID_MST_ID:  value.u_val = m->mst_id; break;
        case RID_CMODE:   value.u_val = spd_mode; break;
        case RID_TIMEOUT: value.u_val = MOTOR_TIMEOUT; break;
        case RID_KP_ASR:  value.f_val = MOTOR_KP_ASR; break;
        case RID_KI_ASR:  value.f_val = MOTOR_KI_ASR; break;
        default: return;
    }
    write_motor_data(m->id, rid, value.b_val[0], value.b_val[1], value.b_val[2], value.b_val[3]);
}

/* 每台电机只挂一个请求。先写 MST_ID，写应答已使用新 ID。各项只写 RAM 并逐项读回。 */
static void chassis_configure_motors(uint32_t now)
{
    static const uint8_t settings[] = {RID_MST_ID, RID_CMODE, RID_TIMEOUT, RID_KP_ASR, RID_KI_ASR};
    static const uint8_t limits[] = {RID_PMAX, RID_VMAX, RID_TMAX};
    const size_t setting_steps = 2U * (sizeof(settings) / sizeof(settings[0]));
    const size_t step = chassis_move.config_step;
    for (unsigned i = 0; i < num; ++i)
    {
        if (motor[i].tmp.pending_reg_cmd)
        {
            if (now - chassis_move.last_send_ms > DM_MOTOR_OFFLINE_MS)
            {
                chassis_move.state = CHASSIS_DRV_FAILED;
            }
            return;
        }
    }
    if (step == setting_steps + sizeof(limits) / sizeof(limits[0]))
    {
        for (unsigned i = 0; i < num; ++i)
        {
            const esc_inf_t *p = &motor[i].tmp;
            if (p->MST_ID != motor[i].mst_id || p->cmode != spd_mode || p->TIMEOUT != MOTOR_TIMEOUT ||
                p->KP_ASR != MOTOR_KP_ASR || p->KI_ASR != MOTOR_KI_ASR ||
                !(p->PMAX > 0 && isfinite(p->PMAX)) ||
                !(p->VMAX > 0 && isfinite(p->VMAX)) || !(p->TMAX > 0 && isfinite(p->TMAX)))
            {
                chassis_move.state = CHASSIS_DRV_FAILED;
                return;
            }
            chassis_move.core.wheel_limit_mmps[i] =
                p->VMAX * chassis_move.core.geometry.wheel_radius_mm[i];
            motor[i].para.online = 0U;
        }
        chassis_move.state = CHASSIS_DRV_DISABLED;
        /* 本拍查询三轮，不能拿寄存器应答当作在线反馈。 */
        chassis_move.last_send_ms = now - CHASSIS_POLL_PERIOD_MS;
        chassis_move.last_report_ms = now;
        chassis_move.last_aux_ms = now;
        return;
    }
    for (unsigned i = 0; i < num; ++i)
    {
        if (step >= setting_steps)
        {
            read_motor_data(motor[i].id, limits[step - setting_steps]);
        }
        else if (step % 2U == 0U)
        {
            write_motor_setting(&motor[i], settings[step / 2U]);
        }
        else
        {
            read_motor_data(motor[i].id, settings[step / 2U]);
        }
    }
    ++chassis_move.config_step;
    chassis_move.last_send_ms = now;
}

/* 对实际速度做梯形积分，不依赖电机位置寄存器的回绕方式。保留不足 1 mrad 的余量。 */
static void sample_wheel(unsigned i, uint32_t stamp, float rad_s)
{
    const uint32_t elapsed = stamp - chassis_move.sample_ms[i];
    if (chassis_move.sampled[i] && elapsed == 0U) {return;}
    const int32_t rate = (int32_t)lroundf(rad_s * 1000.0f);
    if (chassis_move.sampled[i] && elapsed <= DM_MOTOR_OFFLINE_MS)
    {
        const float delta = chassis_move.remainder_mrad[i] +
            (chassis_move.rate_mradps[i] + rate) * 0.0005f * elapsed;
        const int32_t whole = (int32_t)lroundf(delta);
        chassis_move.angle_mrad[i] =
            (int32_t)((uint32_t)chassis_move.angle_mrad[i] + (uint32_t)whole);
        chassis_move.remainder_mrad[i] = delta - whole;
    }
    chassis_move.sampled[i] = true;
    chassis_move.sample_ms[i] = stamp;
    chassis_move.rate_mradps[i] = rate;
}

static bool chassis_feedback_update(uint32_t now, float wheels[num], bool *enabled)
{
    *enabled = true;
    bool all_ok = true;
    for (unsigned i = 0; i < num; ++i)
    {
        const motor_fbpara_t *fb = &motor[i].para;
        const uint8_t toe = (uint8_t)(CHASSIS_MOTOR1_TOE + i);
        if (fb->online)
        {
            detect_hook(toe, fb->last_rx_tick);
        }
        const bool faulted = !fb->online || fb->state > DM_STATE_ENABLE;
        detect_set_data_error(toe, fb->online && fb->state > DM_STATE_ENABLE);
        if (faulted) {all_ok = false;}
    }
    if (!all_ok) {return false;}

    for (unsigned i = 0; i < num; ++i)
    {
        const motor_fbpara_t *fb = &motor[i].para;
        const bool enabling = chassis_move.state == CHASSIS_DRV_ENABLING;
        const bool confirmed = fb->state == DM_STATE_ENABLE &&
            (!enabling || fb->rx_cnt != chassis_move.rx_count_at_enable[i]);
        if (!confirmed) {*enabled = false;}
        /* 12 位对称量化的两个中间码都代表静止，避免停靠时积累虚假偏航。 */
        const float vel = (fb->v_int == 2047 || fb->v_int == 2048) ? 0.0f : fb->vel;
        if (!enabling || confirmed)
        {
            sample_wheel(i, fb->last_rx_tick, wheel_sign[i] * vel);
        }
        wheels[i] = wheel_sign[i] * vel * chassis_move.core.geometry.wheel_radius_mm[i];
    }
    (void)now;
    return true;
}

/* 角速度最小量化步长不适合直接估算小零偏。只接受三轮都回到零速码、
 * 同一轮询周期内且未消费的反馈。运动/故障期间直接撤销静止判定。 */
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
        if (chassis_move.state != CHASSIS_DRV_FAILED || chassis_move.config_step != 1U ||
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
        const motor_fbpara_t *fb = &motor[i].para;
        if (wheels[i] != 0.0f) {return WHEELS_UNCERTAIN;}
        if (fb->rx_cnt == chassis_move.stop_rx_count[i] || now - fb->last_rx_tick > 2U)
        {
            fresh = false;
        }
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
    if (len > 0U)
    {
        detect_hook(JETSON_UART_TOE, now);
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

static void chassis_telemetry_report(uint32_t now)
{
    ChassisCoreState *core = &chassis_move.core;
    const bool fault = (core->flags & CHASSIS_FLAG_MOTOR_FAULT) != 0U;
    if (now - chassis_move.last_report_ms >= CHASSIS_POLL_PERIOD_MS ||
        (fault && !chassis_move.fault_reported))
    {
        uint8_t frame[SERIAL_FRAME_MAX_BYTES];
        if (chassis_move.wheels_valid && !fault)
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
        ChassisCore_ConsumeTx(core, core->tx_len);
    }
}

static void chassis_disable_wheels(void)
{
    for (unsigned i = 0; i < num; ++i)
    {
        motor[i].ctrl.vel_set = 0.0f;
        chassis_move.send_failed |= disable_motor_mode(&hcan1, motor[i].id, SPD_MODE) != 0U;
    }
    chassis_move.state = CHASSIS_DRV_DISABLED;
}

static void chassis_control_loop(uint32_t now, bool healthy, bool enabled)
{
    const ChassisCoreState *core = &chassis_move.core;
    if (!healthy || core->mode == CHASSIS_MODE_DISABLE)
    {
        if (chassis_move.state != CHASSIS_DRV_DISABLED)
        {
            chassis_disable_wheels();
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
            /* 同一毫秒可有多帧，按接收次数排除上次使能留下的反馈。 */
            chassis_move.rx_count_at_enable[i] = motor[i].para.rx_cnt;
            chassis_move.send_failed |= enable_motor_mode(&hcan1, motor[i].id, SPD_MODE) != 0U;
        }
        /* 失能查询与使能后的高速反馈跨越不同采样周期，首帧只建立积分起点。 */
        memset(chassis_move.sampled, 0, sizeof(chassis_move.sampled));
        chassis_move.enable_ms = now;
        chassis_move.state = CHASSIS_DRV_ENABLING;
    }
    else if (now - chassis_move.last_send_ms >= CHASSIS_CTRL_PERIOD_MS)
    {
        /* 三轮均已使能才给非零速度。急停时保持速度环主动制动。 */
        if (enabled) {chassis_move.state = CHASSIS_DRV_RUNNING;}
        for (unsigned i = 0; i < num; ++i)
        {
            const float speed = enabled && core->mode == CHASSIS_MODE_ENABLE ?
                wheel_sign[i] * core->cmd_wheel_mmps[i] / core->geometry.wheel_radius_mm[i] : 0.0f;
            motor[i].ctrl.vel_set = speed;
            chassis_move.send_failed |= spd_ctrl(&hcan1, motor[i].id, speed) != 0U;
        }
    }
    else {return;}
    chassis_move.last_send_ms = now;
}

void chassis_task_tick(uint32_t now)
{
    /* CAN 断线后不能把旧速度带到下一个控制拍。 */
    if (bsp_can_abort_pending()) {chassis_move.send_failed = true;}
    if (chassis_move.state == CHASSIS_DRV_CONFIGURE)
    {
        chassis_configure_motors(now);
        if (chassis_move.state == CHASSIS_DRV_CONFIGURE) {return;}
        chassis_move.fault_reported = true; /* 给首批反馈留出一个遥测周期。 */
    }
    const bool configured = chassis_move.state != CHASSIS_DRV_FAILED;
    dm_motor_poll_online(now);
    float wheels[num];
    bool enabled = false;
    const bool valid = configured && chassis_feedback_update(now, wheels, &enabled);
    chassis_move.wheels_valid = valid;
    if (!valid) {memset(chassis_move.sampled, 0, sizeof(chassis_move.sampled));}
    const bool lost_enable = !enabled && (chassis_move.state == CHASSIS_DRV_RUNNING ||
        (chassis_move.state == CHASSIS_DRV_ENABLING &&
         now - chassis_move.enable_ms > DM_MOTOR_OFFLINE_MS));
    const bool healthy = valid && !lost_enable && !chassis_move.send_failed;
    chassis_move.send_failed = false;
    ChassisCore_SetMotorFault(&chassis_move.core, !healthy);

    chassis_read_command(now);
    InsSample imu = {0};
    const bool fresh = BMI088_ins_read(now, &imu);
    HeadingEskf *heading = &chassis_move.heading;
    const bool imu_ready = HeadingEskf_Update(heading, fresh ? &imu : NULL,
        wheel_observation(now, healthy, wheels));
    if (imu_ready) {detect_hook(BOARD_GYRO_TOE, now);}
    detect_tick(now);
    if (!imu_ready && chassis_move.core.mode == CHASSIS_MODE_ENABLE)
    {
        ChassisCore_ZeroCommand(&chassis_move.core);
        chassis_move.core.mode = CHASSIS_MODE_DISABLE;
    }

    ChassisCore_TickWithHeading(&chassis_move.core, now, valid ? wheels : NULL,
        imu_ready, (imu.yaw_rate_rad_s - heading->bias_rad_s) * 1000.0f, &heading->yaw_rad);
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
