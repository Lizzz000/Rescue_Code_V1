#include "motor_chassis.h"
#include "chassis_imu.h"
#include "chassis_calibration.h"
#include "chassis_core.h"
#include "dm_motor_ctrl.h"
#include "jetson_uart.h"

/* 与 robot.yaml 的 chassis 一致。正轮速为底盘逆时针旋转时的切向速度。 */
#define CHASSIS_RADIUS_MM 115.0f
#define MAX_WHEEL_MMPS (800.0f + CHASSIS_RADIUS_MM * 3.5f)
static const float wheel_sign[num] = {1.0f, 1.0f, 1.0f}; /* 后、右前、左前 */

typedef enum { CONFIGURE, DISABLED, ENABLING, RUNNING, FAILED } DriveState;
static struct
{
    ChassisCoreState core;
    uint32_t sample_ms[num];
    int32_t angle_mrad[num];
    int32_t rate_mradps[num];
    float remainder_mrad[num];
    bool sampled[num];
    bool wheels_valid;
    DriveState state;
    size_t config_step;
    uint32_t last_send_ms;
    uint32_t last_report_ms;
    uint32_t enable_ms;
    bool send_failed;
    bool fault_reported;
} drive;

static uint8_t reject_gripper(void *user, const ChassisGripperCmd *cmd, int16_t *pos)
{
    (void)user;
    (void)cmd;
    (void)pos;
    return CHASSIS_GRIPPER_REJECTED;
}

void motor_chassis_init(void)
{
    memset(&drive, 0, sizeof(drive));
    chassis_imu_init();
    if (!ChassisCore_Init(&drive.core, chassis_calibration)) {drive.state = FAILED;}
    drive.core.max_wheel_mmps = MAX_WHEEL_MMPS;
    drive.core.gripper_hook = reject_gripper;
    dm_motor_init();
    for (unsigned i = 0; i < num; ++i)
    {
        dm_motor_set_vel((motor_num)i, 0.0f);
        /* 必须由本次上电读回，不能用预设映射值代替反馈标定。 */
        motor[i].tmp.PMAX = motor[i].tmp.VMAX = motor[i].tmp.TMAX = 0.0f;
    }
}

/* 每台电机只挂一个寄存器请求。写 RAM 后重新读回模式，不保存 Flash。 */
static void configure_motors(uint32_t now)
{
    static const uint8_t reads[] = {RID_CMODE, RID_PMAX, RID_VMAX, RID_TMAX};
    for (unsigned i = 0; i < num; ++i)
    {
        if (motor[i].tmp.pending_reg_cmd)
        {
            if (now - drive.last_send_ms > DM_MOTOR_OFFLINE_MS) {drive.state = FAILED;}
            return;
        }
    }
    if (drive.config_step > sizeof(reads) / sizeof(reads[0]))
    {
        for (unsigned i = 0; i < num; ++i)
        {
            const esc_inf_t *p = &motor[i].tmp;
            if (p->cmode != spd_mode || !(p->PMAX > 0 && isfinite(p->PMAX)) ||
                !(p->VMAX > 0 && isfinite(p->VMAX)) || !(p->TMAX > 0 && isfinite(p->TMAX)))
            {
                drive.state = FAILED;
                return;
            }
            drive.core.wheel_limit_mmps[i] = p->VMAX * drive.core.geometry.wheel_radius_mm[i];
            motor[i].para.online = 0U;
        }
        drive.state = DISABLED;
        drive.last_send_ms = now - 10U;  /* 本拍查询三轮，不能拿寄存器应答当作在线反馈。 */
        drive.last_report_ms = now;
        return;
    }
    for (unsigned i = 0; i < num; ++i)
    {
        if (drive.config_step == 0U)
        {
            write_motor_data(motor[i].id, RID_CMODE, spd_mode, 0U, 0U, 0U);
        }
        else
        {
            read_motor_data(motor[i].id, reads[drive.config_step - 1U]);
        }
    }
    ++drive.config_step;
    drive.last_send_ms = now;
}

/* 对实际速度做梯形积分，不依赖电机位置寄存器的回绕方式。保留不足 1 mrad 的余量。 */
static void sample_wheel(unsigned i, uint32_t stamp, float rad_s)
{
    const uint32_t elapsed = stamp - drive.sample_ms[i];
    if (drive.sampled[i] && elapsed == 0U) {return;}
    const int32_t rate = (int32_t)lroundf(rad_s * 1000.0f);
    if (drive.sampled[i] && elapsed <= DM_MOTOR_OFFLINE_MS)
    {
        const float delta = drive.remainder_mrad[i] +
            (drive.rate_mradps[i] + rate) * 0.0005f * elapsed;
        const int32_t whole = (int32_t)lroundf(delta);
        drive.angle_mrad[i] = (int32_t)((uint32_t)drive.angle_mrad[i] + (uint32_t)whole);
        drive.remainder_mrad[i] = delta - whole;
    }
    drive.sampled[i] = true;
    drive.sample_ms[i] = stamp;
    drive.rate_mradps[i] = rate;
}

static bool measured_wheels(float wheels[num], bool *enabled)
{
    *enabled = true;
    for (unsigned i = 0; i < num; ++i)
    {
        const motor_fbpara_t *fb = &motor[i].para;
        if (!fb->online || fb->state > DM_STATE_ENABLE) {return false;}
    }
    for (unsigned i = 0; i < num; ++i)
    {
        const motor_fbpara_t *fb = &motor[i].para;
        if (fb->state != DM_STATE_ENABLE) {*enabled = false;}
        /* 12 位对称量化的两个中间码都代表静止，避免停靠时积累虚假偏航。 */
        const float vel = (fb->v_int == 2047 || fb->v_int == 2048) ? 0.0f : fb->vel;
        if (drive.state != ENABLING || fb->state == DM_STATE_ENABLE)
        {
            sample_wheel(i, fb->last_rx_tick, wheel_sign[i] * vel);
        }
        wheels[i] = wheel_sign[i] * vel * drive.core.geometry.wheel_radius_mm[i];
    }
    return true;
}

static void read_command(uint32_t now)
{
    uint8_t rx[128];
    const size_t len = jetson_uart_read(rx, sizeof(rx));
    if (len == JETSON_UART_RX_LOST)
    {
        SerialFrame_ParserInit(&drive.core.parser);
        ChassisCore_ZeroCommand(&drive.core);
        return;
    }
    ChassisCore_OnRxBytes(&drive.core, rx, len, now);
}

static void report(uint32_t now)
{
    ChassisCoreState *core = &drive.core;
    const bool fault = (core->flags & CHASSIS_FLAG_MOTOR_FAULT) != 0U;
    if (now - drive.last_report_ms >= 10U || (fault && !drive.fault_reported))
    {
        uint8_t frame[SERIAL_FRAME_MAX_BYTES];
        if (drive.wheels_valid && !fault)
        {
            const size_t wheel_len = ChassisProtocol_EncodeWheels(
                now, core->last_cmd_seq, drive.angle_mrad, drive.rate_mradps, frame);
            ChassisCore_QueueFrame(core, frame, wheel_len);
        }
        const size_t len = ChassisCore_BuildTelemetryFrame(core, now, frame);
        ChassisCore_QueueFrame(core, frame, len);
        drive.last_report_ms = now;
        drive.fault_reported = fault;
    }
    if (core->tx_len && jetson_uart_write(core->tx_frame, core->tx_len))
    {
        ChassisCore_ConsumeTx(core, core->tx_len);
    }
}

static void disable_wheels(void)
{
    for (unsigned i = 0; i < num; ++i)
    {
        motor[i].ctrl.vel_set = 0.0f;
        drive.send_failed |= disable_motor_mode(&hcan1, motor[i].id, SPD_MODE) != 0U;
    }
    drive.state = DISABLED;
}

static void apply_drive(uint32_t now, bool healthy, bool enabled)
{
    const ChassisCoreState *core = &drive.core;
    if (!healthy || core->mode == CHASSIS_MODE_DISABLE)
    {
        if (drive.state != DISABLED)
        {
            disable_wheels();
        }
        else if (now - drive.last_send_ms >= 10U)
        {
            /* 失能期间仍查询实测转速，轮子滑行时里程计继续更新。 */
            for (unsigned i = 0; i < num; ++i)
            {
                if (motor[i].para.online && motor[i].para.state == DM_STATE_ENABLE)
                {
                    drive.send_failed |= disable_motor_mode(&hcan1, motor[i].id, SPD_MODE) != 0U;
                }
                else {drive.send_failed |= read_motor_ctrl_fbdata(motor[i].id) != 0U;}
            }
        }
        else {return;}
    }
    else if (drive.state == DISABLED)
    {
        for (unsigned i = 0; i < num; ++i)
        {
            drive.send_failed |= enable_motor_mode(&hcan1, motor[i].id, SPD_MODE) != 0U;
        }
        /* 失能查询与使能后的高速反馈跨越不同采样周期，首帧只建立积分起点。 */
        memset(drive.sampled, 0, sizeof(drive.sampled));
        drive.enable_ms = now;
        drive.state = ENABLING;
    }
    else if (now - drive.last_send_ms >= 2U)
    {
        /* 三轮均已使能才给非零速度。急停时保持速度环主动制动。 */
        if (enabled) {drive.state = RUNNING;}
        for (unsigned i = 0; i < num; ++i)
        {
            const float speed = enabled && core->mode == CHASSIS_MODE_ENABLE ?
                wheel_sign[i] * core->cmd_wheel_mmps[i] / core->geometry.wheel_radius_mm[i] : 0.0f;
            motor[i].ctrl.vel_set = speed;
            drive.send_failed |= spd_ctrl(&hcan1, motor[i].id, speed) != 0U;
        }
    }
    else {return;}
    drive.last_send_ms = now;
}

void motor_chassis_tick(uint32_t now)
{
    /* CAN 断线后不能把旧速度带到下一个控制拍。 */
    if (bsp_can_abort_pending()) {drive.send_failed = true;}
    if (drive.state == CONFIGURE)
    {
        configure_motors(now);
        if (drive.state == CONFIGURE) {return;}
        drive.fault_reported = true; /* 给首批反馈留出一个遥测周期。 */
    }
    const bool configured = drive.state != FAILED;
    dm_motor_poll_online(now);
    float wheels[num];
    bool enabled = false;
    const bool valid = configured && measured_wheels(wheels, &enabled);
    drive.wheels_valid = valid;
    if (!valid) {memset(drive.sampled, 0, sizeof(drive.sampled));}
    const bool lost_enable = !enabled && (drive.state == RUNNING ||
        (drive.state == ENABLING && now - drive.enable_ms > DM_MOTOR_OFFLINE_MS));
    const bool healthy = valid && !lost_enable && !drive.send_failed;
    drive.send_failed = false;
    ChassisCore_SetMotorFault(&drive.core, !healthy);
    read_command(now);
    int16_t gyro = 0;
    const bool imu_ready = chassis_imu_read(now, &gyro);
    if (!imu_ready && drive.core.mode == CHASSIS_MODE_ENABLE)
    {
        ChassisCore_ZeroCommand(&drive.core);
        drive.core.mode = CHASSIS_MODE_DISABLE;
    }
    ChassisCore_Tick1kHz(&drive.core, now, valid ? wheels : NULL, imu_ready, gyro);
    if (configured) {apply_drive(now, healthy, enabled);}
    if (drive.send_failed) {ChassisCore_SetMotorFault(&drive.core, true);}
    if (drive.state == RUNNING && drive.core.mode == CHASSIS_MODE_ENABLE)
    {
        drive.core.flags |= CHASSIS_FLAG_ENABLED;
    }
    else {drive.core.flags &= (uint8_t)~CHASSIS_FLAG_ENABLED;}
    report(now);
}
