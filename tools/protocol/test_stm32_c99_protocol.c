/* C99 编解码与流式解析回归。字节必须与 5 组 Golden Hex Vectors 一致。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "chassis_calibration.h"
#include "chassis_core.h"
#include "chassis_protocol.h"
#include "bmi088_gyro.h"
#include "BMI088reg.h"
#include "quaternion_ins.h"

static int hex_nibble(char text)
{
    if (text >= '0' && text <= '9') {
        return text - '0';
    }
    if (text >= 'A' && text <= 'F') {
        return text - 'A' + 10;
    }
    if (text >= 'a' && text <= 'f') {
        return text - 'a' + 10;
    }
    return -1;
}

static size_t parse_hex(const char *text, uint8_t *out, size_t cap)
{
    size_t count = 0U;
    while (text[0] != '\0' && text[1] != '\0') {
        const int hi = hex_nibble(text[0]);
        const int lo = hex_nibble(text[1]);
        if (hi < 0 || lo < 0 || count >= cap) {
            return 0U;
        }
        out[count] = (uint8_t)((hi << 4) | lo);
        count += 1U;
        text += 2;
    }
    return count;
}

static int feed_all(
    SerialFrameParserC *parser, const uint8_t *data, size_t len,
    SerialFrame *frames, int cap)
{
    int count = 0;
    size_t i = 0U;
    for (i = 0U; i < len; ++i) {
        SerialFrame frame;
        if (SerialFrame_ParserFeedByte(parser, data[i], &frame) != 0) {
            if (count < cap) {
                frames[count] = frame;
            }
            count += 1;
        }
    }
    return count;
}

static void expect_bytes(const uint8_t *actual, size_t actual_len, const uint8_t *expected, size_t expected_len)
{
    assert(actual_len == expected_len);
    assert(memcmp(actual, expected, expected_len) == 0);
}

static void test_golden_roundtrip(void)
{
    static const char *kVelocity = "A50201090100012C016AFFDC05DB01";
    static const char *kGripper = "A50202092A000000020CFEDC052290";
    static const char *kTelemetry =
        "A502101C39300000DC05000012FDFFFF460CFA009CFFF401EF01C05D0CFE07025CCC";
    static const char *kAck = "A50211072A000000020CFEFEF9";
    static const char *kWheels =
        "A502121E39300000FFFF18FCFFFFB80B0000F401000090EEFEFF0000000039300000141F";
    uint8_t raw[64];
    uint8_t encoded[64];
    SerialFrameParserC parser;
    SerialFrame frames[2];
    size_t raw_len = 0U;
    size_t encoded_len = 0U;

    raw_len = parse_hex(kVelocity, raw, sizeof raw);
    SerialFrame_ParserInit(&parser);
    assert(feed_all(&parser, raw, raw_len, frames, 2) == 1);
    {
        ChassisVelocityCmd cmd;
        assert(ChassisProtocol_DecodeVelocityCmd(&frames[0], &cmd));
        assert(cmd.seq == 1U && cmd.mode == CHASSIS_MODE_ENABLE);
        assert(cmd.vx_mmps == 300 && cmd.vy_mmps == -150 && cmd.wz_mradps == 1500);
        encoded_len = ChassisProtocol_EncodeVelocityCmd(&cmd, encoded);
        expect_bytes(encoded, encoded_len, raw, raw_len);
    }

    raw_len = parse_hex(kGripper, raw, sizeof raw);
    SerialFrame_ParserInit(&parser);
    assert(feed_all(&parser, raw, raw_len, frames, 2) == 1);
    {
        ChassisGripperCmd cmd;
        assert(ChassisProtocol_DecodeGripperCmd(&frames[0], &cmd));
        assert(cmd.req_id == 42U && cmd.action == CHASSIS_GRIPPER_CLOSE);
        assert(cmd.target_01deg == -500 && cmd.timeout_ms == 1500U);
        encoded_len = ChassisProtocol_EncodeGripperCmd(&cmd, encoded);
        expect_bytes(encoded, encoded_len, raw, raw_len);
    }

    raw_len = parse_hex(kTelemetry, raw, sizeof raw);
    SerialFrame_ParserInit(&parser);
    assert(feed_all(&parser, raw, raw_len, frames, 2) == 1);
    {
        ChassisTelemetryFrame tlm;
        assert(ChassisProtocol_DecodeTelemetry(&frames[0], &tlm));
        assert(tlm.stamp_ms == 12345U);
        assert(tlm.odom_x_mm == 1500 && tlm.odom_y_mm == -750);
        assert(tlm.yaw_mrad == 3142 && tlm.vx_mmps == 250 && tlm.vy_mmps == -100);
        assert(tlm.wz_mradps == 500 && tlm.gyro_z_mradps == 495);
        assert(tlm.battery_mv == 24000U && tlm.gripper_pos_01deg == -500);
        assert(tlm.flags == 0x07U && tlm.gripper_state == CHASSIS_GRIPPER_REACHED);
        encoded_len = ChassisProtocol_EncodeTelemetry(&tlm, encoded);
        expect_bytes(encoded, encoded_len, raw, raw_len);
    }

    raw_len = parse_hex(kAck, raw, sizeof raw);
    SerialFrame_ParserInit(&parser);
    assert(feed_all(&parser, raw, raw_len, frames, 2) == 1);
    {
        ChassisGripperAckFrame ack;
        assert(ChassisProtocol_DecodeGripperAck(&frames[0], &ack));
        assert(ack.req_id == 42U && ack.status == CHASSIS_GRIPPER_REACHED);
        assert(ack.gripper_pos_01deg == -500);
        encoded_len = ChassisProtocol_EncodeGripperAck(&ack, encoded);
        expect_bytes(encoded, encoded_len, raw, raw_len);
    }

    raw_len = parse_hex(kWheels, raw, sizeof raw);
    SerialFrame_ParserInit(&parser);
    assert(feed_all(&parser, raw, raw_len, frames, 2) == 1);
    {
        const int32_t angles[3] = {-1000, 3000, 500};
        const int32_t rates[3] = {-70000, 0, 12345};
        const uint8_t *p = frames[0].payload;
        assert(frames[0].msg_id == CHASSIS_MSG_WHEELS && frames[0].len == CHASSIS_WHEELS_LEN);
        assert(ChassisProtocol_GetU32(p) == 12345U && ChassisProtocol_GetU16(p + 4) == UINT16_MAX);
        for (unsigned i = 0; i < 3; ++i) {
            assert(ChassisProtocol_GetI32(p + 6 + 4 * i) == angles[i]);
            assert(ChassisProtocol_GetI32(p + 18 + 4 * i) == rates[i]);
        }
        encoded_len = ChassisProtocol_EncodeWheels(12345U, UINT16_MAX, angles, rates, encoded);
        expect_bytes(encoded, encoded_len, raw, raw_len);
    }
}

static void test_half_sticky_and_crc_resync(void)
{
    static const char *kVelocity = "A50201090100012C016AFFDC05DB01";
    static const char *kGripper = "A50202092A000000020CFEDC052290";
    uint8_t velocity[32];
    uint8_t gripper[32];
    uint8_t sticky[64];
    uint8_t damaged[64];
    size_t velocity_len = parse_hex(kVelocity, velocity, sizeof velocity);
    size_t gripper_len = parse_hex(kGripper, gripper, sizeof gripper);
    SerialFrameParserC parser;
    SerialFrame frame;
    SerialFrame frames[4];
    size_t i = 0U;
    int got = 0;
    int gripper_frames = 0;

    SerialFrame_ParserInit(&parser);
    for (i = 0U; i < 5U; ++i) {
        got += SerialFrame_ParserFeedByte(&parser, velocity[i], &frame);
    }
    assert(got == 0);
    for (; i < velocity_len; ++i) {
        got += SerialFrame_ParserFeedByte(&parser, velocity[i], &frame);
    }
    assert(got == 1);
    assert(frame.msg_id == CHASSIS_MSG_VELOCITY_CMD);

    memcpy(sticky, velocity, velocity_len);
    memcpy(sticky + velocity_len, gripper, gripper_len);
    SerialFrame_ParserInit(&parser);
    assert(feed_all(&parser, sticky, velocity_len + gripper_len, frames, 4) == 2);
    assert(frames[0].msg_id == CHASSIS_MSG_VELOCITY_CMD);
    assert(frames[1].msg_id == CHASSIS_MSG_GRIPPER_CMD);

    memcpy(damaged, velocity, velocity_len);
    damaged[velocity_len - 1U] ^= 0xFFU;
    memcpy(damaged + velocity_len, gripper, gripper_len);
    SerialFrame_ParserInit(&parser);
    got = feed_all(&parser, damaged, velocity_len + gripper_len, frames, 4);
    assert(got >= 1);
    assert(parser.crc_errors >= 1U);
    for (i = 0U; i < (size_t)got && i < 4U; ++i) {
        ChassisGripperCmd cmd;
        if (!ChassisProtocol_DecodeGripperCmd(&frames[i], &cmd)) {
            continue;
        }
        if (cmd.req_id == 42U) {
            gripper_frames += 1;
        }
    }
    assert(gripper_frames == 1);
}

static void test_kinematics_odometry_and_watchdog(void)
{
    float wheels[3];
    float vx = 0.0f;
    float vy = 0.0f;
    float wz = 0.0f;
    float zeros[3] = {0.0f, 0.0f, 0.0f};
    uint8_t frame[40];
    uint8_t raw[32];
    size_t raw_len = 0U;
    int i = 0;
    ChassisCoreState st;
    ChassisVelocityCmd cmd;

    assert(ChassisCore_Init(&st, chassis_calibration));
    ChassisCore_InverseKinematics(&st, 0.0f, 1000.0f, 0.0f, wheels);
    /* 按后、右前、左前的逻辑轮序检查，防止正逆解同时写反却能相互抵消。 */
    assert(fabsf(wheels[0] + 1000.0f) < 1.0e-3f);
    assert(fabsf(wheels[1] - 500.0f) < 1.0e-3f);
    assert(fabsf(wheels[2] - 500.0f) < 1.0e-3f);
    ChassisCore_ForwardKinematics(&st, wheels, &vx, &vy, &wz);
    assert(fabsf(vx) < 1.0e-2f);
    assert(fabsf(vy - 1000.0f) < 1.0e-2f);
    assert(fabsf(wz) < 1.0e-2f);

    ChassisCore_InverseKinematics(&st, 1000.0f, 0.0f, 500.0f, wheels);
    assert(fabsf(wheels[0] - 50.2f) < 1.0e-3f);
    assert(fabsf(wheels[1] - 916.2254f) < 1.0e-3f);
    assert(fabsf(wheels[2] + 815.8254f) < 1.0e-3f);
    ChassisCore_ForwardKinematics(&st, wheels, &vx, &vy, &wz);
    assert(fabsf(vx - 1000.0f) < 1.0e-2f);
    assert(fabsf(vy) < 1.0e-2f);
    assert(fabsf(wz - 500.0f) < 1.0e-2f);

    assert(ChassisCore_Init(&st, chassis_calibration));
    ChassisCore_InverseKinematics(&st, 1000.0f, 0.0f, 1000.0f, wheels);
    ChassisCore_IntegrateOdometry(&st, wheels, true, 1000, 0.2f);
    assert(fabsf(st.x_mm - (cosf(0.1f) * 200.0f)) < 0.5f);
    assert(fabsf(st.y_mm - (sinf(0.1f) * 200.0f)) < 0.5f);
    assert(fabsf(st.yaw_rad - 0.2f) < 1.0e-3f);
    assert(ChassisCore_BuildTelemetryFrame(&st, 10U, frame) == 34U);
    assert(frame[0] == 0xA5U);
    assert(frame[2] == CHASSIS_MSG_TELEMETRY);

    ChassisCore_IntegrateOdometry(&st, wheels, true, 0, 0.1f);
    assert((st.flags & CHASSIS_FLAG_IMU_READY) != 0U);
    ChassisCore_IntegrateOdometry(&st, wheels, false, 0, 0.1f);
    assert((st.flags & CHASSIS_FLAG_IMU_READY) == 0U);
    assert(fabsf(st.yaw_rad - 0.2f) < 1.0e-3f);
    assert(fabsf(st.meas_wz_mradps - 1000.0f) < 1.0e-3f);

    assert(ChassisCore_Init(&st, chassis_calibration));
    memset(&cmd, 0, sizeof cmd);
    cmd.seq = 1U;
    cmd.mode = CHASSIS_MODE_ENABLE;
    cmd.vy_mmps = 200;
    raw_len = ChassisProtocol_EncodeVelocityCmd(&cmd, raw);
    ChassisCore_OnRxBytes(&st, raw, raw_len, 0U);
    assert((st.flags & CHASSIS_FLAG_WATCHDOG_LATCHED) == 0U);
    ChassisCore_Tick1kHz(&st, 250U, zeros, false, 0);
    assert((st.flags & CHASSIS_FLAG_WATCHDOG_LATCHED) == 0U);
    ChassisCore_Tick1kHz(&st, 251U, zeros, false, 0);
    assert((st.flags & CHASSIS_FLAG_WATCHDOG_LATCHED) != 0U);
    assert(st.cmd_vy_mmps == 0.0f);
    assert(st.cmd_wheel_mmps[0] == 0.0f);

    cmd.mode = CHASSIS_MODE_DISABLE;
    cmd.vy_mmps = 0;
    for (i = 0; i < 3; ++i) {
        cmd.seq = (uint16_t)(2 + i);
        raw_len = ChassisProtocol_EncodeVelocityCmd(&cmd, raw);
        ChassisCore_OnRxBytes(&st, raw, raw_len, 300U);
    }
    assert((st.flags & CHASSIS_FLAG_WATCHDOG_LATCHED) == 0U);
}

static void test_watchdog_before_receive(void)
{
    ChassisCoreState st;
    ChassisVelocityCmd cmd = {0};
    assert(ChassisCore_Init(&st, chassis_calibration));
    cmd.mode = CHASSIS_MODE_ENABLE;
    cmd.vx_mmps = 200;
    ChassisCore_ApplyVelocity(&st, &cmd, UINT32_MAX - 249U);
    ChassisCore_ApplyVelocity(&st, &cmd, 0U);
    assert(st.mode == CHASSIS_MODE_ENABLE);

    /* 控制拍先处理串口。第 251 ms 到达的使能不能覆盖上一次超时。 */
    ChassisCore_Tick1kHz(&st, 250U, NULL, true, 0);
    ChassisCore_ApplyVelocity(&st, &cmd, 251U);
    ChassisCore_Tick1kHz(&st, 251U, NULL, true, 0);
    assert(st.flags & CHASSIS_FLAG_WATCHDOG_LATCHED);
    assert(st.mode == CHASSIS_MODE_DISABLE && st.cmd_vx_mmps == 0.0f);

    cmd.mode = CHASSIS_MODE_DISABLE;
    ChassisCore_ApplyVelocity(&st, &cmd, 252U);
    ChassisCore_ApplyVelocity(&st, &cmd, 253U);
    ChassisCore_ApplyVelocity(&st, &cmd, 504U);
    assert((st.flags & CHASSIS_FLAG_WATCHDOG_LATCHED) && st.disable_streak == 1U);
    ChassisCore_ApplyVelocity(&st, &cmd, 505U);
    ChassisCore_ApplyVelocity(&st, &cmd, 506U);
    assert(!(st.flags & CHASSIS_FLAG_WATCHDOG_LATCHED));
}

static void test_calibrated_wheel_geometry(void)
{
    ChassisCoreState st;
    float wheels[3];
    float vx, vy, wz;
    assert(ChassisCore_Init(&st, chassis_calibration));
    ChassisCore_InverseKinematics(&st, 0.0f, 0.0f, 1000.0f, wheels);
    for (size_t i = 0; i < 3; ++i)
    {
        assert(fabsf(wheels[i] - 100.4f) < 1e-4f);
        assert(st.geometry.wheel_radius_mm[i] == 35.0f);
    }
    ChassisCore_ForwardKinematics(&st, wheels, &vx, &vy, &wz);
    assert(fabsf(vx) < 1e-4f && fabsf(vy) < 1e-4f);
    assert(fabsf(wz - 1000.0f) < 1e-3f);

    /* 刻意选用不对称的轮径、切向和力臂，固定 120° 模型无法通过。 */
    const float measured[3][3] = {
        {34.0f, -90.0f, 110.0f},
        {35.0f, 0.0f, 115.0f},
        {36.0f, 135.0f, 120.0f}
    };
    const float singular[3][3] = {
        {35.0f, 0.0f, 110.0f},
        {35.0f, 0.0f, 115.0f},
        {35.0f, 0.0f, 120.0f}
    };
    assert(ChassisCore_SetGeometry(&st, measured));
    assert(!ChassisCore_SetGeometry(&st, singular));
    ChassisCore_InverseKinematics(&st, 300.0f, -100.0f, 2000.0f, wheels);
    assert(fabsf(wheels[0] - 320.0f) < 1e-3f);
    assert(fabsf(wheels[1] - 530.0f) < 1e-3f);
    assert(fabsf(wheels[2] + 42.84271f) < 1e-3f);
    assert(st.geometry.wheel_radius_mm[0] == 34.0f && st.geometry.wheel_radius_mm[2] == 36.0f);
    st.max_wheel_mmps = 420.0f;
    st.wheel_limit_mmps[0] = 160.0f;
    ChassisCore_DesaturateWheels(&st, wheels);
    ChassisCore_ForwardKinematics(&st, wheels, &vx, &vy, &wz);
    assert(fabsf(vx - 150.0f) < 1e-3f && fabsf(vy + 50.0f) < 1e-3f);
    assert(fabsf(wz - 1000.0f) < 1e-3f);
}

static void test_hand_turn_geometry(void)
{
    /* 2026-12-28 手转记录。原始轮角按 -CAN1、-CAN3、-CAN2 转为逻辑轮角。 */
    static const struct {
        int16_t wheel_mrad[3];
        int16_t imu_yaw_mrad;
    } turns[] = {
        {{ 2412,  3381,  3621},  1087}, /* A1 */
        {{-3096, -3709, -4200}, -1288}, /* A2 */
        {{ 2632,  4378,  3782},  1253}, /* B4 */
        {{-3674, -3832, -3972}, -1332}  /* B5 */
    };
    ChassisCoreState st;
    assert(ChassisCore_Init(&st, chassis_calibration));
    for (size_t i = 0; i < sizeof(turns) / sizeof(turns[0]); ++i)
    {
        float arc_mm[3];
        for (size_t j = 0; j < 3; ++j)
        {
            arc_mm[j] = turns[i].wheel_mrad[j] * 0.001f * st.geometry.wheel_radius_mm[j];
        }
        /* 正解线性，输入累计弧长可直接求转角，允许手转时车心发生平移。 */
        float dx_mm, dy_mm, yaw_mrad;
        ChassisCore_ForwardKinematics(&st, arc_mm, &dx_mm, &dy_mm, &yaw_mrad);
        assert(fabsf(yaw_mrad - turns[i].imu_yaw_mrad) < 10.0f);
    }
}

static void expect_applied(const ChassisCoreState *st, float vx, float vy, float wz)
{
    assert(fabsf(st->applied_vx_mmps - vx) < 0.001f);
    assert(fabsf(st->applied_vy_mmps - vy) < 0.001f);
    assert(fabsf(st->applied_wz_mradps - wz) < 0.001f);
    /* 后、右前、左前的轮缘速度，独立核对三轮与前馈使用的车体目标。 */
    const float turn = 0.1004f * wz;
    assert(fabsf(st->cmd_wheel_mmps[0] - (turn - vy)) < 0.001f);
    assert(fabsf(st->cmd_wheel_mmps[1] - (turn + 0.8660254f * vx + 0.5f * vy)) < 0.001f);
    assert(fabsf(st->cmd_wheel_mmps[2] - (turn - 0.8660254f * vx + 0.5f * vy)) < 0.001f);
}

static void expect_yaw_reset(const ChassisCoreState *st)
{
    assert(!st->yaw_rate_filter_valid && st->yaw_rate_reduction_mradps == 0.0f);
}

static void test_realtime_yaw_feedback(void)
{
    ChassisCoreState st;
    ChassisVelocityCmd cmd = {.seq = 65535U, .mode = CHASSIS_MODE_ENABLE, .vx_mmps = 350};
    const float stopped[3] = {0};
    assert(ChassisCore_Init(&st, chassis_calibration));
    ChassisCore_ApplyVelocity(&st, &cmd, 0U);
    assert(st.last_cmd_seq == 65535U);
    ChassisCore_Tick1kHz(&st, 1U, stopped, true, 200);
    expect_applied(&st, 350, 0, 0);
    ChassisCore_Tick1kHz(&st, 2U, stopped, true, -200);
    expect_applied(&st, 350, 0, 0);
    expect_yaw_reset(&st);

    cmd.seq = 0U;
    cmd.vx_mmps = 0;
    cmd.wz_mradps = 100;
    ChassisCore_ApplyVelocity(&st, &cmd, 3U);
    assert(st.last_cmd_seq == 0U);
    ChassisCore_Tick1kHz(&st, 3U, stopped, true, 125);
    expect_applied(&st, 0, 0, 100);  /* 恰好在 25 mrad/s 死区边缘。 */
    assert(st.yaw_rate_filter_valid && st.yaw_rate_filtered_mradps == 125.0f);
    /* 25 ms 时滤波系数为 1/2。135 - 100 - 25 = 10，削减 9 mrad/s。 */
    ChassisCore_Tick1kHz(&st, 28U, stopped, true, 145);
    expect_applied(&st, 0, 0, 91);
    /* 同拍收帧和重复 Tick 不推进滤波或削减；超速消失，1 ms 只释放 1.6。 */
    ChassisCore_ApplyVelocity(&st, &cmd, 28U);
    ChassisCore_Tick1kHz(&st, 28U, stopped, true, 900);
    expect_applied(&st, 0, 0, 91);
    assert(st.gyro_z_mradps == 900 && st.yaw_rate_filtered_mradps == 135.0f);
    ChassisCore_Tick1kHz(&st, 29U, stopped, true, -665);
    expect_applied(&st, 0, 0, 92.6f);
    ChassisCore_Tick1kHz(&st, 30U, stopped, false, 500);
    expect_yaw_reset(&st);
    ChassisCore_Tick1kHz(&st, 31U, stopped, true, 500);
    assert(st.yaw_rate_filtered_mradps == 500.0f);
    expect_applied(&st, 0, 0, 98.4f);

    cmd.wz_mradps = 0;
    ChassisCore_ApplyVelocity(&st, &cmd, 32U);
    expect_yaw_reset(&st);
    expect_applied(&st, 0, 0, 0);
    ChassisCore_Tick1kHz(&st, 32U, stopped, true, 1000);
    expect_applied(&st, 0, 0, 0);
    cmd.wz_mradps = 100;
    ChassisCore_ApplyVelocity(&st, &cmd, 33U);
    ChassisCore_Tick1kHz(&st, 33U, stopped, true, 500);
    assert(st.yaw_rate_reduction_mradps > 0);
    cmd.mode = CHASSIS_MODE_DISABLE;
    cmd.vx_mmps = 300;
    ChassisCore_ApplyVelocity(&st, &cmd, 34U);
    expect_yaw_reset(&st);
    ChassisCore_Tick1kHz(&st, 34U, stopped, true, -900);
    expect_applied(&st, 0, 0, 0);
}

static void test_spin_feedback_direction(void)
{
    const float stopped[3] = {0};
    for (int sign = -1; sign <= 1; sign += 2) {
        ChassisCoreState st;
        ChassisVelocityCmd cmd = {.mode = CHASSIS_MODE_ENABLE};
        assert(ChassisCore_Init(&st, chassis_calibration));
        /* 100 Hz 上位机按 6 rad/s² 加减速，每拍变化 60 mrad/s，未超速时逐拍透传。 */
        for (int i = 0; i <= 20; ++i) {
            cmd.wz_mradps = (int16_t)(sign * 60 * (i <= 10 ? i : 20 - i));
            ChassisCore_ApplyVelocity(&st, &cmd, 10U * i);
            ChassisCore_Tick1kHz(&st, 10U * i, stopped, true, 0);
            expect_applied(&st, 0, 0, cmd.wz_mradps);
        }
        /* spin2 的 46 / 705 mrad/s，正反方向均最多削减原目标的 40%。 */
        cmd.wz_mradps = (int16_t)(sign * 46);
        ChassisCore_ApplyVelocity(&st, &cmd, 201U);
        ChassisCore_Tick1kHz(&st, 201U, stopped, true, sign * 705);
        expect_applied(&st, 0, 0, sign * 44.4f);
        ChassisCore_Tick1kHz(&st, 221U, stopped, true, sign * 705);
        expect_applied(&st, 0, 0, sign * 27.6f);
        assert(st.mode == CHASSIS_MODE_ENABLE && st.cmd_wz_mradps == cmd.wz_mradps);

        /* 旧方向仍有 18.4 mrad/s 削减，显式反转首拍必须清掉并透传新目标。 */
        cmd.wz_mradps = (int16_t)(-sign * 46);
        ChassisCore_ApplyVelocity(&st, &cmd, 222U);
        ChassisCore_Tick1kHz(&st, 222U, stopped, true, sign * 705);
        assert(st.yaw_rate_reduction_mradps == 0.0f);
        expect_applied(&st, 0, 0, -sign * 46);

        cmd.vx_mmps = sign > 0 ? 100 : 0;
        cmd.vy_mmps = sign < 0 ? 100 : 0;
        cmd.wz_mradps = (int16_t)(sign * 46);
        ChassisCore_ApplyVelocity(&st, &cmd, 223U);
        ChassisCore_Tick1kHz(&st, 223U, stopped, true, sign * 705);
        ChassisCore_Tick1kHz(&st, 243U, stopped, true, sign * 705);
        expect_applied(&st, cmd.vx_mmps, cmd.vy_mmps, sign * 27.6f);
        cmd.wz_mradps = 0;
        ChassisCore_ApplyVelocity(&st, &cmd, 244U);
        ChassisCore_Tick1kHz(&st, 244U, stopped, true, sign * 705);
        expect_applied(&st, cmd.vx_mmps, cmd.vy_mmps, 0);
        expect_yaw_reset(&st);
    }
}

static void test_yaw_reduction_caps(void)
{
    for (int sign = -1; sign <= 1; sign += 2) {
        ChassisCoreState st;
        ChassisVelocityCmd cmd = {.mode = CHASSIS_MODE_ENABLE, .wz_mradps = (int16_t)(sign * 400)};
        assert(ChassisCore_Init(&st, chassis_calibration));
        ChassisCore_ApplyVelocity(&st, &cmd, 0U);
        ChassisCore_Tick1kHz(&st, 0U, NULL, true, sign * 400);
        /* 持续同向超速后转为反向反馈。每 10 ms 增减 16，达到 160 后完全释放。 */
        for (int i = 1; i <= 20; ++i) {
            ChassisCore_Tick1kHz(&st, 10U * i, NULL, true, sign * (i <= 10 ? 650 : -650));
            const float reduction = 16.0f * (i <= 10 ? i : 20 - i);
            assert(fabsf(st.yaw_rate_reduction_mradps - reduction) < 0.001f);
            expect_applied(&st, 0, 0, sign * (400 - reduction));
        }
        cmd.wz_mradps = (int16_t)(sign * 1200);
        ChassisCore_ApplyVelocity(&st, &cmd, 210U);
        for (uint32_t t = 210; t <= 410; t += 50) {
            ChassisCore_Tick1kHz(&st, t, NULL, true, sign * 2000);
        }
        expect_applied(&st, 0, 0, sign * 900);  /* 大指令受 300 mrad/s 绝对上限约束。 */
        /* 突降至 100 时，旧削减必须立即收进新上限，不能按 1.6 逐步退回。 */
        cmd.wz_mradps = (int16_t)(sign * 100);
        ChassisCore_ApplyVelocity(&st, &cmd, 411U);
        ChassisCore_Tick1kHz(&st, 411U, NULL, true, sign * 2000);
        expect_applied(&st, 0, 0, sign * 60);
        assert(fabsf(st.yaw_rate_reduction_mradps - 40.0f) < 0.001f);
        cmd.mode = CHASSIS_MODE_ESTOP_BRAKE;
        ChassisCore_ApplyVelocity(&st, &cmd, 412U);
        expect_yaw_reset(&st);
        expect_applied(&st, 0, 0, 0);
    }
}

static void test_yaw_timing_and_desaturation(void)
{
    ChassisCoreState st;
    ChassisVelocityCmd cmd = {.mode = CHASSIS_MODE_ENABLE, .vx_mmps = 50, .vy_mmps = -100, .wz_mradps = 1000};
    assert(ChassisCore_Init(&st, chassis_calibration));
    const uint32_t start = UINT32_MAX - 5U;
    ChassisCore_ApplyVelocity(&st, &cmd, start);
    ChassisCore_Tick1kHz(&st, start, NULL, true, 1000);
    expect_applied(&st, 50, -100, 1000);
    ChassisCore_Tick1kHz(&st, start + 10U, NULL, true, 2050);
    expect_applied(&st, 50, -100, 984);
    /* 迟到 120 ms，滤波和削减最多推进 50 ms。削减 16+80，第一轮触发 1/2 限幅。 */
    st.wheel_limit_mmps[0] = 0.5f * (100 + 0.1004f * 904);
    ChassisCore_Tick1kHz(&st, start + 130U, NULL, true, 1600);
    expect_applied(&st, 25, -50, 452);
    assert(fabsf(st.yaw_rate_filtered_mradps - 1500) < 0.001f);
    assert(fabsf(st.yaw_rate_reduction_mradps - 96) < 0.001f);
    assert(st.cmd_vx_mmps == 50 && st.cmd_vy_mmps == -100 && st.cmd_wz_mradps == 1000);
    st.wheel_limit_mmps[0] = 0;
    ChassisCore_Tick1kHz(&st, start + 131U, NULL, true, 1500);
    expect_applied(&st, 50, -100, 902.4f);  /* 解除轮速限幅后只沿用削减量。 */
    ChassisCore_Tick1kHz(&st, start + 251U, NULL, true, 0);
    assert(st.flags & CHASSIS_FLAG_WATCHDOG_LATCHED);
    expect_yaw_reset(&st);
    expect_applied(&st, 0, 0, 0);
}

static void test_missing_feedback_stops_odometry(void)
{
    ChassisCoreState st;
    ChassisVelocityCmd cmd = {0};
    ChassisTelemetryFrame telemetry;
    const float measured[3] = {-140.0f, 180.0f, 80.0f};
    assert(ChassisCore_Init(&st, chassis_calibration));
    cmd.mode = CHASSIS_MODE_ENABLE;
    cmd.vx_mmps = 450;
    ChassisCore_ApplyVelocity(&st, &cmd, 100U);
    ChassisCore_Tick1kHz(&st, 100U, measured, true, 250);
    const float x = st.x_mm;
    const float y = st.y_mm;
    const float yaw = st.yaw_rad;
    assert(x > 0.0f && y > 0.0f && yaw > 0.0f);
    ChassisCore_Tick1kHz(&st, 130U, NULL, false, 0);
    ChassisCore_RefreshTelemetry(&st, 130U, &telemetry);
    assert(st.x_mm == x && st.y_mm == y && st.yaw_rad == yaw);
    assert(telemetry.vx_mmps == 0 && telemetry.vy_mmps == 0 && telemetry.wz_mradps == 0);
    /* 恢复时仅积分新的一拍，不能补算失联时间。 */
    ChassisCore_Tick1kHz(&st, 131U, measured, true, 250);
    assert(fabsf(st.yaw_rad - 2.0f * yaw) < 1.0e-6f);
    ChassisCore_Tick1kHz(&st, 132U, NULL, true, 250);
    assert(fabsf(st.yaw_rad - 3.0f * yaw) < 1.0e-6f);
    assert((st.flags & CHASSIS_FLAG_IMU_READY) != 0U && st.gyro_z_mradps == 250);
    ChassisCore_Tick1kHz(&st, 133U, NULL, false, 450);
    assert((st.flags & CHASSIS_FLAG_IMU_READY) == 0U && st.gyro_z_mradps == 0);
    assert(fabsf(st.yaw_rad - 3.0f * yaw) < 1.0e-6f);
}

static void test_yaw_wrap_and_gripper_lifecycle(void)
{
    ChassisCoreState st;
    float spin_wheels[3];
    uint8_t raw[32];
    uint8_t telem_bytes[40];
    size_t raw_len = 0U;
    size_t tlm_len = 0U;
    SerialFrameParserC parser;
    SerialFrame frame;
    SerialFrame frames[4];
    ChassisTelemetryFrame tlm;
    ChassisGripperCmd gcmd;
    ChassisGripperAckFrame ack;
    float zeros[3] = {0.0f, 0.0f, 0.0f};
    int i = 0;

    /* 1. Multi-turn spin (>12 turns) must wrap yaw_rad into [-pi, pi] and avoid int16 saturation */
    assert(ChassisCore_Init(&st, chassis_calibration));
    ChassisCore_InverseKinematics(&st, 0.0f, 0.0f, 2000.0f, spin_wheels);
    for (i = 0; i < 400; ++i) {
        ChassisCore_IntegrateOdometry(&st, spin_wheels, true, 2000, 0.1f);
        assert(fabsf(st.yaw_rad) <= 3.1416f);
    }
    tlm_len = ChassisCore_BuildTelemetryFrame(&st, 100U, telem_bytes);
    assert(tlm_len == 34U);
    SerialFrame_ParserInit(&parser);
    assert(feed_all(&parser, telem_bytes, tlm_len, &frame, 1) == 1);
    assert(ChassisProtocol_DecodeTelemetry(&frame, &tlm));
    assert(tlm.yaw_mrad >= -3142 && tlm.yaw_mrad <= 3142);

    /* 2. Early terminal completion clears busy and prevents false timeout across UINT32_MAX */
    assert(ChassisCore_Init(&st, chassis_calibration));
    memset(&gcmd, 0, sizeof gcmd);
    gcmd.req_id = 77U;
    gcmd.action = CHASSIS_GRIPPER_CLOSE;
    gcmd.target_01deg = -500;
    gcmd.timeout_ms = 500U;
    raw_len = ChassisProtocol_EncodeGripperCmd(&gcmd, raw);
    ChassisCore_OnRxBytes(&st, raw, raw_len, 0xFFFFFF00U);
    assert(st.gripper_busy == 1U);
    assert(st.gripper_state == CHASSIS_GRIPPER_MOVING);
    ChassisCore_CompleteGripper(&st, CHASSIS_GRIPPER_STALLED, -430);
    assert(st.gripper_busy == 0U);
    assert(st.gripper_state == CHASSIS_GRIPPER_STALLED);
    assert(st.tx_len > 0U);
    SerialFrame_ParserInit(&parser);
    assert(feed_all(&parser, st.tx_frame, st.tx_len, frames, 4) == 2);
    assert(ChassisProtocol_DecodeGripperAck(&frames[0], &ack) && ack.status == CHASSIS_GRIPPER_MOVING);
    assert(ChassisProtocol_DecodeGripperAck(&frames[1], &ack) && ack.status == CHASSIS_GRIPPER_STALLED && ack.gripper_pos_01deg == -430);
    st.tx_len = 0U;

    ChassisCore_Tick1kHz(&st, 0xFFFFFF00U + 600U, zeros, false, 0);
    assert(st.gripper_state == CHASSIS_GRIPPER_STALLED);
    assert(st.tx_len == 0U);

    /* 3. Wrap-around timeout when NOT completed */
    gcmd.req_id = 78U;
    gcmd.timeout_ms = 300U;
    raw_len = ChassisProtocol_EncodeGripperCmd(&gcmd, raw);
    ChassisCore_OnRxBytes(&st, raw, raw_len, 0xFFFFFF80U);
    st.tx_len = 0U;
    ChassisCore_Tick1kHz(&st, 0xFFFFFF80U + 299U, zeros, false, 0);
    assert(st.gripper_busy == 1U);
    assert(st.gripper_state == CHASSIS_GRIPPER_MOVING);
    ChassisCore_Tick1kHz(&st, 0xFFFFFF80U + 300U, zeros, false, 0);
    assert(st.gripper_busy == 0U);
    assert(st.gripper_state == CHASSIS_GRIPPER_TIMEOUT);
    assert(st.tx_len > 0U);
}

static uint8_t count_gripper_calls(void *user, const ChassisGripperCmd *cmd, int16_t *pos)
{
    int *calls = (int *)user;
    (void)cmd;
    (void)pos;
    ++(*calls);
    return CHASSIS_GRIPPER_MOVING;
}

static void test_estop_watchdog_gripper_interlock(void)
{
    ChassisCoreState st;
    ChassisVelocityCmd cmd = {0};
    ChassisGripperCmd grip = {42U, CHASSIS_GRIPPER_CLOSE, -500, 1000U};
    SerialFrameParserC parser;
    SerialFrame frames[4];
    ChassisGripperAckFrame ack;
    int calls = 0;

    assert(ChassisCore_Init(&st, chassis_calibration));
    st.gripper_hook = count_gripper_calls;
    st.gripper_user = &calls;
    ChassisCore_ApplyGripper(&st, &grip, 0U);
    cmd.mode = CHASSIS_MODE_ESTOP_BRAKE;
    ChassisCore_ApplyVelocity(&st, &cmd, 1U);
    ++grip.req_id;
    ChassisCore_ApplyGripper(&st, &grip, 2U);
    ChassisCore_Tick1kHz(&st, 252U, NULL, false, 0);
    assert(st.mode == CHASSIS_MODE_ESTOP_BRAKE);
    assert((st.flags & CHASSIS_FLAG_WATCHDOG_LATCHED) != 0U);
    assert(st.gripper_busy && st.gripper_req_id == 42U && calls == 1);
    ChassisCore_CompleteGripper(&st, CHASSIS_GRIPPER_REACHED, -500);
    SerialFrame_ParserInit(&parser);
    assert(feed_all(&parser, st.tx_frame, st.tx_len, frames, 4) == 3);
    assert(ChassisProtocol_DecodeGripperAck(&frames[1], &ack));
    assert(ack.req_id == 43U && ack.status == CHASSIS_GRIPPER_REJECTED);
    assert(ChassisProtocol_DecodeGripperAck(&frames[2], &ack));
    assert(ack.req_id == 42U && ack.status == CHASSIS_GRIPPER_REACHED);

    /* 先超时锁存再急停，只有连续三帧禁用才允许恢复。 */
    assert(ChassisCore_Init(&st, chassis_calibration));
    st.gripper_hook = count_gripper_calls;
    st.gripper_user = &calls;
    cmd.mode = CHASSIS_MODE_ENABLE;
    ChassisCore_ApplyVelocity(&st, &cmd, 0U);
    ChassisCore_Tick1kHz(&st, 251U, NULL, false, 0);
    ChassisCore_ApplyGripper(&st, &grip, 252U);
    assert(!st.gripper_busy && calls == 1);
    assert(feed_all(&parser, st.tx_frame, st.tx_len, frames, 4) == 1);
    assert(ChassisProtocol_DecodeGripperAck(&frames[0], &ack));
    assert(ack.req_id == 43U && ack.status == CHASSIS_GRIPPER_REJECTED);
    cmd.mode = CHASSIS_MODE_ESTOP_BRAKE;
    ChassisCore_ApplyVelocity(&st, &cmd, 253U);
    assert(st.mode == CHASSIS_MODE_ESTOP_BRAKE);
    cmd.mode = CHASSIS_MODE_DISABLE;
    ChassisCore_ApplyVelocity(&st, &cmd, 254U);
    ChassisCore_ApplyVelocity(&st, &cmd, 255U);
    assert(st.mode == CHASSIS_MODE_ESTOP_BRAKE);
    ChassisCore_ApplyVelocity(&st, &cmd, 256U);
    assert(st.mode == CHASSIS_MODE_DISABLE && !(st.flags & CHASSIS_FLAG_WATCHDOG_LATCHED));
    ChassisCore_ApplyGripper(&st, &grip, 257U);
    assert(st.gripper_busy && calls == 2);
}

static void test_gripper_retry(void)
{
    ChassisCoreState st;
    ChassisGripperCmd cmd = {1U, CHASSIS_GRIPPER_CLOSE, -500, 500U};
    SerialFrameParserC parser;
    SerialFrame frames[4];
    ChassisGripperAckFrame ack;
    int calls = 0;
    assert(ChassisCore_Init(&st, chassis_calibration));
    st.gripper_hook = count_gripper_calls;
    st.gripper_user = &calls;

    /* 两次补发跨过动作完成时刻，均只应补回执。 */
    ChassisCore_ApplyGripper(&st, &cmd, 200U);
    ChassisCore_ApplyGripper(&st, &cmd, 250U);
    assert(st.gripper_start_ms == 200U);
    ChassisCore_CompleteGripper(&st, CHASSIS_GRIPPER_REACHED, -500);
    ChassisCore_ApplyGripper(&st, &cmd, 300U);
    assert(calls == 1 && !st.gripper_busy);
    SerialFrame_ParserInit(&parser);
    assert(feed_all(&parser, st.tx_frame, st.tx_len, frames, 4) == 4);
    assert(ChassisProtocol_DecodeGripperAck(&frames[1], &ack));
    assert(ack.req_id == 1U && ack.status == CHASSIS_GRIPPER_MOVING);
    assert(ChassisProtocol_DecodeGripperAck(&frames[3], &ack));
    assert(ack.req_id == 1U && ack.status == CHASSIS_GRIPPER_REACHED);

    /* 上位机重启后，序号相同也能执行新命令。 */
    ChassisCore_ApplyGripper(&st, &cmd, 600U);
    assert(calls == 2 && st.gripper_busy);
    cmd.action = CHASSIS_GRIPPER_STOP;
    ChassisCore_ApplyGripper(&st, &cmd, 610U);
    assert(calls == 3);
}

static void test_saturation_rejected_busy_and_battery_u16(void)
{
    ChassisCoreState st;
    ChassisTelemetryFrame tlm;
    ChassisGripperCmd cmd;
    uint8_t raw[40];
    SerialFrameParserC parser;
    SerialFrame frame;

    /* 1. NaN/Inf and out-of-range floats saturate safely without UB */
    assert(ChassisCore_SaturateI16(NAN) == 0);
    assert(ChassisCore_SaturateI16(INFINITY) == 32767);
    assert(ChassisCore_SaturateI16(-INFINITY) == -32768);
    assert(ChassisCore_SaturateI16(99999.0f) == 32767);
    assert(ChassisCore_SaturateI16(-99999.0f) == -32768);
    assert(ChassisCore_SaturateI32(NAN) == 0);

    /* 2. Unsigned battery_mv > 32767 round-trips cleanly */
    assert(ChassisCore_Init(&st, chassis_calibration));
    st.battery_mv = 40000U;
    st.x_mm = 1e12f;
    assert(ChassisCore_BuildTelemetryFrame(&st, 55U, raw) == 34U);
    SerialFrame_ParserInit(&parser);
    assert(feed_all(&parser, raw, 34U, &frame, 1) == 1);
    assert(ChassisProtocol_DecodeTelemetry(&frame, &tlm));
    assert(tlm.battery_mv == 40000U);
    assert(tlm.odom_x_mm == INT32_MAX);

    /* 3. Rejected 0x02 while busy must not clobber active gripper request */
    assert(ChassisCore_Init(&st, chassis_calibration));
    cmd.req_id = 10U;
    cmd.action = CHASSIS_GRIPPER_CLOSE;
    cmd.target_01deg = -500;
    cmd.timeout_ms = 500U;
    ChassisCore_ApplyGripper(&st, &cmd, 100U);
    assert(st.gripper_busy == 1U && st.gripper_req_id == 10U);
    st.tx_len = 0U;

    cmd.req_id = 11U;
    cmd.action = 99U; /* invalid action */
    ChassisCore_ApplyGripper(&st, &cmd, 120U);
    assert(st.gripper_busy == 1U && st.gripper_req_id == 10U);
    assert(st.gripper_state == CHASSIS_GRIPPER_MOVING);
    assert(st.tx_len > 0U);
    SerialFrame_ParserInit(&parser);
    assert(feed_all(&parser, st.tx_frame, st.tx_len, &frame, 1) == 1);
    {
        ChassisGripperAckFrame ack;
        assert(ChassisProtocol_DecodeGripperAck(&frame, &ack));
        assert(ack.req_id == 11U && ack.status == CHASSIS_GRIPPER_REJECTED);
    }

    /* 4. CompleteGripper when not busy is a no-op */
    ChassisCore_CompleteGripper(&st, CHASSIS_GRIPPER_REACHED, -500);
    st.tx_len = 0U;
    ChassisCore_CompleteGripper(&st, CHASSIS_GRIPPER_TIMEOUT, -500);
    assert(st.tx_len == 0U);
}

static void test_hardening_guards(void)
{
    ChassisCoreState st;
    ChassisVelocityCmd vcmd;
    ChassisGripperCmd gcmd;
    SerialFrameParserC parser;
    SerialFrame frame;
    uint8_t stream[128];
    uint8_t ack1[16];
    uint8_t ack2[16];
    size_t n1 = 0U;
    size_t n2 = 0U;
    size_t pos = 0U;
    int got = 0;

    /* 1. False SOF unmasking two back-to-back valid frames via TryPop */
    {
        ChassisGripperAckFrame a1 = {1U, CHASSIS_GRIPPER_MOVING, 0};
        ChassisGripperAckFrame a2 = {2U, CHASSIS_GRIPPER_REACHED, -500};
        n1 = ChassisProtocol_EncodeGripperAck(&a1, ack1);
        n2 = ChassisProtocol_EncodeGripperAck(&a2, ack2);
        stream[pos++] = 0xA5U;
        stream[pos++] = 0x02U;
        stream[pos++] = 0x11U;
        stream[pos++] = 0x1DU; /* bogus length=29 -> total=35 */
        memcpy(stream + pos, ack1, n1);
        pos += n1;
        memcpy(stream + pos, ack2, n2);
        pos += n2;
        /* Pad to trigger bogus CRC check while both valid frames sit in buffer */
        while (pos < 35U)
        {
            stream[pos++] = 0x00U;
        }
        SerialFrame_ParserInit(&parser);
        for (size_t i = 0U; i < pos; ++i)
        {
            if (SerialFrame_ParserFeedByte(&parser, stream[i], &frame))
            {
                do
                {
                    got += 1;
                } while (SerialFrame_ParserTryPop(&parser, &frame));
            }
        }
        assert(got == 2);
    }

    /* 2. Invalid mode > 2 ignored without corrupting mode or refreshing watchdog */
    assert(ChassisCore_Init(&st, chassis_calibration));
    memset(&vcmd, 0, sizeof(vcmd));
    vcmd.mode = CHASSIS_MODE_ENABLE;
    vcmd.vx_mmps = 200;
    ChassisCore_ApplyVelocity(&st, &vcmd, 100U);
    vcmd.mode = 99U;
    vcmd.vx_mmps = 500;
    ChassisCore_ApplyVelocity(&st, &vcmd, 250U);
    assert(st.mode == CHASSIS_MODE_ENABLE);
    assert(st.last_cmd_ms == 100U);
    assert(st.cmd_vx_mmps == 200.0f);

    /* 3. 1 ms backward timestamp does not false-trigger watchdog or gripper timeout */
    ChassisCore_Tick1kHz(&st, 99U, NULL, false, 0);
    assert((st.flags & CHASSIS_FLAG_WATCHDOG_LATCHED) == 0U);
    assert((st.flags & CHASSIS_FLAG_ENABLED) != 0U);
    gcmd.req_id = 77U;
    gcmd.action = CHASSIS_GRIPPER_CLOSE;
    gcmd.target_01deg = -500;
    gcmd.timeout_ms = 500U;
    ChassisCore_ApplyGripper(&st, &gcmd, 100U);
    ChassisCore_Tick1kHz(&st, 99U, NULL, false, 0);
    assert(st.gripper_busy == 1U);

    /* 4. Non-terminal status passed to CompleteGripper is ignored */
    ChassisCore_CompleteGripper(&st, CHASSIS_GRIPPER_MOVING, -100);
    assert(st.gripper_busy == 1U);

    /* 5. TX buffer overflow increments tx_dropped */
    st.tx_len = 0U;
    st.tx_dropped = 0U;
    for (int i = 0; i < 20; ++i)
    {
        ChassisCore_QueueGripperAck(&st, CHASSIS_GRIPPER_MOVING);
    }
    assert(st.tx_dropped > 0U);
}

static void test_precision_and_safety_hardening(void)
{
    ChassisCoreState st;
    ChassisVelocityCmd vcmd;
    float wheels[3] = {100.0f, 100.0f, 100.0f};
    float bad_wheels[3] = {NAN, 0.0f, 0.0f};
    float desat_wheels[3] = {600.0f, -300.0f, 300.0f};

    /* 1. Real elapsed dt integration and duplicate-ms skip */
    assert(ChassisCore_Init(&st, chassis_calibration));
    ChassisCore_Tick1kHz(&st, 100U, wheels, true, 625);
    const float yaw_first = st.yaw_rad;
    assert(yaw_first > 0.0f);
    ChassisCore_Tick1kHz(&st, 100U, wheels, true, 625);
    assert(fabsf(st.yaw_rad - yaw_first) < 1e-7f);
    ChassisCore_Tick1kHz(&st, 110U, wheels, true, 625);
    assert(st.yaw_rad > yaw_first * 5.0f);

    /* 2. NaN wheel speed does not poison odometry */
    const float saved_x = st.x_mm;
    const float saved_y = st.y_mm;
    const float saved_yaw = st.yaw_rad;
    ChassisCore_IntegrateOdometry(&st, bad_wheels, false, 0, 0.01f);
    assert(st.x_mm == saved_x && st.y_mm == saved_y && st.yaw_rad == saved_yaw);

    /* 静止校准不能跨越运动、掉帧和坏数据。 */
    GyroBias bias = {0};
    uint8_t raw_gyro[9] = {0, GYRO_ID, 0, 0, 0, 0, 0, 10, 0};
    for (uint32_t t = 0; t < 511; ++t) {assert(!Gyro_Decode(&bias, t, raw_gyro).ready);}
    raw_gyro[3] = 200;
    assert(!Gyro_Decode(&bias, 511, raw_gyro).ready && bias.count == 0);
    raw_gyro[3] = 0;
    assert(!Gyro_Decode(&bias, 512, raw_gyro).ready);
    assert(!Gyro_Decode(&bias, 520, raw_gyro).ready && bias.count == 1);
    assert(!Gyro_Decode(&bias, 521, NULL).ready && bias.count == 0);
    for (uint32_t t = 522; t < 1033; ++t) {assert(!Gyro_Decode(&bias, t, raw_gyro).ready);}
    GyroSample sample = Gyro_Decode(&bias, 1033, raw_gyro);
    assert(sample.ready && sample.rate_mradps == 0);
    raw_gyro[8] = 0x40;
    assert(Gyro_Decode(&bias, 1034, raw_gyro).rate_mradps == 4363);
    raw_gyro[8] = 0xc0;
    assert(Gyro_Decode(&bias, 1035, raw_gyro).rate_mradps == -4363);
    raw_gyro[1] = 0xff;
    assert(!Gyro_Decode(&bias, 1036, raw_gyro).ready);

    /* 4. Proportional wheel desaturation preserves ratios */
    st.max_wheel_mmps = 300.0f;
    ChassisCore_DesaturateWheels(&st, desat_wheels);
    assert(fabsf(desat_wheels[0] - 300.0f) < 1e-4f);
    assert(fabsf(desat_wheels[1] + 150.0f) < 1e-4f);
    assert(fabsf(desat_wheels[2] - 150.0f) < 1e-4f);

    /* 5. Motor fault interlock forces zero velocity even on ENABLE */
    assert(ChassisCore_Init(&st, chassis_calibration));
    ChassisCore_SetMotorFault(&st, true);
    memset(&vcmd, 0, sizeof(vcmd));
    vcmd.mode = CHASSIS_MODE_ENABLE;
    vcmd.vx_mmps = 500;
    ChassisCore_ApplyVelocity(&st, &vcmd, 10U);
    assert(st.cmd_vx_mmps == 0.0f && st.cmd_wheel_mmps[0] == 0.0f);
    assert((st.flags & CHASSIS_FLAG_ENABLED) == 0U);
    ChassisCore_SetMotorFault(&st, false);
    ChassisCore_ApplyVelocity(&st, &vcmd, 20U);
    assert(st.cmd_vx_mmps == 500.0f && (st.flags & CHASSIS_FLAG_ENABLED) != 0U);
    /* 运行中发生故障，BSP 在下一条速度命令之前读到的模式就必须失能。 */
    ChassisCore_SetMotorFault(&st, true);
    assert(st.mode == CHASSIS_MODE_DISABLE && st.cmd_wheel_mmps[1] == 0.0f);
    ChassisCore_SetMotorFault(&st, false);
    assert(st.mode == CHASSIS_MODE_DISABLE && (st.flags & CHASSIS_FLAG_ENABLED) == 0U);
    vcmd.mode = CHASSIS_MODE_ESTOP_BRAKE;
    ChassisCore_ApplyVelocity(&st, &vcmd, 21U);
    ChassisCore_SetMotorFault(&st, true);
    ChassisCore_Tick1kHz(&st, 22U, wheels, false, 0);
    assert(st.mode == CHASSIS_MODE_ESTOP_BRAKE);

    /* 6. Partial DMA send drain via ConsumeTx */
    st.tx_len = 0U;
    ChassisCore_QueueGripperAck(&st, CHASSIS_GRIPPER_MOVING);
    ChassisCore_QueueGripperAck(&st, CHASSIS_GRIPPER_REACHED);
    assert(st.tx_len == 26U);
    ChassisCore_ConsumeTx(&st, 13U);
    assert(st.tx_len == 13U);
    assert(st.tx_frame[0] == SERIAL_FRAME_SOF);
    ChassisCore_ConsumeTx(&st, 20U);
    assert(st.tx_len == 0U);

    /* 7. ResetOdometry clears pose cleanly */
    st.x_mm = 123.0f;
    st.y_mm = -456.0f;
    st.yaw_rad = 1.2f;
    ChassisCore_ResetOdometry(&st);
    assert(st.x_mm == 0.0f && st.y_mm == 0.0f && st.yaw_rad == 0.0f);

    /* 7b. Same-millisecond tick (diff == 0) must still update IMU ready flag & gyro rate */
    ChassisCore_SetMotorFault(&st, false);
    vcmd.mode = CHASSIS_MODE_ENABLE;
    vcmd.vx_mmps = 200;
    ChassisCore_ApplyVelocity(&st, &vcmd, 28U);
    assert(st.mode == CHASSIS_MODE_ESTOP_BRAKE && st.cmd_vx_mmps == 0.0f);
    vcmd.mode = CHASSIS_MODE_DISABLE;
    ChassisCore_ApplyVelocity(&st, &vcmd, 29U);
    assert(st.mode == CHASSIS_MODE_DISABLE);
    vcmd.mode = CHASSIS_MODE_ENABLE;
    vcmd.vx_mmps = 200;
    vcmd.vy_mmps = 0;
    vcmd.wz_mradps = 0;
    ChassisCore_ApplyVelocity(&st, &vcmd, 30U);
    assert(st.mode == CHASSIS_MODE_ENABLE);
    ChassisCore_Tick1kHz(&st, 30U, wheels, true, 500);
    assert((st.flags & CHASSIS_FLAG_IMU_READY) != 0U && st.gyro_z_mradps == 500);
    ChassisCore_Tick1kHz(&st, 30U, wheels, false, 0);
    assert((st.flags & CHASSIS_FLAG_IMU_READY) == 0U && st.gyro_z_mradps == 0);
    assert(fabsf(st.cmd_wheel_mmps[0]) < 1e-4f);

    /* 7c. BMI088 temperature decode (11-bit signed) & 40 C PI heater controller */
    {
        GyroTempCtrl tc = {0.0f};
        assert(fabsf(Gyro_DecodeTempC(0x00U, 0x00U) - 23.0f) < 1e-4f);
        /* +136 LSB = +17.0 C -> 40.0 C */
        assert(fabsf(Gyro_DecodeTempC(0x11U, 0x00U) - 40.0f) < 1e-4f);
        /* -8 LSB (0x7F8 -> msb=0xFF, lsb=0x00) = -1.0 C -> 22.0 C */
        assert(fabsf(Gyro_DecodeTempC(0xFFU, 0x00U) - 22.0f) < 1e-4f);
        assert(Gyro_TempCtrlStep(&tc, 25.0f, 0.01f) == (uint16_t)GYRO_TEMP_PWM_MAX);
        assert(Gyro_TempCtrlStep(&tc, 45.0f, 0.01f) == 0U);
        assert(tc.iout >= 0.0f && tc.iout <= GYRO_TEMP_IOUT_MAX);

        /* One sensor step below 50 C still uses PI. At the limit, clear any stored heat demand. */
        assert(Gyro_TempCtrlStep(&tc, -40.0f, 0.01f) == (uint16_t)GYRO_TEMP_PWM_MAX);
        assert(Gyro_TempCtrlStep(&tc, 49.875f, 0.01f) == 0U && tc.iout > 0.0f);
        const float cutoff[] = {50.0f, 50.125f, 85.0f, -40.125f, NAN, INFINITY, -INFINITY};
        for (size_t i = 0; i < sizeof(cutoff) / sizeof(cutoff[0]); ++i)
        {
            tc.iout = GYRO_TEMP_IOUT_MAX;
            assert(Gyro_TempCtrlStep(&tc, cutoff[i], 0.01f) == 0U);
            assert(tc.iout == 0.0f);
            assert(Gyro_TempCtrlStep(&tc, 40.0f, 0.01f) == 0U);
        }
        assert(Gyro_TempCtrlStep(&tc, 39.0f, 0.01f) > 0U);
    }

    /* 7d. 6-axis Quaternion INS: 3-axis bias, tilted-board gravity-aligned yaw rate & accel shock gating */
    {
        QuaternionInsState ins;
        QuaternionINS_Init(&ins);
        assert(isnan(QuaternionINS_PitchRad(&ins)) && isnan(QuaternionINS_RollRad(&ins)));
        const float tilt = 15.0f * (CHASSIS_CORE_PI / 180.0f);
        const float g = 9.80665f;
        const int16_t ax_raw = (int16_t)lroundf((-g * sinf(tilt)) / BMI088_ACCEL_6G_SEN);
        const int16_t ay_raw = 0;
        const int16_t az_raw = (int16_t)lroundf((g * cosf(tilt)) / BMI088_ACCEL_6G_SEN);
        uint8_t abuf[8] = {0U, 0U,
            (uint8_t)(ax_raw & 0xFF), (uint8_t)((uint16_t)ax_raw >> 8U),
            (uint8_t)(ay_raw & 0xFF), (uint8_t)((uint16_t)ay_raw >> 8U),
            (uint8_t)(az_raw & 0xFF), (uint8_t)((uint16_t)az_raw >> 8U)};
        /* Static bias: gx=+12, gy=-8, gz=+20 LSB */
        const int16_t bx = 12, by = -8, bz = 20;
        uint8_t gbuf[9] = {0U, BMI088_GYRO_CHIP_ID_VALUE, 0U,
            (uint8_t)(bx & 0xFF), (uint8_t)((uint16_t)bx >> 8U),
            (uint8_t)(by & 0xFF), (uint8_t)((uint16_t)by >> 8U),
            (uint8_t)(bz & 0xFF), (uint8_t)((uint16_t)bz >> 8U)};

        InsSample s;
        for (uint32_t t = 1U; t <= INS_BIAS_SAMPLES; ++t)
        {
            s = QuaternionINS_Update(&ins, t, 0.001f, gbuf, abuf, 40.0f);
            assert(s.ready == (t == INS_BIAS_SAMPLES));
        }
        assert(fabsf(QuaternionINS_PitchRad(&ins) - tilt) < 0.01f);
        assert(fabsf(QuaternionINS_RollRad(&ins)) < 0.01f);
        assert(fabsf(s.yaw_rate_rad_s) <= 0.001f);

        /* Rotate around Earth vertical +Z at 1.0 rad/s while pitched 15 deg:
           body gyro = [-sin(tilt), 0, cos(tilt)] * 1.0 rad/s + bias */
        const int16_t gx_rot = (int16_t)(bx + (int16_t)lroundf(-sinf(tilt) / BMI088_GYRO_500_SEN));
        const int16_t gy_rot = by;
        const int16_t gz_rot = (int16_t)(bz + (int16_t)lroundf(cosf(tilt) / BMI088_GYRO_500_SEN));
        gbuf[3] = (uint8_t)(gx_rot & 0xFF); gbuf[4] = (uint8_t)((uint16_t)gx_rot >> 8U);
        gbuf[5] = (uint8_t)(gy_rot & 0xFF); gbuf[6] = (uint8_t)((uint16_t)gy_rot >> 8U);
        gbuf[7] = (uint8_t)(gz_rot & 0xFF); gbuf[8] = (uint8_t)((uint16_t)gz_rot >> 8U);
        for (uint32_t t = INS_BIAS_SAMPLES + 1U; t <= INS_BIAS_SAMPLES + 500U; ++t)
        {
            s = QuaternionINS_Update(&ins, t, 0.001f, gbuf, abuf, 40.0f);
        }
        assert(s.ready);
        /* Gravity-projected Earth yaw rate must be ~1000 mrad/s (not cos(15 deg)*1000 = 966) */
        assert(fabsf(s.yaw_rate_rad_s - 1.0f) <= 0.005f);
        assert(fabsf(s.yaw_rad - 0.50f) < 0.01f);

        /* 2g lateral shock must be gated out and not pull roll */
        const float roll_before = QuaternionINS_RollRad(&ins);
        const int16_t shock_y = (int16_t)lroundf(20.0f / BMI088_ACCEL_6G_SEN);
        abuf[4] = (uint8_t)(shock_y & 0xFF); abuf[5] = (uint8_t)((uint16_t)shock_y >> 8U);
        gbuf[3] = (uint8_t)(bx & 0xFF); gbuf[4] = (uint8_t)((uint16_t)bx >> 8U);
        gbuf[7] = (uint8_t)(bz & 0xFF); gbuf[8] = (uint8_t)((uint16_t)bz >> 8U);
        for (uint32_t t = INS_BIAS_SAMPLES + 501U; t <= INS_BIAS_SAMPLES + 550U; ++t)
        {
            s = QuaternionINS_Update(&ins, t, 0.001f, gbuf, abuf, 40.0f);
        }
        assert(s.ready && fabsf(QuaternionINS_RollRad(&ins) - roll_before) < 0.02f);
        ins.guard.fault = true;
        assert(isnan(QuaternionINS_PitchRad(&ins)) && isnan(QuaternionINS_RollRad(&ins)));
    }

    /* 小于原启动速度的平移保持原值。 */
    assert(ChassisCore_Init(&st, chassis_calibration));
    vcmd = (ChassisVelocityCmd){.mode = CHASSIS_MODE_ENABLE, .vy_mmps = 3};
    ChassisCore_ApplyVelocity(&st, &vcmd, 0U);
    ChassisCore_Tick1kHz(&st, 1U, NULL, true, 1200.0f);
    expect_applied(&st, 0, 3, 0);
}

int main(void)
{
    test_golden_roundtrip();
    test_half_sticky_and_crc_resync();
    test_kinematics_odometry_and_watchdog();
    test_watchdog_before_receive();
    test_calibrated_wheel_geometry();
    test_hand_turn_geometry();
    test_realtime_yaw_feedback();
    test_spin_feedback_direction();
    test_yaw_reduction_caps();
    test_yaw_timing_and_desaturation();
    test_missing_feedback_stops_odometry();
    test_yaw_wrap_and_gripper_lifecycle();
    test_gripper_retry();
    test_estop_watchdog_gripper_interlock();
    test_saturation_rejected_busy_and_battery_u16();
    test_hardening_guards();
    test_precision_and_safety_hardening();
    printf("test_stm32_c99_protocol PASSED\n");
    return 0;
}
