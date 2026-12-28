/* 纯主机回归。期望值取自各轮独立构造的位置轨迹和车体圆弧的解析解。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "chassis_calibration.h"
#include "chassis_core.h"
#include "wheel_encoder.h"

static EncoderSample sample(uint32_t ms, uint16_t position)
{
    return (EncoderSample){ms, position, 12.5f, 40.0f};
}

static void check_step(EncoderTracker *tracker, const EncoderSample in[3], uint32_t now,
                       bool valid, uint32_t elapsed, double a, double b, double c)
{
    const double counts[3] = {a, b, c};
    EncoderStep step = {99U, {1.0f, 2.0f, 3.0f}};
    assert(WheelEncoder_Update(tracker, in, now, &step) == valid);
    assert(step.elapsed_ms == elapsed);
    for (unsigned i = 0; i < 3; ++i) {
        if (counts[i] == 0.0) {
            assert(step.delta_rad[i] == 0.0f);
        } else {
            const double angle = counts[i] * (2.0 * in[i].pmax_rad / 65535.0);
            assert(fabs(step.delta_rad[i] - angle) < 1e-7);
        }
    }
}

static void test_staggered_feedback(void)
{
    EncoderTracker tracker = {0};
    EncoderSample in[3] = {sample(100, 100), sample(102, 202), sample(104, 300)};
    check_step(&tracker, in, 104, false, 0, 0, 0, 0);
    /* 起点是 104 ms。第三轮尚未更新，不得积分第一、二轮提前覆盖的行程。 */
    in[0] = sample(106, 112);
    in[1] = sample(105, 196);
    check_step(&tracker, in, 106, true, 0, 0, 0, 0);
    in[0] = sample(108, 120);
    in[2] = sample(108, 312);
    check_step(&tracker, in, 108, true, 1, 2, -2, 3);
    check_step(&tracker, in, 108, true, 0, 0, 0, 0);

    /* 105→108 ms 第一轮先前进 2 码再前进 8 码。之后的反转不能改写这段。 */
    in[0] = sample(110, 116);
    in[1] = sample(109, 204);
    check_step(&tracker, in, 110, true, 3, 10, 6, 9);
    in[1] = sample(111, 210);
    in[2] = sample(111, 309);
    check_step(&tracker, in, 111, true, 2, -4, 5, -2);
    check_step(&tracker, in, 112, true, 0, 0, 0, 0);
    in[0] = sample(112, 113);
    check_step(&tracker, in, 112, true, 1, -1.5, 3, -1);
}

static void test_position_and_tick_wrap(void)
{
    assert(WheelEncoder_Difference(0, 65535) == 0);
    assert(WheelEncoder_Difference(1, 65534) == 2);
    assert(WheelEncoder_Difference(65534, 1) == -2);
    assert(WheelEncoder_Difference(32767, 0) == 32767);
    assert(WheelEncoder_Difference(32768, 0) == -32767);
    EncoderTracker tracker = {0};
    const uint32_t start = UINT32_MAX - 1U;
    EncoderSample in[3] = {sample(start, 65534), sample(start, 1), sample(start, 65535)};
    in[1].pmax_rad = 25.0f;
    check_step(&tracker, in, start, false, 0, 0, 0, 0);
    /* 65535 与 0 相隔整周期。65534→1 仅跨两个间距，公共时刻落在中间。 */
    in[0] = sample(0, 1);
    in[1] = (EncoderSample){0, 65534, 25.0f, 40.0f};
    in[2] = sample(UINT32_MAX, 0);
    check_step(&tracker, in, 0, true, 1, 1, -1, 0);
    in[2] = sample(0, 65535);
    check_step(&tracker, in, 1, true, 1, 1, -1, 0);
    in[0] = sample(1, 65534);
    in[1] = (EncoderSample){1, 1, 25.0f, 40.0f};
    in[2] = sample(1, 0);
    check_step(&tracker, in, 2, true, 1, -2, 2, 0);
}

static void test_same_stamp_new_position(void)
{
    EncoderTracker tracker = {0};
    EncoderSample in[3];
    for (unsigned i = 0; i < 3; ++i) {in[i] = sample(100, 1000);}
    check_step(&tracker, in, 100, false, 0, 0, 0, 0);
    for (unsigned i = 0; i < 3; ++i) {in[i] = sample(102, 1004);}
    check_step(&tracker, in, 102, true, 2, 4, 4, 4);
    /* 同毫秒的第二帧不能改写已消费的起点。下一步仍从 1004 算起，合计 12 码。 */
    for (unsigned i = 0; i < 3; ++i) {in[i] = sample(102, 1008);}
    check_step(&tracker, in, 103, true, 0, 0, 0, 0);
    for (unsigned i = 0; i < 3; ++i) {in[i] = sample(104, 1012);}
    check_step(&tracker, in, 104, true, 2, 8, 8, 8);
}

static void test_discontinuity(void)
{
    EncoderTracker tracker = {0};
    EncoderSample in[3] = {sample(10, 100), sample(10, 200), sample(10, 300)};
    in[0].vmax_rad_s = 280.0f;
    in[1].vmax_rad_s = 6.0f;
    check_step(&tracker, in, 10, false, 0, 0, 0, 0);
    /* 1 ms 加 1 ms 时间量化和两个码的余量。按 40 rad/s 封顶为 211 码，
     * 读回更低的 6 rad/s 时只能接受 33 码。 */
    in[0] = (EncoderSample){11, 311, 12.5f, 280.0f};
    in[1] = (EncoderSample){11, 233, 12.5f, 6.0f};
    in[2] = sample(11, 299);
    check_step(&tracker, in, 11, true, 1, 211, 33, -1);
    in[0] = (EncoderSample){12, 523, 12.5f, 280.0f};
    in[1] = (EncoderSample){12, 215, 12.5f, 6.0f};
    in[2] = sample(12, 295);
    check_step(&tracker, in, 12, false, 0, 0, 0, 0);
    /* 一轮跳码时整组重建，另两轮也不能补算被舍弃的位移。 */
    in[0] = sample(13, 522);
    in[1] = sample(13, 216);
    in[2] = sample(13, 297);
    check_step(&tracker, in, 13, true, 1, -1, 1, 2);
    check_step(&tracker, in, 43, true, 0, 0, 0, 0);
    check_step(&tracker, in, 44, false, 0, 0, 0, 0);
    for (unsigned i = 0; i < 3; ++i) {in[i] = sample(45, 1000);}
    check_step(&tracker, in, 45, false, 0, 0, 0, 0);
    for (unsigned i = 0; i < 3; ++i) {in[i] = sample(75, 1010);}
    check_step(&tracker, in, 75, true, 30, 10, 10, 10);
    /* 当前反馈虽新，但与上组间隔超过 30 ms。 */
    for (unsigned i = 0; i < 3; ++i) {in[i] = sample(106, 1020);}
    check_step(&tracker, in, 106, false, 0, 0, 0, 0);
    for (unsigned i = 0; i < 3; ++i) {in[i] = sample(107, 1017);}
    check_step(&tracker, in, 107, true, 1, -3, -3, -3);
    in[2].pmax_rad = NAN;
    check_step(&tracker, in, 108, false, 0, 0, 0, 0);
    for (unsigned i = 0; i < 3; ++i) {in[i] = sample(108, 1017);}
    in[1].vmax_rad_s = 6.0f;
    check_step(&tracker, in, 108, false, 0, 0, 0, 0);

    for (unsigned i = 0; i < 3; ++i) {in[i] = sample(109, 1017);}
    in[1] = (EncoderSample){109, 1051, 12.5f, 6.0f};
    check_step(&tracker, in, 109, false, 0, 0, 0, 0);
}

static void test_encoder_odometry(void)
{
    ChassisCoreState core;
    assert(ChassisCore_Init(&core, chassis_calibration));
    const float stopped[3] = {0};
    const float forward[3] = {0, 86.60254f, -86.60254f};
    const float yaw = 0.0f;
    const ChassisEncoderStep waiting = {0};
    /* 速度可用于遥测，但在等待新位置组时不能让里程增长。 */
    ChassisCore_TickWithEncoder(&core, UINT32_MAX, forward, true, 0, &yaw, &waiting);
    ChassisCore_TickWithEncoder(&core, 0, forward, true, 0, &yaw, &waiting);
    assert(fabsf(core.meas_vx_mmps - 100.0f) < 0.0001f);
    assert(core.x_mm == 0.0f && core.y_mm == 0.0f);

    EncoderTracker tracker = {0};
    EncoderSample in[3] = {sample(0, 2000), sample(0, 3000), sample(0, 4000)};
    EncoderStep step;
    assert(!WheelEncoder_Update(&tracker, in, 0, &step));
    in[0] = sample(2, 2060);
    in[1] = sample(2, 2970);
    in[2] = sample(2, 3970);
    assert(WheelEncoder_Update(&tracker, in, 2, &step));
    ChassisEncoderStep travel = {0};
    for (unsigned i = 0; i < 3; ++i) {
        travel.wheel_mm[i] = -35.0f * step.delta_rad[i];
    }
    /* 电机方向取反后几何轮位移比为 -2:1:1，速度反馈为零也应沿 +Y 移动。 */
    ChassisCore_TickWithEncoder(&core, 2, stopped, true, 0, &yaw, &travel);
    const double expected_y = 60.0 * 25.0 / 65535.0 * 35.0;
    assert(core.meas_vx_mmps == 0 && core.meas_vy_mmps == 0 && core.meas_wz_mradps == 0);
    assert(fabsf(core.x_mm) < 1e-6f && fabs(core.y_mm - expected_y) < 1e-6);
    ChassisCore_TickWithEncoder(&core, 2, stopped, true, 0, &yaw, &travel);
    ChassisCore_TickWithEncoder(&core, 3, forward, false, 0, NULL, &travel);
    ChassisCore_TickWithEncoder(&core, 4, NULL, true, 0, &yaw, &travel);
    assert(fabs(core.y_mm - expected_y) < 1e-6);
}

static void test_arc_across_pi(void)
{
    const float spin[3] = {50.2f, 50.2f, 50.2f};
    for (int sign = -1; sign <= 1; sign += 2) {
        ChassisCoreState core;
        assert(ChassisCore_Init(&core, chassis_calibration));
        /* 公共区间内沿车头行进 10 mm，航向从 ±150° 越过 ±π 至 ∓120°。
         * 最新 IMU 时刻已越过区间终点，不能用最新航向旋转整段位移。 */
        const float yaw = -sign * 2.0f;
        const ChassisEncoderStep arc = {
            {0.0f, 8.660254f, -8.660254f},
            sign * CHASSIS_CORE_PI * (5.0f / 6.0f), -sign * CHASSIS_CORE_PI * (2.0f / 3.0f)
        };
        ChassisCore_TickWithEncoder(&core, 25, spin, true, 0, &yaw, &arc);
        const double radius = 10.0 / (acos(-1.0) / 2.0);
        assert(fabs(core.x_mm + radius * (sqrt(3.0) + 1.0) / 2.0) < 1e-5);
        assert(fabs(core.y_mm + sign * radius * (sqrt(3.0) - 1.0) / 2.0) < 1e-5);
        assert(core.yaw_rad == yaw && fabsf(core.meas_wz_mradps - 500.0f) < 0.001f);
    }
}

int main(void)
{
    test_staggered_feedback();
    test_position_and_tick_wrap();
    test_same_stamp_new_position();
    test_discontinuity();
    test_encoder_odometry();
    test_arc_across_pi();
    puts("[OK] C99 wheel encoder alignment, recovery and SE(2) odometry");
    return 0;
}
