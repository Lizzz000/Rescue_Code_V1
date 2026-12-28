/* 合成 SPI 帧验证，使用与实车相同的解算和里程计代码。 */
#include "BMI088reg.h"
#include "chassis_core.h"
#include "quaternion_ins.h"
#include "heading_eskf.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void put_i16(uint8_t *data, int16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)((uint16_t)value >> 8);
}

static InsSample sample(QuaternionInsState *s, uint32_t ms, int16_t z, float gravity)
{
    uint8_t g[9] = {0, BMI088_GYRO_CHIP_ID_VALUE};
    uint8_t a[8] = {0};
    put_i16(g + 7, z);
    put_i16(a + 6, (int16_t)lroundf(gravity / BMI088_ACCEL_6G_SEN));
    return QuaternionINS_Update(s, ms, 0.001f, g, a, 25.0f);
}

static void calibration(void)
{
    QuaternionInsState s;
    QuaternionINS_Init(&s);
    uint32_t t = 0;
    for (unsigned i = 0; i < INS_BIAS_SAMPLES; ++i)
    {
        /* 66 LSB ≈ 1.007°/s，原来的单点阈值会放行。 */
        assert(!sample(&s, ++t, 66, 9.81f).ready);
    }
    assert(!s.converged && s.calibration.count == 0);
    assert(!sample(&s, ++t, 0, 0).ready);
    assert(!sample(&s, ++t, 0, 9.5f).ready);
    assert(!sample(&s, ++t, 0, 10.1f).ready);
    assert(s.calibration.count == 0);
    assert(!sample(&s, ++t, -95, 9.81f).ready);
    assert(!sample(&s, ++t, 95, 9.81f).ready);
    assert(s.calibration.count == 0);
    assert(!sample(&s, ++t, 1, 9.81f).ready);
    t += INS_STALE_MS;
    assert(!sample(&s, t, 1, 9.81f).ready && s.calibration.count == 0);
    uint8_t g[9] = {0, BMI088_GYRO_CHIP_ID_VALUE};
    assert(!QuaternionINS_Update(&s, ++t, 0.001f, g, NULL, 25).ready);
    assert(s.calibration.count == 0);
    for (unsigned i = 1; i <= INS_BIAS_SAMPLES; ++i)
    {
        assert(sample(&s, ++t, 12, 9.81f).ready == (i == INS_BIAS_SAMPLES));
    }
    assert(s.bias_lsb[2] == 12.0f);
    const InsSample stopped = sample(&s, ++t, 12, 9.81f);
    assert(stopped.ready && stopped.yaw_rate_rad_s == 0.0f);
    assert(!sample(&s, ++t, 32000, 9.81f).ready);
    assert(!QuaternionINS_Update(&s, ++t, NAN, g, NULL, 25).ready);
    assert(!QuaternionINS_Update(&s, ++t, 0.005f, g, NULL, 25).ready);
    assert(!QuaternionINS_Update(&s, ++t, 0.001f, NULL, NULL, 25).ready);
    t += 20;
    assert(!sample(&s, t, 12, 9.81f).ready);
    const InsSample restored = sample(&s, ++t, 12, 9.81f);
    assert(restored.ready && restored.yaw_rad == stopped.yaw_rad);
}

static void slow_rotation(void)
{
    QuaternionInsState ins;
    QuaternionINS_Init(&ins);
    ChassisCoreState st = {0};
    HeadingEskf f = {0};
    uint32_t t = UINT32_MAX - 600U;
    for (unsigned i = 0; i < INS_BIAS_SAMPLES; ++i) {sample(&ins, ++t, 0, 9.81f);}
    assert(ins.converged);
    for (unsigned i = 0; i < 10000U; ++i)
    {
        const InsSample s = sample(&ins, ++t, 1, 9.81f);
        assert(s.ready && !s.predicted);
        assert(HeadingEskf_Update(&f, &s, WHEELS_UNCERTAIN));
        ChassisCore_TickWithHeading(&st, t, NULL, true, s.yaw_rate_rad_s * 1000, &f.yaw_rad);
    }
    assert(fabsf(st.yaw_rad - 10.0f * BMI088_GYRO_500_SEN) < 2e-6f);
    assert(st.gyro_z_mradps > 0.26f && st.gyro_z_mradps < 0.27f);
    ChassisTelemetryFrame tlm;
    ChassisCore_RefreshTelemetry(&st, t, &tlm);
    assert(tlm.yaw_mrad == 3 && tlm.gyro_z_mradps == 0);
    printf("1 LSB for 10 s: %.6f rad, v2 yaw=%d mrad\n", st.yaw_rad, tlm.yaw_mrad);
}

static void yaw_guard(void)
{
    InsYawGuard guard = {.yaw_rad = CHASSIS_CORE_PI - 0.001f};
    InsSample s = {.yaw_rad = -CHASSIS_CORE_PI + 0.001f, .yaw_rate_rad_s = 2.0f};
    assert(InsYawGuard_Update(&guard, &s, 0.001f) && !s.predicted);
    s.yaw_rad = 0.4f;
    assert(InsYawGuard_Update(&guard, &s, 0.001f) && s.predicted);
    assert(fabsf(s.yaw_rad + CHASSIS_CORE_PI - 0.003f) < 1e-6f);
    s.yaw_rad += 0.002f;
    assert(InsYawGuard_Update(&guard, &s, 0.001f) && !s.predicted);
    assert(!InsYawGuard_Update(&guard, &s, NAN));
    s.yaw_rate_rad_s = INFINITY;
    assert(!InsYawGuard_Update(&guard, &s, 0.001f));
    s.yaw_rate_rad_s = 0;
    s.yaw_rad = NAN;
    assert(!InsYawGuard_Update(&guard, &s, 0.001f));
    for (unsigned i = 1; i <= INS_STALE_MS; ++i)
    {
        s.yaw_rad = 0.0f;
        assert(InsYawGuard_Update(&guard, &s, 0.001f) == (i < INS_STALE_MS));
    }
    s.yaw_rad = guard.yaw_rad;
    assert(guard.fault && !InsYawGuard_Update(&guard, &s, 0.001f));
}

static void check_covariance(const HeadingEskf *f)
{
    assert(f->p_yy > 0.0f && f->p_bb > 0.0f);
    assert((double)f->p_yb * f->p_yb <= (double)f->p_yy * f->p_bb);
    assert(fabsf(f->yaw_rad) <= CHASSIS_CORE_PI);
    assert(fabsf(f->bias_rad_s) <= INS_BIAS_LIMIT_RAD_S);
}

static void eskf_drift(void)
{
    HeadingEskf f = {0};
    const float bias = 0.004f;
    InsSample s = {.ready = true, .time_us = UINT32_MAX - 450000U, .yaw_rate_rad_s = bias};
    /* 静止 60 s，每 10 ms 收到一组三轮回包。跨越微秒时钟回绕。 */
    for (unsigned i = 0; i <= 60000; ++i)
    {
        s.time_us += 1000U;
        s.yaw_rad = i * 0.001f * bias;
        assert(HeadingEskf_Update(&f, &s, i % 10 ? WHEELS_WAITING : WHEELS_STOPPED));
        check_covariance(&f);
    }
    printf("60 s stationary: INS=%.6f rad ESKF=%.6f rad bias=%.6f rad/s\n",
           s.yaw_rad, f.yaw_rad, f.bias_rad_s);
    assert(fabsf(f.bias_rad_s - bias) < 0.0001f);
    assert(fabsf(f.yaw_rad) < 0.006f);
    const float start = f.yaw_rad;
    const float saved_bias = f.bias_rad_s;
    const float base = s.yaw_rad;
    /* 保持已学偏置，正反转多圈。打滑及回包缺失时不学习轮速误差。 */
    for (unsigned i = 1; i <= 40000; ++i)
    {
        s.time_us += 1000U;
        s.yaw_rate_rad_s = (i <= 20000 ? 2.0f : -2.0f) + bias;
        const float turn = (i <= 20000 ? i : 40000 - i) * 0.002f;
        s.yaw_rad = ChassisCore_WrapAngle(base + turn + i * 0.001f * bias);
        assert(HeadingEskf_Update(&f, &s, WHEELS_UNCERTAIN));
        assert(fabsf(ChassisCore_WrapAngle(f.yaw_rad - start - turn)) < 0.005f);
        assert(f.bias_rad_s == saved_bias);
        check_covariance(&f);
    }
}

static void eskf_repeated_snapshot(void)
{
    HeadingEskf f = {0};
    InsSample s = {.ready = true, .yaw_rate_rad_s = 0.004f};
    assert(HeadingEskf_Update(&f, &s, WHEELS_WAITING));
    /* 100 Hz 三轮回包，第 401 ms 的回包在主循环重读同一 EXTI 快照时才到。 */
    for (unsigned ms = 1; ms <= 411; ++ms)
    {
        s.time_us = ms * 1000U;
        s.yaw_rad = ms * 0.000004f;
        const bool fresh = ms % 10 == 1 && ms != 401;
        assert(HeadingEskf_Update(&f, &s, fresh ? WHEELS_STOPPED : WHEELS_WAITING));
        if (ms == 401)
        {
            const HeadingEskf before = f;
            assert(before.average_us >= 100000U && before.bias_rad_s == 0.0f);
            assert(HeadingEskf_Update(&f, &s, WHEELS_STOPPED));
            assert(f.quiet_us == before.quiet_us && f.average_us == before.average_us);
            assert(f.angle_sum_rad == before.angle_sum_rad && f.bias_rad_s == before.bias_rad_s);
            assert(f.stop_mean_square == before.stop_mean_square);
        }
    }
    /* 同一快照不应提前融合；下一组回包应能完成本轮均值更新。 */
    assert(f.bias_rad_s > 0.0f && f.average_us == 0U);
    const uint32_t last_stop = f.last_stop_us;
    for (unsigned i = 0; i < 3; ++i)
    {
        s.time_us += 1000U;
        s.predicted = i == 0;
        s.yaw_rate_rad_s = i == 1 ? -2.0f * INS_BIAS_LIMIT_RAD_S : INS_BIAS_LIMIT_RAD_S;
        assert(HeadingEskf_Update(&f, &s, WHEELS_WAITING));
        assert(HeadingEskf_Update(&f, &s, WHEELS_STOPPED));
        assert(f.last_stop_us == (i == 2 ? s.time_us : last_stop));
    }
}

static void eskf_wheel_noise(void)
{
    HeadingEskf f = {0};
    InsSample s = {.ready = true};
    /* 100 Hz 回包、1 kHz IMU，孤立峰值落在实测静止噪声范围内。
     * 每 100 ms 的有符号均值为 +0.001 rad/s，不能裁掉单侧样本。 */
    for (unsigned ms = 0; ms <= 6000; ++ms)
    {
        const unsigned phase = ms % 100U;
        const float noise = phase == 21 ? 0.015f : phase == 72 ? -0.015f : 0.0f;
        s.time_us = ms * 1000U;
        s.yaw_rate_rad_s = 0.001f + noise;
        s.yaw_rad += s.yaw_rate_rad_s * 0.001f;
        assert(HeadingEskf_Update(&f, &s, ms % 10 ? WHEELS_WAITING : WHEELS_STOPPED));
        check_covariance(&f);
    }
    assert(fabsf(f.bias_rad_s - 0.001f) < 0.00005f);
    assert(fabsf(f.yaw_rad) < 0.001f);

    /* 先在已经完成预热的融合窗注入振动，再在预热阶段持续慢转。
     * 两者均低于单点门限，前者有符号均值很小，仍必须拒绝。 */
    const float saved = f.bias_rad_s;
    for (unsigned ms = 1; ms <= 1200; ++ms)
    {
        s.time_us += 1000U;
        s.yaw_rate_rad_s = ms <= 200 && (ms % 2) ? -0.012f : 0.014f;
        s.yaw_rad += s.yaw_rate_rad_s * 0.001f;
        assert(HeadingEskf_Update(&f, &s, ms % 10 ? WHEELS_WAITING : WHEELS_STOPPED));
        assert(f.bias_rad_s == saved);
        if (ms == 10) {assert(f.quiet_us < 10000U && !f.average_us);}
    }
    assert(f.quiet_us < 300000U && !f.average_us);
    s.time_us += 1000U;
    s.yaw_rate_rad_s = 0.020f;
    assert(HeadingEskf_Update(&f, &s, WHEELS_STOPPED));
    assert(!f.quiet_us && !f.average_us && f.stop_mean_square == 0.0f);

    /* 尖峰总与 100 Hz 新回包重合时不提交被污染的均值，也不无限累加。
     * 清除尖峰后应重新学习，不影响同一时刻的重复读。 */
    for (unsigned ms = 1; ms <= 1500; ++ms)
    {
        const bool fresh = ms % 10U == 0U;
        s.time_us += 1000U;
        s.yaw_rate_rad_s = (fresh && ms <= 1000) ? 0.016f : -0.001f;
        s.yaw_rad += s.yaw_rate_rad_s * 0.001f;
        const bool duplicate = ms == 400;
        assert(HeadingEskf_Update(&f, &s, fresh && !duplicate ? WHEELS_STOPPED : WHEELS_WAITING));
        if (duplicate)
        {
            assert(HeadingEskf_Update(&f, &s, WHEELS_STOPPED));
            assert(f.last_stop_us == s.time_us);
        }
        if (ms == 410) {assert(f.average_us >= 100000U);}
        assert(f.average_us <= 130000U);
        if (ms <= 1000) {assert(f.bias_rad_s == saved);}
    }
    assert(f.bias_rad_s < saved);
}

static void eskf_gates(void)
{
    HeadingEskf f = {0};
    InsSample s = {.ready = true, .yaw_rate_rad_s = 0.004f};
    assert(HeadingEskf_Update(&f, &s, WHEELS_STOPPED));
    /* 无连续新回包、运动指令、预测替代帧都不能触发静止校正。 */
    for (unsigned i = 1; i <= 3000; ++i)
    {
        s.time_us += 1000U;
        s.yaw_rad = i * 0.000004f;
        s.predicted = i % 100U == 0U;
        assert(HeadingEskf_Update(&f, &s, i < 1000 ? WHEELS_WAITING :
            (i < 2000 ? WHEELS_UNCERTAIN : WHEELS_STOPPED)));
        assert(f.bias_rad_s == 0.0f);
        const float angle = f.yaw_rad, variance = f.p_yy;
        assert(HeadingEskf_Update(&f, &s, WHEELS_STOPPED));
        assert(f.yaw_rad == angle && f.p_yy == variance);
    }
    const float saved = f.yaw_rad;
    assert(!HeadingEskf_Update(&f, NULL, WHEELS_UNCERTAIN));
    s.time_us += 300000U;
    s.yaw_rad = 1.0f;
    assert(!HeadingEskf_Update(&f, &s, WHEELS_WAITING)); /* 预测帧不作基准 */
    s.predicted = false;
    assert(HeadingEskf_Update(&f, &s, WHEELS_WAITING));
    assert(f.yaw_rad == saved);
    s.time_us += 20000U;
    assert(!HeadingEskf_Update(&f, &s, WHEELS_WAITING));
    assert(f.yaw_rad == saved);
    s.time_us += 1000U;
    assert(HeadingEskf_Update(&f, &s, WHEELS_WAITING));
    s.yaw_rate_rad_s = NAN;
    assert(!HeadingEskf_Update(&f, &s, WHEELS_STOPPED));
    s.yaw_rate_rad_s = 0.0f;
    assert(HeadingEskf_Update(&f, &s, WHEELS_WAITING));

    HeadingEskf bad[] = {f, f, f};
    bad[0].p_yb = 1.0f; /* 非半正定 */
    bad[1].p_yy = -1.0f;
    bad[2].p_bb = NAN;
    for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; ++i)
    {
        s.time_us = f.last_us + 1000U;
        assert(!HeadingEskf_Update(&bad[i], &s, WHEELS_WAITING) && bad[i].fault);
        /* 即使协方差已恢复正常，内部数值故障也必须保持锁存。 */
        bad[i].p_yy = f.p_yy;
        bad[i].p_yb = f.p_yb;
        bad[i].p_bb = f.p_bb;
        s.time_us += 1000U;
        assert(!HeadingEskf_Update(&bad[i], &s, WHEELS_STOPPED) && bad[i].fault);
    }
}

static void eskf_yaw_observation(void)
{
    HeadingEskf f = {0};
    InsSample s = {.ready = true};
    assert(HeadingEskf_Update(&f, &s, WHEELS_WAITING));
    for (unsigned i = 1; i <= 10; ++i)
    {
        s.time_us += 1000U;
        s.predicted = i == 10;
        s.yaw_rad = 0.01f;
        assert(HeadingEskf_Update(&f, &s, WHEELS_WAITING));
    }
    assert(f.yaw_rad == 0.0f); /* 预测帧不能作为航向观测 */
    s.time_us += 1000U;
    s.predicted = false;
    assert(HeadingEskf_Update(&f, &s, WHEELS_WAITING));
    assert(f.yaw_rad > 0.004f && f.yaw_rad < 0.006f);
    assert(f.bias_rad_s == 0.0f);
}

static void eskf_yaw_jump_recovery(void)
{
    HeadingEskf f = {0};
    InsSample s = {.ready = true, .yaw_rate_rad_s = 0.004f};
    /* 先完成一次静止零偏更新，在下一次均值窗口中注入一次异常观测。 */
    for (unsigned ms = 0; ms < 500; ++ms)
    {
        s.time_us = ms * 1000U;
        s.yaw_rad = 0.5f + ms * 0.000004f;
        assert(HeadingEskf_Update(&f, &s, ms % 10 == 1 ? WHEELS_STOPPED : WHEELS_WAITING));
    }
    assert(f.tracking && f.bias_rad_s > 0.0f && f.quiet_us && f.average_us);
    assert(f.angle_sum_rad > 0.0f && f.stop_mean_square > 0.0f);
    const float yaw = f.yaw_rad, bias = f.bias_rad_s;
    s.time_us += 1000U;
    s.yaw_rate_rad_s = bias; /* 净角速度为零，异常前后的航向应相同。 */
    s.yaw_rad += 0.1f; /* 约 5.73°，恰逢 10 ms 观测时刻 */
    HeadingEskf corrupt = f;
    corrupt.p_bb = NAN; /* 异常观测不能掩盖同一拍的协方差损坏。 */
    assert(!HeadingEskf_Update(&corrupt, &s, WHEELS_STOPPED) && corrupt.fault);
    assert(!HeadingEskf_Update(&f, &s, WHEELS_STOPPED));
    assert(!f.fault && !f.tracking && f.initialized);
    assert(!f.quiet_us && !f.average_us && f.angle_sum_rad == 0.0f && f.stop_mean_square == 0.0f);
    assert(f.yaw_rad == yaw && f.bias_rad_s == bias);
    assert(!HeadingEskf_Update(&f, &s, WHEELS_WAITING)); /* 重读同一异常快照 */
    assert(!f.tracking && !f.fault && f.yaw_rad == yaw);

    s.time_us += 1000U;
    s.yaw_rad = yaw - 0.03f;
    s.predicted = true;
    assert(!HeadingEskf_Update(&f, &s, WHEELS_STOPPED));
    assert(!f.tracking && !f.fault && f.yaw_rad == yaw);
    s.time_us += 1000U;
    s.predicted = false;
    assert(HeadingEskf_Update(&f, &s, WHEELS_STOPPED));
    assert(f.tracking && !f.fault && f.yaw_rad == yaw && f.bias_rad_s == bias);
    assert(fabsf(f.ins_offset_rad + 0.03f) < 1e-6f);

    /* 新基准下的小正残差必须在下一次航向观测中得到融合。 */
    s.yaw_rad += 0.01f;
    for (unsigned i = 0; i < 10; ++i)
    {
        s.time_us += 1000U;
        assert(HeadingEskf_Update(&f, &s, WHEELS_WAITING));
    }
    assert(f.last_observation_us == s.time_us && f.yaw_rad > yaw && f.yaw_rad < yaw + 0.01f);
    check_covariance(&f);
}

static void ins_without_wheel_feedback(void)
{
    QuaternionInsState ins;
    QuaternionINS_Init(&ins);
    HeadingEskf f = {0};
    uint32_t t = 0;
    for (unsigned i = 0; i < INS_BIAS_SAMPLES; ++i) {sample(&ins, ++t, 0, 9.81f);}
    /* IMU 自身通过静止检测也不能替代三轮反馈。慢转必须保留。 */
    unsigned windows = 0;
    for (unsigned i = 0; i < 6000; ++i)
    {
        const int noise = i % 50 < 2 ? 48 : 14;
        InsSample s = sample(&ins, ++t, 4 + (i % 2 ? noise : -noise), 9.81f);
        if (s.still_valid && s.still_end_us == s.time_us)
        {
            ++windows;
            assert(fabsf(s.still_rate_rad_s - 4 * BMI088_GYRO_500_SEN) < 0.00002f);
        }
        assert(HeadingEskf_Update(&f, &s, WHEELS_UNCERTAIN));
        assert(f.bias_rad_s == 0.0f);
        check_covariance(&f);
    }
    assert(windows == 12);
    assert(fabsf(f.yaw_rad - 6.0f * 4 * BMI088_GYRO_500_SEN) < 0.00002f);
    const float yaw = f.yaw_rad;
    for (unsigned i = 0; i < 3000; ++i)
    {
        InsSample s = sample(&ins, ++t, 24, 9.81f);
        assert(HeadingEskf_Update(&f, &s, WHEELS_UNCERTAIN));
    }
    assert(f.bias_rad_s == 0.0f && f.yaw_rad - yaw > 0.015f);
    uint8_t g[9] = {0, BMI088_GYRO_CHIP_ID_VALUE}, a[8] = {0};
    put_i16(a + 6, (int16_t)lroundf(9.81f / BMI088_ACCEL_6G_SEN));
    for (unsigned i = 0; i < 3000; ++i)
    {
        put_i16(g + 3, i < 1000 ? (i % 2 ? 50 : -50) : 0);
        put_i16(a + 2, i >= 1000 && i < 2000 && i % 100 < 50 ? 500 : 0);
        InsSample s = QuaternionINS_Update(&ins, ++t, 0.001f, g, a, i < 2000 ? 25 : NAN);
        assert(s.ready && !s.still_valid);
    }
}

static void eskf_wheel_interruption(void)
{
    HeadingEskf f = {0};
    InsSample s = {.ready = true, .yaw_rate_rad_s = 0.002f};
    /* 第一次即将融合时三轮失联，恢复后须重新完成 300 + 100 ms。 */
    for (unsigned i = 0; i <= 800; ++i)
    {
        s.time_us = i * 1000U;
        s.yaw_rad = i * 0.000002f;
        assert(HeadingEskf_Update(&f, &s, i == 400 ? WHEELS_UNCERTAIN : WHEELS_STOPPED));
        if (i < 800) {assert(f.bias_rad_s == 0.0f);}
    }
    const float bias = f.bias_rad_s;
    assert(bias > 0.0f);
    for (unsigned i = 0; i < 1000; ++i)
    {
        s.temp_c = 25.0f + 0.01f * i;
        s.time_us += 1000;
        s.yaw_rad += 0.000002f;
        assert(HeadingEskf_Update(&f, &s, WHEELS_UNCERTAIN));
        assert(f.bias_rad_s == bias);
    }
}

int main(void)
{
    ins_without_wheel_feedback();
    eskf_wheel_interruption();
    calibration();
    slow_rotation();
    yaw_guard();
    eskf_drift();
    eskf_repeated_snapshot();
    eskf_wheel_noise();
    eskf_gates();
    eskf_yaw_observation();
    eskf_yaw_jump_recovery();
    puts("test_heading PASSED");
    return 0;
}
