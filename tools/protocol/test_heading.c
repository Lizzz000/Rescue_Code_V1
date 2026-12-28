/* 合成 SPI 帧验证，使用与实车相同的解算和里程计代码。 */
#include "BMI088reg.h"
#include "chassis_core.h"
#include "quaternion_ins.h"
#include <assert.h>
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
    uint32_t t = UINT32_MAX - 600U;
    for (unsigned i = 0; i < INS_BIAS_SAMPLES; ++i) {sample(&ins, ++t, 0, 9.81f);}
    assert(ins.converged);
    for (unsigned i = 0; i < 10000U; ++i)
    {
        const InsSample s = sample(&ins, ++t, 1, 9.81f);
        assert(s.ready && !s.predicted);
        ChassisCore_TickWithHeading(&st, t, NULL, true, s.yaw_rate_rad_s * 1000, &s.yaw_rad);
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

int main(void)
{
    calibration();
    slow_rotation();
    yaw_guard();
    puts("test_heading PASSED");
    return 0;
}
