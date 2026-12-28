#include "quaternion_ins.h"
#include "BMI088reg.h"

#include <math.h>
#include <string.h>

#define INS_GRAVITY_MPS2    9.80665f
#define INS_ACCEL_LPF_TAU_S 0.0085f /* 与 RoboMaster-C-Board-INS-Example INS.AccelLPF 一致 */
#define INS_KP_ACCEL        1.2f
#define INS_KI_ACCEL        0.02f
#define INS_ERR_INT_MAX     0.05f
#define INS_ACCEL_GATE_MPS2 0.8f    /* |‖a‖ - g| 超限时平滑关断加速度校正 */

static int16_t decode_le16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8U));
}

void QuaternionINS_Init(QuaternionInsState *ins)
{
    if (!ins)
    {
        return;
    }
    memset(ins, 0, sizeof(*ins));
    ins->q[0] = 1.0f;
}

float QuaternionINS_PitchRad(const QuaternionInsState *ins)
{
    if (!ins || !ins->converged || ins->guard.fault) {return NAN;}
    const float *q = ins->q;
    const float sinp = 2.0f * (q[0] * q[2] - q[3] * q[1]);
    return asinf(fmaxf(-1.0f, fminf(1.0f, sinp)));
}

float QuaternionINS_RollRad(const QuaternionInsState *ins)
{
    if (!ins || !ins->converged || ins->guard.fault) {return NAN;}
    const float *q = ins->q;
    return atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]), 1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2]));
}

static void init_attitude_from_accel(QuaternionInsState *ins, const float a[3])
{
    const float norm = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    if (!(norm > 1.0f))
    {
        return;
    }
    const float ax = a[0] / norm;
    const float ay = a[1] / norm;
    const float az = a[2] / norm;
    const float roll = atan2f(ay, az);
    const float pitch = asinf(fmaxf(-1.0f, fminf(1.0f, -ax)));
    const float cr = cosf(0.5f * roll);
    const float sr = sinf(0.5f * roll);
    const float cp = cosf(0.5f * pitch);
    const float sp = sinf(0.5f * pitch);
    ins->q[0] = cp * cr;
    ins->q[1] = cp * sr;
    ins->q[2] = sp * cr;
    ins->q[3] = -sp * sr;
}

/* 峰值、极差与均值分别排除碰撞、振动与匀速慢转。窗口失败后重新采集。 */
static bool calibrate(QuaternionInsState *ins, const int16_t raw[3], const float a[3])
{
    InsCalibration *c = &ins->calibration;
    const float norm = sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
    if (c->count == 0U)
    {
        memset(c, 0, sizeof(*c));
        c->norm_min = c->norm_max = norm;
        memcpy(c->gyro_min, raw, sizeof(c->gyro_min));
        memcpy(c->gyro_max, raw, sizeof(c->gyro_max));
    }
    if (norm < c->norm_min) {c->norm_min = norm;}
    if (norm > c->norm_max) {c->norm_max = norm;}
    if (!isfinite(norm) || fabsf(norm - INS_GRAVITY_MPS2) > INS_GRAVITY_TOL_MPS2 ||
        c->norm_max - c->norm_min > INS_GRAVITY_TOL_MPS2)
    {
        c->count = 0U;
        return false;
    }
    for (unsigned i = 0; i < 3; ++i)
    {
        if (raw[i] < c->gyro_min[i]) {c->gyro_min[i] = raw[i];}
        if (raw[i] > c->gyro_max[i]) {c->gyro_max[i] = raw[i];}
        if (raw[i] < -INS_STILL_LIMIT_LSB || raw[i] > INS_STILL_LIMIT_LSB ||
            (c->gyro_max[i] - c->gyro_min[i]) * BMI088_GYRO_500_SEN > INS_GYRO_SPAN_RAD_S)
        {
            c->count = 0U;
            return false;
        }
        c->gyro_sum[i] += raw[i];
        c->accel_sum[i] += a[i];
    }
    if (++c->count < INS_BIAS_SAMPLES) {return false;}
    for (unsigned i = 0; i < 3; ++i)
    {
        ins->bias_lsb[i] = (float)c->gyro_sum[i] / INS_BIAS_SAMPLES;
        if (fabsf(ins->bias_lsb[i] * BMI088_GYRO_500_SEN) > INS_BIAS_LIMIT_RAD_S)
        {
            c->count = 0U;
            return false;
        }
        ins->accel_lpf[i] = c->accel_sum[i] / INS_BIAS_SAMPLES;
    }
    /* 即使各拍模长稳定，窗口内重力方向变化过大也应拒绝。 */
    const float *m = ins->accel_lpf;
    if (sqrtf(m[0]*m[0] + m[1]*m[1] + m[2]*m[2]) < INS_GRAVITY_MPS2 - INS_GRAVITY_TOL_MPS2)
    {
        c->count = 0U;
        return false;
    }
    init_attitude_from_accel(ins, m);
    ins->accel_inited = true;
    ins->converged = true;
    return true;
}

static bool valid_dt(float dt_s)
{
    return isfinite(dt_s) && dt_s >= 0.0001f && dt_s * 1000.0f < INS_STALE_MS;
}

bool InsYawGuard_Update(InsYawGuard *guard, InsSample *sample, float dt_s)
{
    if (!guard || !sample) {return false;}
    sample->predicted = false;
    if (guard->fault || !valid_dt(dt_s) || !isfinite(sample->yaw_rate_rad_s) ||
        fabsf(sample->yaw_rate_rad_s) > INS_MAX_RATE_RAD_S ||
        !isfinite(sample->yaw_rad) || !isfinite(guard->yaw_rad))
    {
        return false;
    }
    /* 重力对齐时相对航向为零。按最短弧检查，允许正常穿越 ±π。 */
    const float tau = 6.28318530718f;
    const float expected = remainderf(guard->yaw_rad + dt_s * sample->yaw_rate_rad_s, tau);
    if (fabsf(remainderf(sample->yaw_rad - expected, tau)) > INS_YAW_ERROR_RAD)
    {
        guard->rejected_s += dt_s;
        if (guard->rejected_s >= INS_STALE_MS * 0.001f)
        {
            guard->fault = true;
            return false;
        }
        sample->yaw_rad = expected;
        sample->predicted = true;
    }
    else
    {
        guard->rejected_s = 0.0f;
    }
    guard->yaw_rad = sample->yaw_rad;
    return true;
}

static void discard_window(InsStillWindow *w)
{
    w->elapsed_us = 0U;
    w->valid = false;
}

/* 在 DRDY 端检查每一拍，控制环即使跳过某帧，也不能漏掉该帧的冲击。
 * 时间加权的三轴均值排除慢转，均方值排除振动。仅在完整窗口结束后发布。 */
static void still_sample(InsStillWindow *w, InsSample *out, uint32_t us,
                         const float gyro[3], const float a[3])
{
    const float dt = us * 1.0e-6f;
    if (!w->elapsed_us)
    {
        w->vertical_angle = 0.0f;
        for (unsigned i = 0; i < 3; ++i)
        {
            w->angle[i] = w->energy[i] = 0.0f;
            w->accel_min[i] = w->accel_max[i] = a[i];
        }
    }
    for (unsigned i = 0; i < 3; ++i)
    {
        if (a[i] < w->accel_min[i]) {w->accel_min[i] = a[i];}
        if (a[i] > w->accel_max[i]) {w->accel_max[i] = a[i];}
        if (fabsf(gyro[i]) > 0.035f || w->accel_max[i] - w->accel_min[i] > 0.45f)
        {
            discard_window(w);
            return;
        }
        w->angle[i] += gyro[i] * dt;
        w->energy[i] += gyro[i] * gyro[i] * dt;
    }
    w->vertical_angle += out->yaw_rate_rad_s * dt;
    w->elapsed_us += us;
    if (w->elapsed_us >= INS_STILL_US)
    {
        const float duration = w->elapsed_us * 1.0e-6f;
        w->valid = true;
        for (unsigned i = 0; i < 3; ++i)
        {
            if (fabsf(w->angle[i]) > INS_STILL_MEAN_RAD_S * duration ||
                w->energy[i] > 0.009f * 0.009f * duration) {w->valid = false;}
        }
        w->rate_rad_s = w->vertical_angle / duration;
        w->end_us = out->time_us;
        w->elapsed_us = 0U;
    }
    out->still_valid = w->valid;
    out->still_rate_rad_s = w->rate_rad_s;
    out->still_end_us = w->end_us;
}

InsSample QuaternionINS_Update(
    QuaternionInsState *ins,
    uint32_t now_ms,
    float dt_s,
    const uint8_t *gyro_burst,
    const uint8_t *accel_burst,
    float temp_c)
{
    InsSample out;
    memset(&out, 0, sizeof(out));
    out.stamp_ms = now_ms;
    out.temp_c = temp_c;

    if (!ins || !gyro_burst || gyro_burst[1] != BMI088_GYRO_CHIP_ID_VALUE)
    {
        if (ins) {ins->calibration.count = 0U; discard_window(&ins->still);}
        return out;
    }

    const uint32_t gap_ms = now_ms - ins->last_ms;
    ins->last_ms = now_ms;
    if (ins->guard.fault || !valid_dt(dt_s) ||
        (gap_ms >= INS_STALE_MS && (ins->calibration.count || ins->converged)))
    {
        discard_window(&ins->still);
        ins->calibration.count = 0U;
        return out;
    }

    const int16_t raw_g[3] = {
        decode_le16(&gyro_burst[3]),
        decode_le16(&gyro_burst[5]),
        decode_le16(&gyro_burst[7])
    };

    float accel[3] = {0.0f, 0.0f, 0.0f};
    bool has_accel = false;
    if (accel_burst)
    {
        accel[0] = (float)decode_le16(&accel_burst[2]) * BMI088_ACCEL_6G_SEN;
        accel[1] = (float)decode_le16(&accel_burst[4]) * BMI088_ACCEL_6G_SEN;
        accel[2] = (float)decode_le16(&accel_burst[6]) * BMI088_ACCEL_6G_SEN;
        has_accel = isfinite(accel[0]) && isfinite(accel[1]) && isfinite(accel[2]);
    }

    if (!ins->converged)
    {
        if (!has_accel || !isfinite(temp_c) || temp_c < -40.0f || temp_c > 85.0f)
        {
            ins->calibration.count = 0U;
            return out;
        }
        if (!calibrate(ins, raw_g, accel)) {return out;}
    }

    const float gx = (raw_g[0] - ins->bias_lsb[0]) * BMI088_GYRO_500_SEN;
    const float gy = (raw_g[1] - ins->bias_lsb[1]) * BMI088_GYRO_500_SEN;
    const float gz = (raw_g[2] - ins->bias_lsb[2]) * BMI088_GYRO_500_SEN;

    float q0 = ins->q[0], q1 = ins->q[1], q2 = ins->q[2], q3 = ins->q[3];
    /* 导航系 +Z 单位重力矢量在机体系下的投影 */
    const float vx = 2.0f * (q1 * q3 - q0 * q2);
    const float vy = 2.0f * (q0 * q1 + q2 * q3);
    const float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

    /* 机体系角速度投影到大地垂直轴，消除安装微倾或上坡引起的偏航耦合。 */
    const float earth_wz_radps = vx * gx + vy * gy + vz * gz;

    if (!isfinite(earth_wz_radps) || fabsf(earth_wz_radps) > INS_MAX_RATE_RAD_S)
    {
        discard_window(&ins->still);
        return out; /* 超量程样本不能先污染四元数 */
    }

    float cx = gx, cy = gy, cz = gz;
    bool gravity_ok = false;
    if (has_accel)
    {
        const float alpha = dt_s / (INS_ACCEL_LPF_TAU_S + dt_s);
        if (!ins->accel_inited)
        {
            ins->accel_lpf[0] = accel[0];
            ins->accel_lpf[1] = accel[1];
            ins->accel_lpf[2] = accel[2];
            ins->accel_inited = true;
        }
        else
        {
            for (unsigned i = 0U; i < 3U; ++i)
            {
                ins->accel_lpf[i] += alpha * (accel[i] - ins->accel_lpf[i]);
            }
        }
        const float anorm = sqrtf(
            ins->accel_lpf[0] * ins->accel_lpf[0] +
            ins->accel_lpf[1] * ins->accel_lpf[1] +
            ins->accel_lpf[2] * ins->accel_lpf[2]);
        const float g_dev = fabsf(anorm - INS_GRAVITY_MPS2);
        gravity_ok = g_dev <= INS_GRAVITY_TOL_MPS2;
        if (anorm > 1.0f && g_dev < INS_ACCEL_GATE_MPS2)
        {
            const float gain_scale = 1.0f - g_dev / INS_ACCEL_GATE_MPS2;
            const float ax = ins->accel_lpf[0] / anorm;
            const float ay = ins->accel_lpf[1] / anorm;
            const float az = ins->accel_lpf[2] / anorm;

            const float ex = ay * vz - az * vy;
            const float ey = az * vx - ax * vz;
            const float ez = ax * vy - ay * vx;

            const float e[3] = {ex, ey, ez};
            for (unsigned i = 0U; i < 3U; ++i)
            {
                ins->err_int[i] += INS_KI_ACCEL * gain_scale * e[i] * dt_s;
                if (ins->err_int[i] > INS_ERR_INT_MAX) {ins->err_int[i] = INS_ERR_INT_MAX;}
                else if (ins->err_int[i] < -INS_ERR_INT_MAX) {ins->err_int[i] = -INS_ERR_INT_MAX;}
            }
            cx += INS_KP_ACCEL * gain_scale * ex + ins->err_int[0];
            cy += INS_KP_ACCEL * gain_scale * ey + ins->err_int[1];
            cz += INS_KP_ACCEL * gain_scale * ez + ins->err_int[2];
        }
    }

    const float half_dt = 0.5f * dt_s;
    const float dq0 = (-q1 * cx - q2 * cy - q3 * cz) * half_dt;
    const float dq1 = (q0 * cx + q2 * cz - q3 * cy) * half_dt;
    const float dq2 = (q0 * cy - q1 * cz + q3 * cx) * half_dt;
    const float dq3 = (q0 * cz + q1 * cy - q2 * cx) * half_dt;
    q0 += dq0;
    q1 += dq1;
    q2 += dq2;
    q3 += dq3;

    const float qnorm = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    if (isfinite(qnorm) && qnorm > 1.0e-6f)
    {
        const float inv = 1.0f / qnorm;
        ins->q[0] = q0 * inv;
        ins->q[1] = q1 * inv;
        ins->q[2] = q2 * inv;
        ins->q[3] = q3 * inv;
    }
    else
    {
        ins->guard.fault = true;
        return out;
    }

    q0 = ins->q[0]; q1 = ins->q[1]; q2 = ins->q[2]; q3 = ins->q[3];
    out.yaw_rad = atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3));

    const uint32_t us = (uint32_t)(dt_s * 1.0e6f + 0.5f);
    ins->time_us += us;
    out.time_us = ins->time_us;
    out.yaw_rate_rad_s = earth_wz_radps;
    out.ready = InsYawGuard_Update(&ins->guard, &out, dt_s);
    if (out.ready && !out.predicted && gravity_ok && temp_c >= -40.0f && temp_c <= 85.0f)
    {
        const float gyro[3] = {gx, gy, gz};
        still_sample(&ins->still, &out, us, gyro, ins->accel_lpf);
    }
    else {discard_window(&ins->still);}
    return out;
}
