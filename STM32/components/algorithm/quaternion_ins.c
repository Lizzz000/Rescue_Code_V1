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
        if (ins && ins->bias_count < INS_BIAS_SAMPLES)
        {
            ins->bias_count = 0U;
        }
        return out;
    }

    const uint32_t gap_ms = now_ms - ins->last_ms;
    ins->last_ms = now_ms;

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

    if (ins->bias_count < INS_BIAS_SAMPLES)
    {
        if (gap_ms >= INS_STALE_MS)
        {
            ins->bias_count = 0U;
        }
        for (unsigned i = 0U; i < 3U; ++i)
        {
            if (raw_g[i] < -INS_STILL_LIMIT_LSB || raw_g[i] > INS_STILL_LIMIT_LSB)
            {
                ins->bias_count = 0U;
                return out;
            }
        }
        if (ins->bias_count == 0U)
        {
            ins->bias_sum[0] = ins->bias_sum[1] = ins->bias_sum[2] = 0;
        }
        for (unsigned i = 0U; i < 3U; ++i)
        {
            ins->bias_sum[i] += raw_g[i];
        }
        if (has_accel)
        {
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
                    ins->accel_lpf[i] += 0.05f * (accel[i] - ins->accel_lpf[i]);
                }
            }
        }
        if (++ins->bias_count < INS_BIAS_SAMPLES)
        {
            return out;
        }
        /* 静止校准完成时用平均重力矢量对齐初始俯仰/横滚，航向从 0 开始。 */
        if (ins->accel_inited)
        {
            init_attitude_from_accel(ins, ins->accel_lpf);
        }
        ins->converged = true;
    }

    if (!isfinite(dt_s) || dt_s < 0.0001f)
    {
        dt_s = 0.001f;
    }
    else if (dt_s > 0.01f)
    {
        dt_s = 0.01f;
    }

    float gx = ((float)raw_g[0] - (float)ins->bias_sum[0] / (float)INS_BIAS_SAMPLES) * BMI088_GYRO_500_SEN;
    float gy = ((float)raw_g[1] - (float)ins->bias_sum[1] / (float)INS_BIAS_SAMPLES) * BMI088_GYRO_500_SEN;
    float gz = ((float)raw_g[2] - (float)ins->bias_sum[2] / (float)INS_BIAS_SAMPLES) * BMI088_GYRO_500_SEN;

    float q0 = ins->q[0], q1 = ins->q[1], q2 = ins->q[2], q3 = ins->q[3];
    /* 导航系 +Z 单位重力矢量在机体系下的投影 */
    const float vx = 2.0f * (q1 * q3 - q0 * q2);
    const float vy = 2.0f * (q0 * q1 + q2 * q3);
    const float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

    /* 机体系角速度投影到大地垂直轴，消除安装微倾或上坡引起的偏航耦合。 */
    const float earth_wz_radps = vx * gx + vy * gy + vz * gz;

    float cx = gx, cy = gy, cz = gz;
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
    if (qnorm > 1.0e-6f)
    {
        const float inv = 1.0f / qnorm;
        ins->q[0] = q0 * inv;
        ins->q[1] = q1 * inv;
        ins->q[2] = q2 * inv;
        ins->q[3] = q3 * inv;
    }
    else
    {
        ins->q[0] = 1.0f;
        ins->q[1] = ins->q[2] = ins->q[3] = 0.0f;
    }

    q0 = ins->q[0]; q1 = ins->q[1]; q2 = ins->q[2]; q3 = ins->q[3];
    out.yaw_rad = atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3));
    const float sinp = 2.0f * (q0 * q2 - q3 * q1);
    out.pitch_rad = asinf(fmaxf(-1.0f, fminf(1.0f, sinp)));
    out.roll_rad = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2));

    const float wz_mradps = earth_wz_radps * 1000.0f;
    if (wz_mradps >= 32767.0f) {out.yaw_rate_mradps = 32767;}
    else if (wz_mradps <= -32768.0f) {out.yaw_rate_mradps = -32768;}
    else {out.yaw_rate_mradps = (int16_t)(wz_mradps + (wz_mradps < 0.0f ? -0.5f : 0.5f));}
    out.ready = true;
    return out;
}
