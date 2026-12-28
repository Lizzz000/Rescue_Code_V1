#include "heading_eskf.h"

#include <math.h>
#include <stddef.h>

/* 初始噪声假设，需用本车静置/转台数据复核。单位为 rad、s。 */
#define GYRO_NOISE_POWER  4.0e-6f
#define BIAS_WALK_POWER   2.25e-8f
#define INS_YAW_VARIANCE  2.5e-5f
#define ZERO_RATE_VARIANCE 9.0e-6f
#define OBSERVE_US         10000U
#define WHEEL_GAP_US       15000U
#define STILL_US          300000U
#define AVERAGE_US        100000U
#define STOP_PEAK_RAD_S   0.020f
#define STOP_RMS_TAU_US   8000.0f

static float wrap(float a)
{
    return remainderf(a, 6.28318530718f);
}

static void cancel_stop(HeadingEskf *f)
{
    f->standalone_us = 0U;
    f->quiet_us = 0U;
    f->average_us = 0U;
    f->angle_sum_rad = 0.0f;
    f->stop_mean_square = 0.0f;
}

static bool consistent(const HeadingEskf *f)
{
    return isfinite(f->yaw_rad) && isfinite(f->ins_offset_rad) &&
        fabsf(f->bias_rad_s) <= INS_BIAS_LIMIT_RAD_S &&
        isfinite(f->p_yy) && f->p_yy > 0.0f && isfinite(f->p_bb) && f->p_bb > 0.0f &&
        f->p_yy * f->p_bb >= f->p_yb * f->p_yb;
}

/* 误差传播 F = [1 -dt; 0 1]，Q 包含偏置随机游走在该区间产生的相关项。 */
static void predict(HeadingEskf *f, float rate, float dt)
{
    const float offset = f->bias_rad_s * dt;
    f->yaw_rad = wrap(f->yaw_rad + (rate - f->bias_rad_s) * dt);
    f->ins_offset_rad = wrap(f->ins_offset_rad + offset);
    const float db = BIAS_WALK_POWER * dt;
    f->p_yy += dt * (GYRO_NOISE_POWER - 2.0f * f->p_yb + dt * (f->p_bb + db / 3.0f));
    f->p_yb -= dt * (f->p_bb + 0.5f * db);
    f->p_bb += db;
}

/* 六轴 INS 与预测共用陀螺。对齐已扣除的偏置积分，限制观测增益 Kb=0，
 * 避免用同源的相对航向校准零偏。预测替代值不参与观测更新。 */
static bool observe_heading(HeadingEskf *f, const InsSample *imu)
{
    if (imu->predicted || imu->time_us - f->last_observation_us < OBSERVE_US) {return true;}
    const float residual = wrap(imu->yaw_rad - f->ins_offset_rad - f->yaw_rad);
    if (fabsf(residual) > INS_YAW_ERROR_RAD) {return false;}
    const float k = f->p_yy / (f->p_yy + INS_YAW_VARIANCE);
    f->yaw_rad = wrap(f->yaw_rad + k * residual);
    f->p_yy *= 1.0f - k;
    f->p_yb *= 1.0f - k;
    f->last_observation_us = imu->time_us;
    return true;
}

/* H = [0 1]。将误差注入名义状态，同步修正相对航向基准。 */
static void fuse_rate(HeadingEskf *f, float rate, float noise)
{
    const float residual = rate - f->bias_rad_s;
    const float variance = f->p_bb + noise;
    const float ky = f->p_yb / variance;
    const float kb = f->p_bb / variance;
    const float correction = ky * residual;
    f->yaw_rad = wrap(f->yaw_rad + correction);
    f->ins_offset_rad = wrap(f->ins_offset_rad - correction);
    f->bias_rad_s += kb * residual;
    f->p_yy -= ky * f->p_yb;
    f->p_yb *= 1.0f - kb;
    f->p_bb *= 1.0f - kb;
}

/* 以启动零偏校准温度为参考。温度先低通，再按已学斜率补偿增量，
 * 不重复叠加已由零速观测吸收的偏置。只在单板模式使用，重启重新学习。 */
static void compensate_temperature(HeadingEskf *f, float temp, float dt)
{
    if (!f->temp_initialized)
    {
        f->start_temp_c = f->filtered_temp_c = temp;
        f->temp_initialized = true;
        return;
    }
    const float change = (temp - f->filtered_temp_c) * dt / (0.5f + dt);
    f->filtered_temp_c += change;
    const float bias = f->bias_rad_s + change * f->slope_rad_s_c;
    if (fabsf(bias) <= INS_STILL_MEAN_RAD_S) {f->bias_rad_s = bias;}
}

static void observe_standalone(HeadingEskf *f, const InsSample *imu, uint32_t us)
{
    if (imu->predicted || !(imu->temp_c >= -40.0f && imu->temp_c <= 85.0f))
    {
        cancel_stop(f);
        return;
    }
    compensate_temperature(f, imu->temp_c, us * 1.0e-6f);
    if (f->standalone_us < INS_STILL_US + INS_STALE_MS * 1000U) {f->standalone_us += us;}
    /* 等满一整个单板窗口，最多消费一次。拒绝跨模式、过期和慢转窗口。 */
    const uint32_t age = imu->time_us - imu->still_end_us;
    if (!imu->still_valid || age >= INS_STALE_MS * 1000U ||
        f->standalone_us < INS_STILL_US + age || f->last_window_us == imu->still_end_us ||
        !(fabsf(imu->still_rate_rad_s) <= INS_STILL_MEAN_RAD_S)) {return;}
    f->last_window_us = imu->still_end_us;
    ++f->standalone_updates;
    /* 500 ms 均值，按相关噪声保守取 0.6 mrad/s 标准差。 */
    fuse_rate(f, imu->still_rate_rad_s, 3.6e-7f);
    const float delta = f->filtered_temp_c - f->start_temp_c;
    if (fabsf(delta) >= 2.0f)
    {
        const float slope = f->bias_rad_s / delta;
        /* 拒绝不合理的斜率，避免将一次扰动外推至整个温区。 */
        if (fabsf(slope) <= 0.0003f) {f->slope_rad_s_c += 0.1f * (slope - f->slope_rad_s_c);}
    }
}

/* 轮速量化和全向轮侧滑使运动时的转角不可靠。只用连续静止时的零角速
 * 约束更新残余偏置，按有效时间平均，不能用缓存的同一组 CAN 回包续期。 */
static void observe_stop(HeadingEskf *f, const InsSample *imu, WheelObservation wheels, uint32_t us)
{
    if (wheels == WHEELS_ABSENT)
    {
        if (f->quiet_us) {cancel_stop(f);}
        observe_standalone(f, imu, us);
        return;
    }
    f->standalone_us = 0U;
    const float omega = imu->yaw_rate_rad_s;
    if (wheels == WHEELS_UNCERTAIN || imu->predicted || fabsf(omega) >= STOP_PEAK_RAD_S)
    {
        cancel_stop(f);
        return;
    }
    if (imu->time_us - f->last_stop_us > WHEEL_GAP_US) {cancel_stop(f);}
    if (wheels == WHEELS_STOPPED) {f->last_stop_us = imu->time_us;}
    if (!f->quiet_us && wheels != WHEELS_STOPPED) {return;}
    /* 静置时偶有 ±0.016 rad/s 的孤立噪声。每拍检查短时均方值，避免
     * 单点清空整窗，也避免刚开始的振动被此前的静止样本稀释。 */
    const float alpha = us / (STOP_RMS_TAU_US + us);
    f->stop_mean_square += alpha * (omega * omega - f->stop_mean_square);
    if (f->stop_mean_square > INS_BIAS_LIMIT_RAD_S * INS_BIAS_LIMIT_RAD_S)
    {
        cancel_stop(f);
        return;
    }
    if (f->quiet_us < STILL_US)
    {
        f->quiet_us += us;
        return;
    }
    f->average_us += us;
    f->angle_sum_rad += omega * (us * 1.0e-6f);
    /* 融合恰逢尖峰时等下一组回包，不在转动刚开始时提交零偏。 */
    if (f->average_us > AVERAGE_US + 2U * WHEEL_GAP_US)
    {
        f->average_us = 0U;
        f->angle_sum_rad = 0.0f;
        return;
    }
    if (wheels != WHEELS_STOPPED || f->average_us < AVERAGE_US ||
        fabsf(omega) > INS_BIAS_LIMIT_RAD_S) {return;}

    const float rate = f->angle_sum_rad / (f->average_us * 1.0e-6f);
    if (fabsf(rate) > INS_BIAS_LIMIT_RAD_S) {cancel_stop(f); return;}
    fuse_rate(f, rate, ZERO_RATE_VARIANCE);
    f->angle_sum_rad = 0.0f;
    f->average_us = 0U;
}

bool HeadingEskf_Update(HeadingEskf *f, const InsSample *imu, WheelObservation wheels)
{
    if (!f || f->fault) {return false;}
    if (!imu || !imu->ready || !isfinite(imu->yaw_rad) ||
        !isfinite(imu->yaw_rate_rad_s) || fabsf(imu->yaw_rate_rad_s) > INS_MAX_RATE_RAD_S)
    {
        cancel_stop(f);
        f->tracking = false;
        return false;
    }
    if (!f->tracking)
    {
        if (imu->predicted) {return false;}
        if (!f->initialized)
        {
            f->yaw_rad = imu->yaw_rad;
            f->p_yy = INS_YAW_VARIANCE;
            f->p_bb = ZERO_RATE_VARIANCE;
            f->initialized = true;
        }
        /* 丢采后仅重建相对航向基准，不补算缺失区间。 */
        f->ins_offset_rad = wrap(imu->yaw_rad - f->yaw_rad);
        f->last_us = f->last_observation_us = imu->time_us;
        f->tracking = true;
    }
    else
    {
        const uint32_t us = imu->time_us - f->last_us;
        if (wheels == WHEELS_UNCERTAIN) {cancel_stop(f);}
        if (us == 0U)
        {
            /* 主循环重读同一 EXTI 快照时，仍可能收到新一组三轮回包。
             * 只刷新静止回包时间，不重复积分或提前融合均值。 */
            if (wheels == WHEELS_STOPPED && !imu->predicted &&
                fabsf(imu->yaw_rate_rad_s) < STOP_PEAK_RAD_S)
            {
                f->last_stop_us = imu->time_us;
            }
            return true;
        }
        if (us >= INS_STALE_MS * 1000U)
        {
            f->tracking = false;
            cancel_stop(f);
            return false;
        }
        f->last_us = imu->time_us;
        predict(f, imu->yaw_rate_rad_s, us * 1.0e-6f);
        if (!observe_heading(f, imu))
        {
            f->fault = true;
            return false;
        }
        observe_stop(f, imu, wheels, us);
    }
    f->fault = !consistent(f);
    return !f->fault;
}
