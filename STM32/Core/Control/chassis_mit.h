#ifndef RESCUE_CHASSIS_MIT_H
#define RESCUE_CHASSIS_MIT_H

#include <math.h>

/* 输入为限幅后的平移速度差 (m/s) 和发送间隔 (s)。逻辑轮序为后、右前、左前。
 * 三轮切向力的合力通过车体中心，不额外施加偏航转矩。 */
static inline void ChassisMit_Inertia(float dvx, float dvy, float dt,
                                      const float radius_mm[3], float torque_nm[3])
{
    torque_nm[0] = torque_nm[1] = torque_nm[2] = 0.0f;
    if (!(dt > 0.0f && dt <= 0.05f)) {return;}
    const float ax = dvx / dt, ay = dvy / dt;
    const float norm = sqrtf(ax * ax + ay * ay);
    const float gain = 1.8f * (norm > 0.75f ? 0.75f / norm : 1.0f);
    const float fx = gain * ax, fy = gain * ay;
    torque_nm[0] = radius_mm[0] * 0.001f * (-2.0f * fy / 3.0f);
    torque_nm[1] = radius_mm[1] * 0.001f * ( fx / 1.7320508f + fy / 3.0f);
    torque_nm[2] = radius_mm[2] * 0.001f * (-fx / 1.7320508f + fy / 3.0f);
}

/* 惯性力矩已转到电机轴方向。纯旋转时传入零摩擦系数。 */
static inline float ChassisMit_Feedforward(float inertia_nm, float friction_nm, float target_rad_s)
{
    const float ff = inertia_nm + friction_nm * target_rad_s / (fabsf(target_rad_s) + 0.5f);
    return fmaxf(-0.05f, fminf(0.05f, ff));
}

#endif
