#include "wheel_encoder.h"

#include <math.h>

/* 达妙位置码两端为 -PMAX 与 +PMAX，跨界周期为 2*PMAX，共 65535 个码间距。
 * 以码为单位插值，在对齐后才转弧度，避免长时间累计浮点位置的精度损失。 */
static float shortest(float counts)
{
    if (counts > 32767.5f) {return counts - 65535.0f;}
    if (counts < -32767.5f) {return counts + 65535.0f;}
    return counts;
}

bool WheelEncoder_Update(EncoderTracker *s, const EncoderSample in[3],
                         uint32_t now, EncoderStep *step)
{
    *step = (EncoderStep){0};
    uint32_t oldest = 0U, newest = UINT32_MAX;
    bool reset = !s->initialized || now - s->common_ms >= ENCODER_HISTORY_MS;
    float delta[3], scale[3];
    for (unsigned i = 0; i < 3; ++i)
    {
        const uint32_t age = now - in[i].stamp_ms;
        if (age > ENCODER_MAX_AGE_MS || !isfinite(in[i].pmax_rad) || in[i].pmax_rad <= 0.0f ||
            !isfinite(in[i].vmax_rad_s) || in[i].vmax_rad_s <= 0.0f)
        {
            s->initialized = false;
            return false;
        }
        if (age > oldest) {oldest = age;}
        if (age < newest) {newest = age;}
        scale[i] = in[i].pmax_rad * (2.0f / 65535.0f);
        if (!reset)
        {
            const uint32_t dt = in[i].stamp_ms - s->stamp_ms[i];
            delta[i] = (float)WheelEncoder_Difference(in[i].position, s->position[i]);
            /* 毫秒戳向下取整，留 1 ms 与两个量化间距。超过半周期无法唯一解绕。 */
            const float max_step = fminf(40.0f, in[i].vmax_rad_s) * ((float)dt + 1.0f) * 0.001f;
            if (dt > ENCODER_MAX_AGE_MS || max_step >= in[i].pmax_rad ||
                fabsf(delta[i]) * scale[i] > max_step + 2.0f * scale[i])
            {
                reset = true;
            }
        }
    }
    if (reset)
    {
        s->initialized = true;
        s->common_ms = now - newest;
        for (unsigned i = 0; i < 3; ++i)
        {
            s->stamp_ms[i] = in[i].stamp_ms;
            s->position[i] = in[i].position;
            s->history[i][in[i].stamp_ms % ENCODER_HISTORY_MS] = (float)in[i].position;
        }
        return false;
    }

    /* 起点取首组最晚时刻，之后只推进到三轮都有反馈覆盖的时刻。
     * 快轮未用的轨迹留在环形历史里，慢轮追上后不会用新速度重写旧路程。 */
    const uint32_t end = now - oldest;
    for (unsigned i = 0; i < 3; ++i)
    {
        const uint32_t time = in[i].stamp_ms;
        const uint32_t dt = time - s->stamp_ms[i];
        /* 同毫秒有第二帧时，不能覆盖已积分至此的起点。位移留给下个新时间戳。 */
        if (!dt && time == s->common_ms) {continue;}
        if (dt || in[i].position != s->position[i])
        {
            float *history = s->history[i];
            history[time % ENCODER_HISTORY_MS] = (float)in[i].position;
            for (uint32_t age = 1; age < dt; ++age)
            {
                float code = in[i].position - delta[i] * ((float)age / (float)dt);
                if (code < 0.0f) {code += 65535.0f;}
                if (code > 65535.0f) {code -= 65535.0f;}
                history[(time - age) % ENCODER_HISTORY_MS] = code;
            }
            s->stamp_ms[i] = time;
            s->position[i] = in[i].position;
        }
    }
    if ((int32_t)(end - s->common_ms) <= 0) {return true;}
    step->elapsed_ms = end - s->common_ms;
    for (unsigned i = 0; i < 3; ++i)
    {
        const float *history = s->history[i];
        step->delta_rad[i] = shortest(history[end % ENCODER_HISTORY_MS] -
                                      history[s->common_ms % ENCODER_HISTORY_MS]) * scale[i];
    }
    s->common_ms = end;
    return true;
}
