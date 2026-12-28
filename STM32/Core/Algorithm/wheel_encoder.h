#ifndef RESCUE_WHEEL_ENCODER_H
#define RESCUE_WHEEL_ENCODER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 32 个毫秒槽可容纳 30 ms CAN 反馈窗口，含首尾两个时刻。 */
#define ENCODER_HISTORY_MS 32U
#define ENCODER_MAX_AGE_MS 30U

/* 共 65535 个码间距。两个端点是同一物理位置。 */
static inline int32_t WheelEncoder_Difference(uint16_t current, uint16_t previous)
{
    const int32_t diff = (int32_t)current - (int32_t)previous;
    if (diff > 32767) {return diff - 65535;}
    if (diff < -32767) {return diff + 65535;}
    return diff;
}

typedef struct
{
    uint32_t stamp_ms;
    uint16_t position;
    float pmax_rad;
    float vmax_rad_s;
} EncoderSample;

typedef struct
{
    float history[3][ENCODER_HISTORY_MS];
    uint32_t stamp_ms[3];
    uint16_t position[3];
    uint32_t common_ms;
    bool initialized;
} EncoderTracker;

typedef struct
{
    uint32_t elapsed_ms;
    float delta_rad[3]; /* 按输入顺序，保留电机方向 */
} EncoderStep;

/* 首帧、断续或不可信的位置跳变均返回 false，不补算缺失行程。
 * 正常等待慢轮时返回 true，elapsed_ms 为 0。 */
bool WheelEncoder_Update(EncoderTracker *tracker, const EncoderSample samples[3],
                         uint32_t now_ms, EncoderStep *step);

#ifdef __cplusplus
}
#endif
#endif
