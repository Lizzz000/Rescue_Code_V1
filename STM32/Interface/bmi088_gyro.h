#ifndef RESCUE_BMI088_GYRO_H
#define RESCUE_BMI088_GYRO_H

#include <stdbool.h>
#include <stdint.h>

#define GYRO_ID 0x0FU
#define GYRO_MRADPS_PER_LSB (500.0f * 17.45329252f / 32768.0f)
#define GYRO_STALE_MS 5U
#define BIAS_SAMPLES 512U
#define STILL_LIMIT_LSB 131  /* 约 2 °/s，任一轴超限重新开始静止采样 */

typedef struct
{
    uint32_t stamp_ms;
    int16_t rate_mradps;
    bool ready;
} GyroSample;

typedef struct
{
    int32_t sum;
    unsigned count;
    uint32_t last_ms;
} GyroBias;

static int16_t signed_axis(const uint8_t *data)
{
    return (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

/* 0x00 起始的 SPI 突发响应，含首个占位字节。 */
static inline GyroSample Gyro_Decode(GyroBias *bias, uint32_t now_ms, const uint8_t *data)
{
    GyroSample sample = {.stamp_ms = now_ms};
    if (!data || data[1] != GYRO_ID)
    {
        if (bias->count < BIAS_SAMPLES) {bias->count = 0U;}
        return sample;
    }
    const uint32_t gap = now_ms - bias->last_ms;
    bias->last_ms = now_ms;
    const int16_t z = signed_axis(&data[7]);
    if (bias->count < BIAS_SAMPLES)
    {
        if (gap >= GYRO_STALE_MS) {bias->count = 0U;}
        for (unsigned i = 3U; i <= 7U; i += 2U)
        {
            const int16_t rate = signed_axis(&data[i]);
            if (rate < -STILL_LIMIT_LSB || rate > STILL_LIMIT_LSB)
            {
                bias->count = 0U;
                return sample;
            }
        }
        if (bias->count == 0U) {bias->sum = 0;}
        bias->sum += z;
        if (++bias->count < BIAS_SAMPLES) {return sample;}
    }
    const float corrected = (z - (float)bias->sum / BIAS_SAMPLES) * GYRO_MRADPS_PER_LSB;
    sample.rate_mradps = (int16_t)(corrected + (corrected < 0.0f ? -0.5f : 0.5f));
    sample.ready = true;
    return sample;
}

#endif
