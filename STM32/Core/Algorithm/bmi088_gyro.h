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

/* BMI088 加速度计内置温度寄存器 (0x22/0x23) 11 位补码解码，对齐 INS 例程。 */
#define GYRO_TEMP_TARGET_C     40.0f
#define GYRO_TEMP_SHUTOFF_C    50.0f
#define GYRO_TEMP_KP           1000.0f
#define GYRO_TEMP_KI           20.0f
#define GYRO_TEMP_IOUT_MAX     300.0f
#define GYRO_TEMP_PWM_MAX      2000.0f

typedef struct
{
    float iout;
} GyroTempCtrl;

static inline float Gyro_DecodeTempC(uint8_t temp_msb, uint8_t temp_lsb)
{
    int16_t raw = (int16_t)(((uint16_t)temp_msb << 3U) | ((uint16_t)temp_lsb >> 5U));
    if (raw > 1023)
    {
        raw -= 2048;
    }
    return (float)raw * 0.125f + 23.0f;
}

/* 恒温 PI 控制器，输出限幅到 [0, GYRO_TEMP_PWM_MAX]（TIM10 ARR=4999）。 */
static inline uint16_t Gyro_TempCtrlStep(GyroTempCtrl *ctrl, float temp_c, float dt_s)
{
    if (!ctrl) {return 0U;}
    /* 仅允许有效且低于关断阈值的温度进入 PI，读温失败时 temp_c 为 NaN。 */
    if (!(temp_c >= -40.0f && temp_c < GYRO_TEMP_SHUTOFF_C))
    {
        ctrl->iout = 0.0f;
        return 0U;
    }
    if (!(dt_s > 0.0f)) {return 0U;}
    const float err = GYRO_TEMP_TARGET_C - temp_c;
    ctrl->iout += GYRO_TEMP_KI * err * dt_s;
    if (ctrl->iout > GYRO_TEMP_IOUT_MAX)
    {
        ctrl->iout = GYRO_TEMP_IOUT_MAX;
    }
    else if (ctrl->iout < 0.0f)
    {
        ctrl->iout = 0.0f;
    }
    float out = GYRO_TEMP_KP * err + ctrl->iout;
    if (out <= 0.0f)
    {
        return 0U;
    }
    if (out > GYRO_TEMP_PWM_MAX)
    {
        out = GYRO_TEMP_PWM_MAX;
    }
    return (uint16_t)(out + 0.5f);
}

#endif
