#ifndef RESCUE_HEADING_ESKF_H
#define RESCUE_HEADING_ESKF_H

#include "quaternion_ins.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 首次配置从未收到应答的禁用单板与运行中丢失反馈分开处理。 */
typedef enum
{
    WHEELS_UNCERTAIN,  /* 有运动、故障或反馈缺失，放弃当前静止窗口 */
    WHEELS_WAITING,    /* 等待下一组三轮回包 */
    WHEELS_STOPPED,
    WHEELS_ABSENT
} WheelObservation;

/* 平面姿态和残余角速度偏置。协方差按对称阵的上三角存储。 */
typedef struct
{
    float yaw_rad;
    float bias_rad_s;
    float p_yy, p_yb, p_bb;
    float ins_offset_rad;
    uint32_t last_us;
    uint32_t last_observation_us;
    uint32_t last_stop_us;
    uint32_t quiet_us;
    uint32_t average_us;
    float angle_sum_rad;
    float stop_mean_square; /* 静止候选期间角速度均方值，单位 (rad/s)² */
    uint32_t standalone_us;
    uint32_t last_window_us;
    uint32_t standalone_updates;
    float start_temp_c, filtered_temp_c;
    float slope_rad_s_c;
    bool temp_initialized;
    bool initialized;
    bool tracking;
    bool fault;
} HeadingEskf;

/* 初值全零。每拍调用，IMU 不可用时传 NULL。false 时保持里程计航向并禁止使能。 */
bool HeadingEskf_Update(HeadingEskf *f, const InsSample *imu, WheelObservation wheels);

#ifdef __cplusplus
}
#endif
#endif
