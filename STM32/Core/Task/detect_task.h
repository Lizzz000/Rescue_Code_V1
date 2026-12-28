#ifndef DETECT_TASK_H
#define DETECT_TASK_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 对齐大疆官方 20.standard_robot/application/detect_task.h 的 TOE 设备在线监控表。 */
enum errorList
{
    CHASSIS_MOTOR1_TOE = 0,
    CHASSIS_MOTOR2_TOE,
    CHASSIS_MOTOR3_TOE,
    BOARD_GYRO_TOE,
    JETSON_UART_TOE,
    ERROR_LIST_LENGTH
};

typedef struct
{
    uint32_t new_time;
    uint32_t last_time;
    uint32_t lost_time;
    uint16_t set_offline_time;
    uint8_t error_exist;
    uint8_t is_lost;
    uint8_t data_is_error;
} detect_error_t;

void detect_init(uint32_t now_ms);
void detect_hook(uint8_t toe, uint32_t now_ms);
void detect_set_data_error(uint8_t toe, bool is_error);
void detect_tick(uint32_t now_ms);
bool toe_is_error(uint8_t toe);
const detect_error_t *get_error_list_point(void);

#ifdef __cplusplus
}
#endif

#endif /* DETECT_TASK_H */
