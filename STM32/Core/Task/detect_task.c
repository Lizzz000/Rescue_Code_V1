#include "detect_task.h"
#include <string.h>

static detect_error_t error_list[ERROR_LIST_LENGTH];

static const uint16_t kOfflineTimeoutMs[ERROR_LIST_LENGTH] = {
    30U,   /* CHASSIS_MOTOR1_TOE (DM-H3510) */
    30U,   /* CHASSIS_MOTOR2_TOE (DM-H3510) */
    30U,   /* CHASSIS_MOTOR3_TOE (DM-H3510) */
    5U,    /* BOARD_GYRO_TOE (BMI088) */
    250U   /* JETSON_UART_TOE (USART1 v2) */
};

void detect_init(uint32_t now_ms)
{
    memset(error_list, 0, sizeof(error_list));
    for (uint8_t i = 0U; i < ERROR_LIST_LENGTH; ++i)
    {
        error_list[i].set_offline_time = kOfflineTimeoutMs[i];
        error_list[i].new_time = now_ms;
        error_list[i].last_time = now_ms;
        error_list[i].is_lost = 1U;
        error_list[i].error_exist = 1U;
    }
}

void detect_hook(uint8_t toe, uint32_t now_ms)
{
    if (toe >= ERROR_LIST_LENGTH)
    {
        return;
    }
    error_list[toe].last_time = error_list[toe].new_time;
    error_list[toe].new_time = now_ms;
    error_list[toe].lost_time = 0U;
    error_list[toe].is_lost = 0U;
    error_list[toe].error_exist = error_list[toe].data_is_error;
}

void detect_set_data_error(uint8_t toe, bool is_error)
{
    if (toe >= ERROR_LIST_LENGTH)
    {
        return;
    }
    error_list[toe].data_is_error = is_error ? 1U : 0U;
    error_list[toe].error_exist = (error_list[toe].is_lost || error_list[toe].data_is_error) ? 1U : 0U;
}

void detect_tick(uint32_t now_ms)
{
    for (uint8_t i = 0U; i < ERROR_LIST_LENGTH; ++i)
    {
        if (!error_list[i].is_lost)
        {
            const uint32_t elapsed = now_ms - error_list[i].new_time;
            if (elapsed > error_list[i].set_offline_time)
            {
                error_list[i].is_lost = 1U;
                error_list[i].lost_time = now_ms;
            }
        }
        error_list[i].error_exist = (error_list[i].is_lost || error_list[i].data_is_error) ? 1U : 0U;
    }
}

bool toe_is_error(uint8_t toe)
{
    if (toe >= ERROR_LIST_LENGTH)
    {
        return true;
    }
    return error_list[toe].error_exist != 0U;
}

const detect_error_t *get_error_list_point(void)
{
    return error_list;
}
