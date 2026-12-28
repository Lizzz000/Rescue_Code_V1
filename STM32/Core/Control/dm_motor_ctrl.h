#ifndef __DM_MOTOR_CTRL_H__
#define __DM_MOTOR_CTRL_H__

#include <stdint.h>
#include "dm_motor_drv.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DM_MOTOR_OFFLINE_MS  30U

extern motor_t motor[num];

typedef union
{
    float f_val;
    uint32_t u_val;
    uint8_t b_val[4];
} float_type_u;

/* Damiao official interface */
void dm_motor_init(void);
void read_all_motor_data(motor_t *motor);
void receive_motor_data(motor_t *motor, uint8_t *data);

/* DJI CAN_receive style const pointer accessor */
const motor_t *get_dm_motor_point(uint8_t i);
motor_t *dm_motor_get(motor_num idx);

/* 3-motor batch helpers & setpoint setters */
void dm_motor_enable_all(hcan_t *hcan);
void dm_motor_disable_all(hcan_t *hcan);
void dm_motor_clear_err_all(hcan_t *hcan);
void dm_motor_ctrl_send_all(hcan_t *hcan);

void dm_motor_set_mit(motor_num idx, float pos, float vel, float kp, float kd, float tor);
void dm_motor_set_vel(motor_num idx, float vel);
void dm_motor_set_pos_vel(motor_num idx, float pos, float vel);
void dm_motor_set_psi(motor_num idx, float pos, float vel, float cur);

/* RX/online hooks (host-testable) */
void dm_motor_process_rx(void);
void dm_motor_begin_enable(void);
void dm_motor_rx_frame(motor_t *m, uint8_t *rx_data, uint8_t dlc, uint32_t now_tick);
void dm_motor_poll_online(uint32_t now_tick);

#ifdef __cplusplus
}
#endif

#endif /* __DM_MOTOR_CTRL_H__ */
