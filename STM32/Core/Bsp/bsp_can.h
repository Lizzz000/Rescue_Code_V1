#ifndef __BSP_CAN_H__
#define __BSP_CAN_H__

#include <stdint.h>

#ifdef DM_MOTOR_HOST_TEST
typedef struct
{
    int dummy;
} hcan_t;
extern hcan_t hcan1;
#else
#include "main.h"
#include "can.h"
typedef CAN_HandleTypeDef hcan_t;
#endif

#ifdef __cplusplus
extern "C" {
#endif

void can_filter_init(void);
void bsp_can_init(void);
uint8_t bsp_can_batch_ready(void);
void bsp_can_abort_pending(void);
uint8_t canx_send_data(hcan_t *hcan, uint16_t id, uint8_t *data, uint32_t len);
uint8_t canx_receive(hcan_t *hcan, uint16_t *rec_id, uint8_t *buf);
void can1_rx_callback(uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_CAN_H__ */
