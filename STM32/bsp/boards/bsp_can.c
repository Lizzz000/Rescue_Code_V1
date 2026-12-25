#include "bsp_can.h"

void can_filter_init(void)
{
    CAN_FilterTypeDef can_filter_st;

    can_filter_st.FilterActivation = ENABLE;
    can_filter_st.FilterMode = CAN_FILTERMODE_IDMASK;
    can_filter_st.FilterScale = CAN_FILTERSCALE_32BIT;
    can_filter_st.FilterIdHigh = 0x0000;
    can_filter_st.FilterIdLow = 0x0000;
    can_filter_st.FilterMaskIdHigh = 0x0000;
    can_filter_st.FilterMaskIdLow = 0x0000;
    can_filter_st.FilterBank = 0;
    can_filter_st.FilterFIFOAssignment = CAN_RX_FIFO0;
    can_filter_st.SlaveStartFilterBank = 14;

    if (HAL_CAN_ConfigFilter(&hcan1, &can_filter_st) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_CAN_Start(&hcan1) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
    {
        Error_Handler();
    }
}

void bsp_can_init(void)
{
    can_filter_init();
}

uint8_t canx_send_data(hcan_t *hcan, uint16_t id, uint8_t *data, uint32_t len)
{
    CAN_TxHeaderTypeDef tx_header;
    uint32_t send_mail_box = 0U;
    uint32_t timeout = 2000U;

    if ((hcan == NULL) || (data == NULL) || (len > 8U))
    {
        return 1U;
    }

    while ((HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0U) && (timeout > 0U))
    {
        timeout--;
    }
    if (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0U)
    {
        return 1U;
    }

    tx_header.StdId = id;
    tx_header.ExtId = 0U;
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.DLC = len;
    tx_header.TransmitGlobalTime = DISABLE;

    if (HAL_CAN_AddTxMessage(hcan, &tx_header, data, &send_mail_box) != HAL_OK)
    {
        return 1U;
    }
    return 0U;
}

uint8_t canx_receive(hcan_t *hcan, uint16_t *rec_id, uint8_t *buf)
{
    CAN_RxHeaderTypeDef rx_header;

    if ((hcan == NULL) || (rec_id == NULL) || (buf == NULL))
    {
        return 0U;
    }

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, buf) == HAL_OK)
    {
        *rec_id = (uint16_t)rx_header.StdId;
        return (uint8_t)rx_header.DLC;
    }
    return 0U;
}

void HAL_CAN_RxFifo0MsgPendingCallback(hcan_t *hcan)
{
    if (hcan == &hcan1)
    {
        while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0U)
        {
            can1_rx_callback();
        }
    }
}

__weak void can1_rx_callback(void)
{
}
