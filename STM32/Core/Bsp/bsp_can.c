#include "bsp_can.h"
#include <string.h>

void can_filter_init(void)
{
    CAN_FilterTypeDef can_filter_st = {.FilterBank = 0U};

    can_filter_st.FilterActivation = ENABLE;
    /* 只收三个标准反馈 ID，第四个槽重复最后一项。 */
    can_filter_st.FilterMode = CAN_FILTERMODE_IDLIST;
    can_filter_st.FilterScale = CAN_FILTERSCALE_16BIT;
    can_filter_st.FilterIdHigh = 0x11U << 5;
    can_filter_st.FilterIdLow = 0x12U << 5;
    can_filter_st.FilterMaskIdHigh = 0x13U << 5;
    can_filter_st.FilterMaskIdLow = 0x13U << 5;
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

uint8_t bsp_can_batch_ready(void)
{
    /* 主循环是唯一发送方。整组三帧有空位时才提交第一帧。 */
    return HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 3U;
}

void bsp_can_abort_pending(void)
{
    const uint32_t all = CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2;
    if (HAL_CAN_IsTxMessagePending(&hcan1, all)) {(void)HAL_CAN_AbortTxRequest(&hcan1, all);}
}

uint8_t canx_send_data(hcan_t *hcan, uint16_t id, uint8_t *data, uint32_t len)
{
    CAN_TxHeaderTypeDef tx_header;
    uint32_t send_mail_box = 0U;

    if ((hcan == NULL) || (data == NULL) || (len > 8U))
    {
        return 1U;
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

    /* F4 HAL 不论 DLC 都读满两个 32 位寄存器。速度帧只有 4 字节。 */
    uint8_t payload[8] = {0};
    memcpy(payload, data, len);
    if (HAL_CAN_AddTxMessage(hcan, &tx_header, payload, &send_mail_box) != HAL_OK)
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

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, buf) == HAL_OK &&
        rx_header.IDE == CAN_ID_STD && rx_header.RTR == CAN_RTR_DATA)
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
        /* 本次只取入口时已有的帧，后续帧由下一次中断处理。 */
        const uint32_t available = HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0);
        for (uint32_t i = 0U; i < available; ++i)
        {
            can1_rx_callback(HAL_GetTick());
        }
    }
}
