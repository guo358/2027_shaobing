#include "bsp_can.h"
#include <stddef.h>

HAL_StatusTypeDef can_filter_init(void)
{
    CAN_FilterTypeDef can_filter_st = {0};
    can_filter_st.SlaveStartFilterBank = 14;
    can_filter_st.FilterActivation = ENABLE;
    can_filter_st.FilterMode = CAN_FILTERMODE_IDMASK;
    can_filter_st.FilterScale = CAN_FILTERSCALE_32BIT;
    can_filter_st.FilterIdHigh = 0x0000;
    can_filter_st.FilterIdLow = 0x0000;
    can_filter_st.FilterMaskIdHigh = 0x0000;
    can_filter_st.FilterMaskIdLow = 0x0000;
    can_filter_st.FilterBank = 0;
    can_filter_st.FilterFIFOAssignment = CAN_RX_FIFO0;
    if (HAL_CAN_ConfigFilter(&hcan1, &can_filter_st) != HAL_OK) return HAL_ERROR;
    if (HAL_CAN_Start(&hcan1) != HAL_OK) return HAL_ERROR;
    if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) return HAL_ERROR;

    can_filter_st.FilterBank = 14;
    if (HAL_CAN_ConfigFilter(&hcan2, &can_filter_st) != HAL_OK) return HAL_ERROR;
    if (HAL_CAN_Start(&hcan2) != HAL_OK) return HAL_ERROR;
    if (HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) return HAL_ERROR;
    return HAL_OK;
}

/**
 * @brief          发送控制数据
 * @param[in]      can_handle 选择CAN1或CAN2
 * @param[in]      tx_header  CAN发送数据header
 * @param[in]      tx_data    发送数据
 * @return         none
 */
HAL_StatusTypeDef CAN_SendTxMessage(CanCtrlData_s *data)
{
    if (data == NULL || (data->hcan != &hcan1 && data->hcan != &hcan2)) return HAL_ERROR;
    uint32_t mailbox, mask = __get_PRIMASK();
    __disable_irq();
    HAL_StatusTypeDef result = HAL_CAN_GetTxMailboxesFreeLevel(data->hcan) == 0 ? HAL_BUSY :
        HAL_CAN_AddTxMessage(data->hcan, &data->tx_header, data->tx_data, &mailbox);
    __set_PRIMASK(mask);
    return result;
}
