#include "can_drv.h"

extern CAN_HandleTypeDef hcan;

// ==================== 硬件适配层 ====================


// ==================== 核心协议层 ====================
uint8_t CanDrv_Init(void)
{

HAL_UART_Transmit(&huart2, (uint8_t*)"[INIT] CanDrv_Init run\r\n", 24, 100);

// 先配置滤波器
    CAN_FilterTypeDef filter;
    filter.FilterBank = 0;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = 0x0000;
    filter.FilterIdLow = 0x0000;
    filter.FilterMaskIdHigh = 0x0000;
    filter.FilterMaskIdLow = 0x0000;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterActivation = ENABLE;

    if (HAL_CAN_ConfigFilter(&hcan, &filter) != HAL_OK)
    {
        HAL_UART_Transmit(&huart2, (uint8_t*)"[INIT] filter config FAIL\r\n", 26, 100);
        return CAN_ERR_INIT;
    }
    HAL_UART_Transmit(&huart2, (uint8_t*)"[INIT] filter config OK\r\n", 24, 100);


    // 最后启动CAN外设
    if (HAL_CAN_Start(&hcan) != HAL_OK)
    {
        return CAN_ERR_INIT;
    }

    return CAN_OK;
}





uint8_t CanDrv_Send(uint8_t *data, uint8_t len)
{
    CAN_TxHeaderTypeDef tx_header;
    uint32_t tx_mailbox;

    tx_header.StdId = CAN_UPGRADE_ID;
    tx_header.ExtId = 0;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.IDE = CAN_ID_STD;
    tx_header.DLC = len;

    if (HAL_CAN_AddTxMessage(&hcan, &tx_header, data, &tx_mailbox) != HAL_OK)
    {
        return CAN_ERR_TX;
    }

    // 等待发送请求被硬件处理（成功/失败都会清TXRQ）
    uint32_t tick = HAL_GetTick();
    while (HAL_CAN_IsTxMessagePending(&hcan, tx_mailbox))
    {
        if (HAL_GetTick() - tick > 100)
        {
            return CAN_ERR_TX;
        }
    }

    // 调试阶段：只要邮箱处理完成就返回成功
    // 正式量产版再打开 TXOK 严格校验
    return CAN_OK;
}



uint8_t CanDrv_Recv(uint8_t *data, uint8_t *len, uint32_t timeout)
{
    CAN_RxHeaderTypeDef rx_header;
    uint32_t tick = HAL_GetTick();
    uint32_t loop_guard = 0;

    while (1)
    {
        if (HAL_CAN_GetRxMessage(&hcan, CAN_RX_FIFO0, &rx_header, data) == HAL_OK)
        {
            *len = rx_header.DLC;
            return CAN_OK;
        }

        if (HAL_GetTick() - tick > timeout) return CAN_ERR_RX_EMPTY;
        if (++loop_guard > 10000000UL)       return CAN_ERR_RX_EMPTY;  // 兜底
    }
}

uint8_t CanDrv_GetBusState(void)
{
    uint32_t esr = hcan.Instance->ESR;
    if (esr & CAN_ESR_BOFF)  return 2;   // bus-off
    if (esr & CAN_ESR_EPVF)  return 1;   // error passive
    return 0;
}


