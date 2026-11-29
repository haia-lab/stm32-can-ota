#ifndef __CAN_DRV_H
#define __CAN_DRV_H

#include "main.h"
#include <stdint.h>
#include "usart.h"
#include <stdio.h>


// 标准数据帧ID（升级专用）
#define CAN_UPGRADE_ID     0x101

// 错误码
#define CAN_OK             0
#define CAN_ERR_INIT       1
#define CAN_ERR_TX         2
#define CAN_ERR_RX_EMPTY   3


// 对外API
uint8_t CanDrv_Init(void);
uint8_t CanDrv_Send(uint8_t *data, uint8_t len);
uint8_t CanDrv_Recv(uint8_t *data, uint8_t *len, uint32_t timeout);

#endif
