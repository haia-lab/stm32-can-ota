#ifndef __AT24C02_H
#define __AT24C02_H

#include "main.h"
#include <stdint.h>

// 芯片核心参数
#define AT24C02_PAGE_SIZE     8       // 页大小：8字节
#define AT24C02_TOTAL_SIZE    256     // 总容量：256字节
#define AT24C02_DEV_ADDR      0xA0    // 8位设备地址（A2/A1/A0接地）

// 错误码
#define AT24C02_OK            0
#define AT24C02_ERR_PARAM     1
#define AT24C02_ERR_OVERFLOW  2
#define AT24C02_ERR_NACK      4
#define AT24C02_ERR_VERIFY    5

// 对外API
uint8_t AT24C02_Init(void);
uint8_t AT24C02_Read(uint8_t addr, uint8_t *buf, uint16_t len);
uint8_t AT24C02_Write(uint8_t addr, const uint8_t *buf, uint16_t len);
uint8_t AT24C02_Write_Verify(uint8_t addr, const uint8_t *buf, uint16_t len);

#endif
