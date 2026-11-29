#ifndef __FLASH_IF_H
#define __FLASH_IF_H

#include "main.h"
#include "bootloader.h"
#include <stdint.h>

// 片内Flash参数
//#define FLASH_PAGE_SIZE     1024    // 页大小：1KB
#define FLASH_BASE_ADDR     0x08000000

// 错误码
#define FLASH_OK            0
#define FLASH_ERR_ADDR      1       // 地址非法/越界
#define FLASH_ERR_ALIGN     2       // 地址不对齐
#define FLASH_ERR_PROG      3       // 编程失败

// 对外API
uint8_t FlashIF_EraseApp(void);
uint8_t FlashIF_Write(uint32_t offset, const uint8_t *buf, uint32_t len);
uint8_t FlashIF_Read(uint32_t offset, uint8_t *buf, uint32_t len);

#endif
