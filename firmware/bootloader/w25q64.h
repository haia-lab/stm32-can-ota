#ifndef __W25Q64_H
#define __W25Q64_H

#include "main.h"
#include <stdint.h>

// 芯片核心参数
#define W25Q_PAGE_SIZE       256     // 页大小：256字节
#define W25Q_SECTOR_SIZE     4096    // 扇区大小：4KB
#define W25Q_TOTAL_SIZE      (8*1024*1024) // 总容量：8MB

#define W25Q_ID              0xEF4017  // W25Q64 标准ID

// 错误码
#define W25Q_OK             0
#define W25Q_ERR_PARAM      1
#define W25Q_ERR_OVERFLOW   2
#define W25Q_ERR_TIMEOUT    3
#define W25Q_ERR_ID         4
#define W25Q_ERR_VERIFY     5

// 对外API
uint8_t W25Q_Init(void);
uint32_t W25Q_ReadID(void);
uint8_t W25Q_Read(uint32_t addr, uint8_t *buf, uint32_t len);
uint8_t W25Q_Write(uint32_t addr, const uint8_t *buf, uint32_t len);
uint8_t W25Q_EraseSector(uint32_t addr);

#endif
