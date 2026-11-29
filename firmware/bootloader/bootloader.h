#ifndef __BOOTLOADER_H
#define __BOOTLOADER_H

#include "main.h"
#include <stdint.h>
#include "string.h"
#include "stdio.h"
#include "usart.h"
#include "stm32f1xx_hal_i2c.h"
#include "stm32f1xx_hal_crc.h"

#include "spi.h"

#include "at24c02.h"
#include "w25q64.h"
#include "flash_if.h"
#include "can_drv.h"

// 地址分区定义
#define BOOTLOADER_ADDR     0x08000000
#define APP_ADDR            0x08008000
#define APP_MAX_SIZE        0x8000

#define W25Q_NEW_FW_ADDR    0x00000000  // 新固件缓存区
#define W25Q_BACKUP_ADDR    0x00008000  // 旧固件备份区，偏移32KB

// 升级标志定义
#define FLAG_NONE           0x0000
#define FLAG_UPGRADE_READY  0xAAAA
#define FLAG_UPGRADE_DONE   0x5555
#define FLAG_RECEIVING      0xBBBB      // 升级进行中、断点续传标记

#define MAX_FAIL_CNT        3

// AT24C02 存储地址分配
#define EEPROM_FLAG_ADDR        0x00    // g_upgrade_flag uint16_t (2B)
#define EEPROM_FAIL_CNT_ADDR    0x02    // g_fail_cnt     uint8_t  (1B)
#define EEPROM_RECV_OFFSET_ADDR 0x10    // rec_offset     uint32_t (4B)
#define EEPROM_RECV_SEQ_ADDR    0x14    // expect_seq     uint16_t (2B)
#define EEPROM_BACKUP_VALID_ADDR  0x16    // uint8_t  备份是否有效
#define EEPROM_APP_BOOT_MARK_ADDR 0x18    // uint8_t  APP 崩溃检测标记
#define APP_BOOT_MARK             0x5A    // 跳转前写入，APP confirm 时清除
// CRC相关
#define FW_CRC_LEN          4


// 调试日志总开关：1 = 输出详细流程日志（握手细节、接收进度、空闲帧内容）
//                 0 = 静音，只保留启动/标志/CRC/写入/异常等关键日志（演示/量产用 0）
#define OTA_DEBUG_ENABLE    1

#if OTA_DEBUG_ENABLE
#define OTA_LOG(fmt, ...)  do { \
    char buf[64]; \
    int len = sprintf(buf, fmt, ##__VA_ARGS__); \
    HAL_UART_Transmit(&huart2, (uint8_t*)buf, len, 100); \
} while(0)
#else
#define OTA_LOG(fmt, ...)  ((void)0)
#endif



// 协议说明：
// 握手帧0x01：命令(1B) + 固件长度(4B)
// 结束帧0x06：命令(1B) + CRC32(4B)

// 状态机枚举
typedef enum {
    STATE_INIT = 0,     // 上电初始化
    STATE_IDLE,         // 待机检测
    STATE_HANDSHAKE,    // 升级握手
    STATE_RECEIVE,      // 固件接收
    STATE_WRITE,        // 写入片内Flash
    STATE_ROLLBACK,     // 异常回滚
    STATE_JUMP          // 跳转App
} boot_state_t;

// 全局函数
void Bootloader_Main(void);

#endif
