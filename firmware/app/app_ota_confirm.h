#ifndef __APP_OTA_CONFIRM_H
#define __APP_OTA_CONFIRM_H

#include "main.h"
#include "at24c02.h"

/* 与 Bootloader 完全一致，不许改动 */
#define EEPROM_FLAG_ADDR        0x00
#define EEPROM_FAIL_CNT_ADDR    0x02
#define EEPROM_RECV_OFFSET_ADDR 0x10
#define EEPROM_RECV_SEQ_ADDR    0x14
#define EEPROM_BACKUP_VALID_ADDR 0x16
#define EEPROM_APP_BOOT_MARK_ADDR 0x18   // Bootloader 跳转前写的"崩溃检测标记"(1B)
#define APP_BOOT_MARK            0x5A

#define FLAG_NONE           0x0000
#define FLAG_UPGRADE_READY  0xAAAA
#define FLAG_UPGRADE_DONE   0x5555
#define FLAG_RECEIVING      0xBBBB

/* 观察期：确认新固件稳定运行的时长（ms） */
#define APP_CONFIRM_DELAY_MS    5000

void APP_OTA_Init(void);        /* 启动时调用，读标志 */
uint8_t APP_OTA_IsNewFirmware(void);   /* 1=本次是新固件首次运行 */
void APP_OTA_TaskConfirm(void);        /* 在任务里调，观察期满后清标志 */

#endif
