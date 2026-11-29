#include "app_ota_confirm.h"
#include "cmsis_os.h"
#include <stdio.h>
#include <string.h>
#include "app_dbg.h"     /* 整行打印锁，避免与其它任务的日志交错 */

extern UART_HandleTypeDef huart2;

static uint16_t s_boot_flag = FLAG_NONE;
static uint8_t  s_fail_cnt  = 0;
static uint8_t  s_is_new_fw = 0;
static uint32_t s_boot_tick = 0;

/* 启动时读一次标志 */
void APP_OTA_Init(void)
{
    AT24C02_Read(EEPROM_FLAG_ADDR, (uint8_t *)&s_boot_flag, 2);
    AT24C02_Read(EEPROM_FAIL_CNT_ADDR, &s_fail_cnt, 1);

    s_boot_tick = HAL_GetTick();

    if (s_boot_flag == FLAG_UPGRADE_DONE)
    {
        s_is_new_fw = 1;
        DBG_SEND("[APP] New firmware first boot, confirming...\r\n", 45);
    }
    else if (s_boot_flag == FLAG_UPGRADE_READY || s_boot_flag == FLAG_RECEIVING)
    {
        /* 固件已收但没写完 / 写了一半 —— 说明上次升级异常中断 */
        DBG_SEND("[APP] WARNING: abnormal upgrade state\r\n", 38);
        uint16_t none = FLAG_NONE;
        AT24C02_Write(EEPROM_FLAG_ADDR, (uint8_t *)&none, 2);
    }

    char dbg[56];
    sprintf(dbg, "[APP] flag=0x%04X fail=%d new=%d\r\n",
            s_boot_flag, s_fail_cnt, s_is_new_fw);
    DBG_SEND(dbg, strlen(dbg));
}

uint8_t APP_OTA_IsNewFirmware(void)
{
    return s_is_new_fw;
}

/* 在 FreeRTOS 任务循环里调用（建议 1s 调一次即可） */
void APP_OTA_TaskConfirm(void)
{
    if (!s_is_new_fw) return;

    /* 观察期未到，先不确认 */
    if (HAL_GetTick() - s_boot_tick < APP_CONFIRM_DELAY_MS) return;

    /* 观察期满，清标志 + 清零失败计数 = 标记这版固件可运行 */
    uint16_t none = FLAG_NONE;
    uint8_t  zero = 0;
    AT24C02_Write(EEPROM_FLAG_ADDR, (uint8_t *)&none, 2);
    AT24C02_Write(EEPROM_FAIL_CNT_ADDR, &zero, 1);

    /* 同时清掉 Bootloader 设的"崩溃检测标记"：这次启动已经稳定跑满观察期，
     * 下次上电 Bootloader 不会再把它当作 APP 崩溃去做回滚。 */
    AT24C02_Write(EEPROM_APP_BOOT_MARK_ADDR, &zero, 1);

    s_is_new_fw = 0;

    DBG_SEND("[APP] Firmware confirmed, flag cleared\r\n", 40);
}
