#ifndef __APP_SENSOR_LOG_H
#define __APP_SENSOR_LOG_H

#include "main.h"
#include "w25q64.h"
#include <stdint.h>

/* ==================== SHT30 温湿度传感器（I2C2: PB10/PB11） ==================== */
/* ADDR 引脚接地 → 0x44；接 VCC → 0x45。下面按 8 位地址写法左移一位 */
#define SHT30_I2C_ADDR       (0x44 << 1)

typedef struct {
    int16_t temp_x100;      /* 温度 ×100，例如 2350 表示 23.50℃ */
    int16_t humi_x100;      /* 湿度 ×100，例如 4520 表示 45.20 %RH */
    uint8_t valid;          /* 1 = 本次数据通过 CRC 校验 */
} Sht30Data_t;

uint8_t SHT30_Init(void);                  /* 0=成功 */
uint8_t SHT30_Read(Sht30Data_t *out);      /* 0=成功，非0见实现内注释 */

/* ==================== 滑动窗口滤波 ==================== */
#define FILTER_MAX_WINDOW   16

typedef struct {
    int32_t buf[FILTER_MAX_WINDOW];
    uint8_t idx;
    uint8_t cnt;
    uint8_t window;
} Filter_t;

void    Filter_Init(Filter_t *f, uint8_t window);
int16_t Filter_Push(Filter_t *f, int16_t sample);
int16_t Filter_Get(const Filter_t *f);

/* ==================== W25Q64 环形日志 ==================== */
/* W25Q 布局：
 *   0x000000 ~ 0x007FFF  新固件缓存区（32KB，Bootloader 使用）
 *   0x008000 ~ 0x00FFFF  旧固件备份区（32KB，Bootloader 使用）
 *   0x010000 ~ 0x01FFFF  运行日志区（64KB，本模块使用）
 *
 * 一条记录 8 字节：tick(4) + 温度(2) + 湿度(2)
 * 每扇区 512 条，16 个扇区循环覆盖 = 8192 条
 * 按每 5 秒一条计，可覆盖约 11.4 小时
 */
#define LOG_BASE_ADDR        0x00010000UL
#define LOG_SECTOR_COUNT     16
#define LOG_SECTOR_SIZE      W25Q_SECTOR_SIZE
#define LOG_RECORD_SIZE      8
#define LOG_RECS_PER_SECTOR  (LOG_SECTOR_SIZE / LOG_RECORD_SIZE)
#define LOG_AREA_SIZE        (LOG_SECTOR_COUNT * LOG_SECTOR_SIZE)

typedef struct {
    uint32_t tick_sec;      /* 上电后经过的秒数 */
    int16_t  temp_x100;     /* 温度 ×100 */
    int16_t  humi_x100;     /* 湿度 ×100 */
} LogRecord_t;

uint8_t  AppLog_Init(void);                                   /* 上电恢复写指针 */
uint8_t  AppLog_Append(const LogRecord_t *rec);               /* 追加一条，0=成功 */
uint8_t  AppLog_ReadLatest(LogRecord_t *out, uint16_t n_back); /* n_back=0 读最新一条 */
uint32_t AppLog_GetWriteOffset(void);                          /* 当前写偏移（字节） */

/* 回读自检周期：正常 60000（60 秒）；验证掉电恢复时临时 10000 */
#define LOG_REPORT_PERIOD_MS   60000UL

/* ==================== 环形覆盖自测 ==================== */
/* 1 = 上电后一次性灌入 LOG_SELFTEST_COUNT 条假记录，验证写满一圈自动回绕 + 扇区擦除
 *     （约 17 秒，会覆盖日志区真实数据）
 * 0 = 正常固件，必须为 0 */
#define LOG_SELFTEST_ENABLE   0
#define LOG_SELFTEST_COUNT    8300

void     AppLog_Reset(void);            /* 强制写指针归零（自测用） */
uint32_t AppLog_GetWrapCount(void);     /* 回绕圈数 */
uint32_t AppLog_GetEraseCount(void);    /* 扇区擦除次数 */

#endif /* __APP_SENSOR_LOG_H */
