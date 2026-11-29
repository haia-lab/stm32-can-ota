#include "app_sensor_log.h"
#include "i2c.h"
#include "at24c02.h"
#include "app_dbg.h"
#include "cmsis_os.h"
#include <string.h>

extern I2C_HandleTypeDef hi2c2;

/* I2C2 总线互斥量：SHT30 和 AT24C02 挂在同一条总线上，必须串行访问。
 * 该信号量在 freertos.c 的 MX_FREERTOS_Init() 里创建。 */
extern SemaphoreHandle_t i2c2Mutex;

static void i2c_lock(void)
{
    if (i2c2Mutex != NULL)
    {
        xSemaphoreTake(i2c2Mutex, portMAX_DELAY);
    }
}

static void i2c_unlock(void)
{
    if (i2c2Mutex != NULL)
    {
        xSemaphoreGive(i2c2Mutex);
    }
}

/* 任务上下文里用 osDelay 主动让出 CPU，调度器没跑时退回 HAL_Delay */
static void delay_ms(uint32_t ms)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
    {
        osDelay(ms);
    }
    else
    {
        HAL_Delay(ms);
    }
}

/* ==================== SHT30 驱动 ==================== */

/* SHT3x 数据手册：CRC-8 多项式 0x31，初值 0xFF，不反射，不异或输出 */
static uint8_t sht30_crc8(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0xFF;
    uint8_t i, b;

    for (i = 0; i < len; i++)
    {
        crc ^= data[i];
        for (b = 0; b < 8; b++)
        {
            if (crc & 0x80U)
            {
                crc = (uint8_t)((crc << 1) ^ 0x31U);
            }
            else
            {
                crc = (uint8_t)(crc << 1);
            }
        }
    }
    return crc;
}

/* 实测得到的从机地址（0x44 或 0x45，取决于 ADDR 引脚），Init 时自动探测 */
static uint16_t s_sht30_addr = SHT30_I2C_ADDR;

uint8_t SHT30_Init(void)
{
    uint8_t cmd[2] = {0x30, 0xA2};   /* 软复位，执行时间典型 1ms、最大 10ms */

    i2c_lock();

    if (HAL_I2C_Master_Transmit(&hi2c2, (0x44 << 1), cmd, 2, 50) == HAL_OK)
    {
        s_sht30_addr = (0x44 << 1);         /* ADDR 接地 */
    }
    else if (HAL_I2C_Master_Transmit(&hi2c2, (0x45 << 1), cmd, 2, 50) == HAL_OK)
    {
        s_sht30_addr = (0x45 << 1);         /* ADDR 接 VCC */
    }
    else
    {
        i2c_unlock();
        return 1;   /* 两个地址都无应答：传感器没接 */
    }

    i2c_unlock();

    delay_ms(10);

    {
        char msg[32];
        int  n = sprintf(msg, "[SENSOR] addr=0x%02X\r\n", (unsigned int)(s_sht30_addr >> 1));
        DBG_SEND(msg, (uint32_t)n);
    }

    return 0;
}

/* 返回值：
 *   0 成功
 *   1 参数错误
 *   2 启动测量命令发送失败（NACK / 总线忙）
 *   3 读取结果失败
 *   4 温度 CRC 错误
 *   5 湿度 CRC 错误
 */
uint8_t SHT30_Read(Sht30Data_t *out)
{
    uint8_t  cmd[2] = {0x24, 0x00};  /* 单次测量：高重复性、时钟拉伸关闭（配合下方 delay） */
    uint8_t  rx[6]  = {0};
    uint16_t raw_t, raw_h;

    if (out == NULL) return 1;

    out->valid = 0;

    i2c_lock();
    if (HAL_I2C_Master_Transmit(&hi2c2, s_sht30_addr, cmd, 2, 50) != HAL_OK)
    {
        i2c_unlock();
        return 2;
    }
    i2c_unlock();

    delay_ms(20);   /* 高重复性测量最长 15ms，留 5ms 余量 */
    i2c_lock();
    if (HAL_I2C_Master_Receive(&hi2c2, (uint16_t)(s_sht30_addr | 0x01U), rx, 6, 50) != HAL_OK)
    {
        i2c_unlock();
        return 3;
    }
    i2c_unlock();

    if (sht30_crc8(&rx[0], 2) != rx[2]) return 4;
    if (sht30_crc8(&rx[3], 2) != rx[5]) return 5;

    raw_t = ((uint16_t)rx[0] << 8) | rx[1];
    raw_h = ((uint16_t)rx[3] << 8) | rx[4];

    /* 手册公式：T = -45 + 175 * raw / (2^16 - 1)；RH = 100 * raw / (2^16 - 1)
     * 全部用整数运算，结果放大 100 倍存 int16，避免浮点库开销 */
    out->temp_x100 = (int16_t)(-4500 + (int32_t)17500 * (int32_t)raw_t / 65535);
    out->humi_x100 = (int16_t)((int32_t)10000 * (int32_t)raw_h / 65535);
    out->valid     = 1;

    return 0;
}

/* ==================== 滑动窗口滤波 ==================== */

void Filter_Init(Filter_t *f, uint8_t window)
{
    if (f == NULL) return;

    f->idx = 0;
    f->cnt = 0;
    f->window = (window == 0 || window > FILTER_MAX_WINDOW) ? FILTER_MAX_WINDOW : window;

    memset(f->buf, 0, sizeof(f->buf));
}

int16_t Filter_Push(Filter_t *f, int16_t sample)
{
    int32_t sum = 0;
    uint8_t i;

    if (f == NULL || f->window == 0) return sample;

    f->buf[f->idx] = sample;                    /* 覆盖最旧的一个 */
    f->idx = (uint8_t)((f->idx + 1) % f->window);
    if (f->cnt < f->window) f->cnt++;

    for (i = 0; i < f->cnt; i++)
    {
        sum += f->buf[i];
    }
    return (int16_t)(sum / (int32_t)f->cnt);
}

int16_t Filter_Get(const Filter_t *f)
{
    int32_t sum = 0;
    uint8_t i;

    if (f == NULL || f->cnt == 0) return 0;

    for (i = 0; i < f->cnt; i++)
    {
        sum += f->buf[i];
    }
    return (int16_t)(sum / (int32_t)f->cnt);
}

/* ==================== W25Q 环形日志 ==================== */

/* 写指针存在 AT24C02 的 0x20~0x23（4 字节），避开 Bootloader 已用的 0x00~0x16 */
#define LOG_PTR_EEPROM_ADDR   0x20
/* 每写 128 条同步一次指针：掉电最多丢 128 条（约 10 分钟数据），
 * 换算成 EEPROM 写次数是 8192/128 = 64 次/圈，寿命可忽略 */
#define LOG_PTR_SAVE_EVERY    128

static uint32_t s_write_off  = 0;   /* 相对 LOG_BASE_ADDR 的字节偏移 */
static uint32_t s_total      = 0;   /* 本次上电写过的条数（仅统计） */
static uint16_t s_since_save = 0;
static uint32_t s_wrap_count  = 0;  /* 写满一圈回绕的次数 */
static uint32_t s_erase_count = 0;  /* 扇区擦除次数 */

uint8_t AppLog_Init(void)
{
    uint32_t ptr = 0;
    uint8_t  probe[LOG_RECORD_SIZE];
    uint8_t  i;
    uint8_t  k;
    uint8_t  blank;

    i2c_lock();
    AT24C02_Read(LOG_PTR_EEPROM_ADDR, (uint8_t *)&ptr, 4);
    i2c_unlock();

    if (ptr >= LOG_AREA_SIZE)
    {
        ptr = 0;
    }
    ptr -= (ptr % LOG_RECORD_SIZE);          /* 对齐到记录边界 */

    /* 指针可能落后于实际数据（最多落后 LOG_PTR_SAVE_EVERY 条），
     * 所以从 ptr 往后逐条找第一个全 0xFF 的位置作为续写点。
     * 正常情况下第一次探测就是空位（掉电没丢记录）；
     * 指针落后 1~3 条时也能接上，不会误判成"扇区已满"而清零。 */
    if ((ptr % LOG_SECTOR_SIZE) != 0)
    {
        blank = 0;

        for (i = 0; i < LOG_PTR_SAVE_EVERY; i++)
        {
            if ((ptr % LOG_SECTOR_SIZE) == 0)
            {
                blank = 1;      /* 走到扇区边界，Append 会先擦除，直接从这里写 */
                break;
            }

            W25Q_Read(LOG_BASE_ADDR + ptr, probe, LOG_RECORD_SIZE);

            blank = 1;
            for (k = 0; k < LOG_RECORD_SIZE; k++)
            {
                if (probe[k] != 0xFF)
                {
                    blank = 0;
                    break;
                }
            }

            if (blank)
            {
                break;          /* 找到空位 */
            }

            ptr += LOG_RECORD_SIZE;
        }

        if (!blank)
        {
            ptr -= (ptr % LOG_SECTOR_SIZE);   /* 连续 4 条都是满的，保守回退到扇区头 */
        }
    }

    s_write_off  = ptr;
    s_total      = 0;
    s_since_save = 0;

    return 0;
}

uint8_t AppLog_Append(const LogRecord_t *rec)
{
    uint8_t  buf[LOG_RECORD_SIZE];
    uint32_t addr;

    if (rec == NULL) return 1;

    /* 指向扇区首地址时先擦除：W25Q 只能 1→0 编程，不擦会写失败 */
    if ((s_write_off % LOG_SECTOR_SIZE) == 0)
    {
        if (W25Q_EraseSector(LOG_BASE_ADDR + s_write_off) != W25Q_OK)
        {
            return 2;
        }
        s_erase_count++;
    }

    addr = LOG_BASE_ADDR + s_write_off;
    memcpy(buf, rec, LOG_RECORD_SIZE);

    if (W25Q_Write(addr, buf, LOG_RECORD_SIZE) != W25Q_OK)
    {
        return 3;
    }

    s_write_off += LOG_RECORD_SIZE;
    s_total++;

    if (s_write_off >= LOG_AREA_SIZE)
    {
        s_write_off = 0;        /* 写完一圈，回到起点覆盖最旧数据 */
        s_wrap_count++;
    }

    if (++s_since_save >= LOG_PTR_SAVE_EVERY)
    {
        s_since_save = 0;
        i2c_lock();
        AT24C02_Write(LOG_PTR_EEPROM_ADDR, (uint8_t *)&s_write_off, 4);
        i2c_unlock();
    }

    return 0;
}

uint8_t AppLog_ReadLatest(LogRecord_t *out, uint16_t n_back)
{
    uint32_t off;

    if (out == NULL) return 1;

    if (s_write_off < (uint32_t)LOG_RECORD_SIZE * ((uint32_t)n_back + 1U))
    {
        return 2;               /* 回退超过已有数据量 */
    }

    off = s_write_off - (uint32_t)LOG_RECORD_SIZE * ((uint32_t)n_back + 1U);

    if (W25Q_Read(LOG_BASE_ADDR + off, (uint8_t *)out, LOG_RECORD_SIZE) != W25Q_OK)
    {
        return 3;
    }
    return 0;
}

uint32_t AppLog_GetWriteOffset(void)
{
    return s_write_off;
}

void AppLog_Reset(void)
{
    s_write_off   = 0;
    s_total       = 0;
    s_since_save  = 0;
    s_wrap_count  = 0;
    s_erase_count = 0;

    i2c_lock();
    AT24C02_Write(LOG_PTR_EEPROM_ADDR, (uint8_t *)&s_write_off, 4);
    i2c_unlock();
}

uint32_t AppLog_GetWrapCount(void)
{
    return s_wrap_count;
}

uint32_t AppLog_GetEraseCount(void)
{
    return s_erase_count;
}
