/**
 * @file    modbus_app.c
 * @brief   Modbus 从站的业务绑定：把 OTA 状态、传感器值映射成保持寄存器
 */
#include "modbus_app.h"
#include "modbus_slave.h"
#include "modbus_port.h"

#include "main.h"
#include "cmsis_os.h"
#include "semphr.h"

#include "at24c02.h"
#include "app_ota_confirm.h"

/* ---------------- 与固件实际大小保持一致 ---------------- */
/* APP.bin 实际字节数（-O2 编译）。固件变大后需同步更新，仅用于寄存器上报。 */
#define MB_APP_SIZE_BYTES       23884u
#define MB_APP_VERSION          0x0103u   /* v1.3 */

/* ---------------- 外部依赖 ---------------- */
/* I2C2 总线锁（在 freertos.c 里创建，SHT30 与 AT24C02 共用） */
extern SemaphoreHandle_t i2c2Mutex;
/* 传感器任务维护的最新滤波值（在 freertos.c 里定义、在 vTaskSensor 里更新） */
extern volatile int16_t g_mb_temp_x100;
extern volatile int16_t g_mb_humi_x100;

/* ---------------- 寄存器表 ---------------- */
#define MB_REG_COUNT  (14u + MB_REG_TEST_COUNT)

static mb_reg_t   s_regs[MB_REG_COUNT];
static mb_slave_t s_slave;
static uint8_t    s_tx_buf[MB_MAX_ADU];

/* 寄存器下标（与 s_regs 的初始化顺序一一对应） */
enum
{
    IDX_STATUS = 0,
    IDX_VERSION,
    IDX_OTA_FLAG,
    IDX_FAIL_CNT,
    IDX_OFF_HI,
    IDX_OFF_LO,
    IDX_SEQ,
    IDX_SIZE_KB,
    IDX_SIZE_HI,
    IDX_SIZE_LO,
    IDX_TEMP,
    IDX_HUMI,
    IDX_UP_LO,
    IDX_UP_HI,
    IDX_TEST0 = 14
};

/* ---------------- I2C2 互斥 ---------------- */
static void i2c_lock(void)
{
    if (i2c2Mutex != NULL)
    {
        (void)xSemaphoreTake(i2c2Mutex, portMAX_DELAY);
    }
}

static void i2c_unlock(void)
{
    if (i2c2Mutex != NULL)
    {
        (void)xSemaphoreGive(i2c2Mutex);
    }
}

/* ---------------- 寄存器表初始化 ---------------- */
static void regs_init(void)
{
    uint16_t i;
    mb_reg_t *r = s_regs;

    for (i = 0u; i < MB_REG_COUNT; i++)
    {
        r[i].addr = 0u;
        r[i].value = 0u;
        r[i].rw = MB_REG_RO;
    }

    r[IDX_STATUS].addr   = MB_REG_STATUS;
    r[IDX_VERSION].addr  = MB_REG_VERSION;
    r[IDX_OTA_FLAG].addr = MB_REG_OTA_FLAG;
    r[IDX_FAIL_CNT].addr = MB_REG_FAIL_CNT;
    r[IDX_OFF_HI].addr   = MB_REG_RECV_OFF_HI;
    r[IDX_OFF_LO].addr   = MB_REG_RECV_OFF_LO;
    r[IDX_SEQ].addr      = MB_REG_RECV_SEQ;
    r[IDX_SIZE_KB].addr  = MB_REG_APP_SIZE_KB;
    r[IDX_SIZE_HI].addr  = MB_REG_APP_SIZE_HI;
    r[IDX_SIZE_LO].addr  = MB_REG_APP_SIZE_LO;
    r[IDX_TEMP].addr     = MB_REG_TEMP_X100;
    r[IDX_HUMI].addr     = MB_REG_HUMI_X100;
    r[IDX_UP_LO].addr    = MB_REG_UPTIME_LO;
    r[IDX_UP_HI].addr    = MB_REG_UPTIME_HI;

    for (i = 0u; i < MB_REG_TEST_COUNT; i++)
    {
        r[IDX_TEST0 + i].addr = (uint16_t)(MB_REG_TEST_BASE + i);
        r[IDX_TEST0 + i].rw = MB_REG_RW;
    }

    /* 固定值只在启动时写一次 */
    r[IDX_VERSION].value = MB_APP_VERSION;
    r[IDX_SIZE_KB].value = (uint16_t)(MB_APP_SIZE_BYTES / 1024u);
    r[IDX_SIZE_HI].value = (uint16_t)((MB_APP_SIZE_BYTES >> 16) & 0xFFFFu);
    r[IDX_SIZE_LO].value = (uint16_t)(MB_APP_SIZE_BYTES & 0xFFFFu);
}

/* ---------------- 从 EEPROM / RAM 刷新寄存器 ---------------- */
static void refresh(void)
{
    uint16_t flag = FLAG_NONE;
    uint8_t  fail = 0u;
    uint32_t off  = 0u;
    uint16_t seq  = 0u;
    uint32_t sec;

    i2c_lock();
    (void)AT24C02_Read(EEPROM_FLAG_ADDR, (uint8_t *)&flag, 2u);
    (void)AT24C02_Read(EEPROM_FAIL_CNT_ADDR, &fail, 1u);
    (void)AT24C02_Read(EEPROM_RECV_OFFSET_ADDR, (uint8_t *)&off, 4u);
    (void)AT24C02_Read(EEPROM_RECV_SEQ_ADDR, (uint8_t *)&seq, 2u);
    i2c_unlock();

    /* 状态位：bit0 运行中、bit1 升级中、bit2 有有效 APP（能跑到这里就说明 APP 有效） */
    s_regs[IDX_STATUS].value = (uint16_t)(0x0001u | 0x0004u |
                                          ((flag == FLAG_RECEIVING) ? 0x0002u : 0x0000u));
    s_regs[IDX_OTA_FLAG].value = flag;
    s_regs[IDX_FAIL_CNT].value = fail;
    s_regs[IDX_OFF_HI].value = (uint16_t)((off >> 16) & 0xFFFFu);
    s_regs[IDX_OFF_LO].value = (uint16_t)(off & 0xFFFFu);
    s_regs[IDX_SEQ].value = seq;

    s_regs[IDX_TEMP].value = (uint16_t)g_mb_temp_x100;
    s_regs[IDX_HUMI].value = (uint16_t)g_mb_humi_x100;

    sec = HAL_GetTick() / 1000u;
    s_regs[IDX_UP_LO].value = (uint16_t)(sec & 0xFFFFu);
    s_regs[IDX_UP_HI].value = (uint16_t)((sec >> 16) & 0xFFFFu);
}

/* ---------------- 串口接收回调（中断上下文） ---------------- */
static void on_byte(uint8_t byte, uint32_t now_us)
{
    mb_rx_byte(&s_slave, byte, now_us);
}

/* ---------------- 初始化 ---------------- */
void ModbusApp_Init(void)
{
    regs_init();
    mb_init(&s_slave, 1u, s_regs, (uint16_t)MB_REG_COUNT);
    ModbusPort_Init(on_byte);
    refresh();
}

/* ---------------- 任务 ---------------- */
void ModbusApp_Task(void const *argument)
{
    uint32_t last_refresh = 0u;

    (void)argument;

    for (;;)
    {
        uint16_t n = mb_poll(&s_slave, ModbusPort_NowUs(), s_tx_buf, (uint16_t)sizeof(s_tx_buf));
        if (n != 0u)
        {
            ModbusPort_Send(s_tx_buf, n);
        }

        {
            uint32_t now = HAL_GetTick();
            if ((uint32_t)(now - last_refresh) >= 1000u)
            {
                last_refresh = now;
                refresh();
            }
        }

        osDelay(1);
    }
}
