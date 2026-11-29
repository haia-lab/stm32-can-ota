#include "at24c02.h"
#include "stm32f1xx_hal_i2c.h" // 补上I2C类型定义

// 外部I2C句柄，CubeMX生成
extern I2C_HandleTypeDef hi2c2;

// ==================== 硬件适配层 ====================
static uint8_t at24_i2c_write(uint8_t dev_addr, uint8_t mem_addr, const uint8_t *data, uint16_t len, uint32_t timeout)
{
    return HAL_I2C_Mem_Write(&hi2c2, dev_addr, mem_addr,
                             I2C_MEMADD_SIZE_8BIT, (uint8_t *)data, len, timeout);
}

static uint8_t at24_i2c_read(uint8_t dev_addr, uint8_t mem_addr, uint8_t *data, uint16_t len, uint32_t timeout)
{
    return HAL_I2C_Mem_Read(&hi2c2, dev_addr, mem_addr,
                            I2C_MEMADD_SIZE_8BIT, data, len, timeout);
}



// 等待芯片内部编程完成
static uint8_t at24_wait_ready(uint32_t timeout)
{
    uint32_t tick_start = HAL_GetTick();
    while (HAL_I2C_IsDeviceReady(&hi2c2, AT24C02_DEV_ADDR, 1, 1) != HAL_OK)
    {
        if (HAL_GetTick() - tick_start > timeout) return 1;
    }
    return 0;
}

// ==================== 核心协议层 ====================
static uint8_t at24_page_write(uint8_t addr, const uint8_t *buf, uint8_t len)
{
    if (at24_i2c_write(AT24C02_DEV_ADDR, addr, buf, len, 100) != HAL_OK)
    {
        return AT24C02_ERR_NACK;
    }
    return at24_wait_ready(10) ? AT24C02_ERR_NACK : AT24C02_OK;
}

// ==================== 业务接口层 ====================
uint8_t AT24C02_Init(void)
{
    return at24_wait_ready(50) ? AT24C02_ERR_NACK : AT24C02_OK;
}

uint8_t AT24C02_Read(uint8_t addr, uint8_t *buf, uint16_t len)
{
    if (buf == NULL || len == 0) return AT24C02_ERR_PARAM;
    if (addr + len > AT24C02_TOTAL_SIZE) return AT24C02_ERR_OVERFLOW;

    if (at24_i2c_read(AT24C02_DEV_ADDR, addr, buf, len, 100) != HAL_OK)
    {
        return AT24C02_ERR_NACK;
    }
    return AT24C02_OK;
}

uint8_t AT24C02_Write(uint8_t addr, const uint8_t *buf, uint16_t len)
{
    if (buf == NULL || len == 0) return AT24C02_ERR_PARAM;
    if (addr + len > AT24C02_TOTAL_SIZE) return AT24C02_ERR_OVERFLOW;

    uint8_t cur_addr = addr;
    const uint8_t *p_buf = buf;
    uint16_t remain_len = len;

    while (remain_len > 0)
    {
        uint8_t page_offset = cur_addr % AT24C02_PAGE_SIZE;
        uint8_t write_len = AT24C02_PAGE_SIZE - page_offset;
        if (write_len > remain_len) write_len = (uint8_t)remain_len;

        if (at24_page_write(cur_addr, p_buf, write_len) != AT24C02_OK)
        {
            return AT24C02_ERR_NACK;
        }

        cur_addr   += write_len;
        p_buf      += write_len;
        remain_len -= write_len;
    }
    return AT24C02_OK;
}

uint8_t AT24C02_Write_Verify(uint8_t addr, const uint8_t *buf, uint16_t len)
{
    uint8_t ret = AT24C02_Write(addr, buf, len);
    if (ret != AT24C02_OK) return ret;

    uint8_t tmp_buf[AT24C02_PAGE_SIZE];
    uint8_t cur_addr = addr;
    uint16_t remain_len = len;
    const uint8_t *p_src = buf;

    while (remain_len > 0)
    {
        uint8_t read_len = (remain_len > AT24C02_PAGE_SIZE) ? AT24C02_PAGE_SIZE : (uint8_t)remain_len;
        ret = AT24C02_Read(cur_addr, tmp_buf, read_len);
        if (ret != AT24C02_OK) return ret;

        for (uint8_t i = 0; i < read_len; i++)
        {
            if (tmp_buf[i] != p_src[i]) return AT24C02_ERR_VERIFY;
        }

        cur_addr += read_len;
        p_src += read_len;
        remain_len -= read_len;
    }
    return AT24C02_OK;
}
