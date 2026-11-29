#include "w25q64.h"

extern SPI_HandleTypeDef hspi1;

// ==================== 硬件适配层 ====================
static void w25q_cs_low(void)
{
    HAL_GPIO_WritePin(SPI_FLASH_CS_GPIO_Port, SPI_FLASH_CS_Pin, GPIO_PIN_RESET);
}

static void w25q_cs_high(void)
{
    HAL_GPIO_WritePin(SPI_FLASH_CS_GPIO_Port, SPI_FLASH_CS_Pin, GPIO_PIN_SET);
}

static uint8_t w25q_spi_rw(uint8_t tx_data)
{
    uint8_t rx_data;
    HAL_SPI_TransmitReceive(&hspi1, &tx_data, &rx_data, 1, 100);
    return rx_data;
}

// ==================== 核心指令层 ====================
// 写使能：所有写/擦除操作前必须调用
static void w25q_write_enable(void)
{
    w25q_cs_low();
    w25q_spi_rw(0x06);
    w25q_cs_high();
}

// 等待忙完成
static uint8_t w25q_wait_busy(uint32_t timeout)
{
    uint32_t tick_start = HAL_GetTick();
    w25q_cs_low();
    w25q_spi_rw(0x05); // 读状态寄存器1
    while (w25q_spi_rw(0xFF) & 0x01)
    {
        if (HAL_GetTick() - tick_start > timeout)
        {
            w25q_cs_high();
            return W25Q_ERR_TIMEOUT;
        }
    }
    w25q_cs_high();
    return W25Q_OK;
}

// 读芯片ID
uint32_t W25Q_ReadID(void)
{
    uint32_t id = 0;
    w25q_cs_low();
    w25q_spi_rw(0x9F);
    id |= (uint32_t)w25q_spi_rw(0xFF) << 16;
    id |= (uint32_t)w25q_spi_rw(0xFF) << 8;
    id |= w25q_spi_rw(0xFF);
    w25q_cs_high();
    return id;
}

// 读数据：任意地址任意长度，无页限制
uint8_t W25Q_Read(uint32_t addr, uint8_t *buf, uint32_t len)
{
    if (buf == NULL || len == 0) return W25Q_ERR_PARAM;
    if (addr + len > W25Q_TOTAL_SIZE) return W25Q_ERR_OVERFLOW;

    w25q_cs_low();
    w25q_spi_rw(0x03); // 普通读指令
    w25q_spi_rw((addr >> 16) & 0xFF);
    w25q_spi_rw((addr >> 8) & 0xFF);
    w25q_spi_rw(addr & 0xFF);
    for (uint32_t i = 0; i < len; i++)
    {
        buf[i] = w25q_spi_rw(0xFF);
    }
    w25q_cs_high();
    return W25Q_OK;
}

// 单页编程：上层保证不跨页
static uint8_t w25q_page_program(uint32_t addr, const uint8_t *buf, uint16_t len)
{
    w25q_write_enable();
    w25q_cs_low();
    w25q_spi_rw(0x02); // 页编程指令
    w25q_spi_rw((addr >> 16) & 0xFF);
    w25q_spi_rw((addr >> 8) & 0xFF);
    w25q_spi_rw(addr & 0xFF);
    for (uint16_t i = 0; i < len; i++)
    {
        w25q_spi_rw(buf[i]);
    }
    w25q_cs_high();
    return w25q_wait_busy(100);
}

// 扇区擦除：地址必须4KB对齐
uint8_t W25Q_EraseSector(uint32_t addr)
{
    if (addr % W25Q_SECTOR_SIZE != 0) return W25Q_ERR_PARAM;
    if (addr >= W25Q_TOTAL_SIZE) return W25Q_ERR_OVERFLOW;

    w25q_write_enable();
    w25q_cs_low();
    w25q_spi_rw(0x20); // 扇区擦除指令
    w25q_spi_rw((addr >> 16) & 0xFF);
    w25q_spi_rw((addr >> 8) & 0xFF);
    w25q_spi_rw(addr & 0xFF);
    w25q_cs_high();
    return w25q_wait_busy(500);
}

// ==================== 业务接口层 ====================
uint8_t W25Q_Init(void)
{
    uint32_t id = W25Q_ReadID();
    if (id != W25Q_ID) return W25Q_ERR_ID;
    return W25Q_OK;
}

// 自动分页写入
uint8_t W25Q_Write(uint32_t addr, const uint8_t *buf, uint32_t len)
{
    if (buf == NULL || len == 0) return W25Q_ERR_PARAM;
    if (addr + len > W25Q_TOTAL_SIZE) return W25Q_ERR_OVERFLOW;

    uint32_t cur_addr = addr;
    const uint8_t *p_buf = buf;
    uint32_t remain_len = len;

    while (remain_len > 0)
    {
        uint16_t page_offset = cur_addr % W25Q_PAGE_SIZE;
        uint16_t write_len = W25Q_PAGE_SIZE - page_offset;
        if (write_len > remain_len) write_len = (uint16_t)remain_len;

        if (w25q_page_program(cur_addr, p_buf, write_len) != W25Q_OK)
        {
            return W25Q_ERR_TIMEOUT;
        }

        cur_addr   += write_len;
        p_buf      += write_len;
        remain_len -= write_len;
    }
    return W25Q_OK;
}
