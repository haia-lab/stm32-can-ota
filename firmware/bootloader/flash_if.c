#include "flash_if.h"

// ==================== 核心操作层 ====================
// 解锁Flash
static void flash_unlock(void)
{
    FLASH->KEYR = 0x45670123;
    FLASH->KEYR = 0xCDEF89AB;
}

// 锁定Flash
static void flash_lock(void)
{
    FLASH->CR |= FLASH_CR_LOCK;
}

// 等待操作完成
static uint8_t flash_wait_busy(uint32_t timeout)
{
    uint32_t tick = HAL_GetTick();
    while ((FLASH->SR & FLASH_SR_BSY) != 0)
    {
        if (HAL_GetTick() - tick > timeout) return 1;
    }
    return 0;
}

// 擦除单个页，地址必须1KB对齐
static uint8_t flash_erase_page(uint32_t page_addr)
{
    if (page_addr % FLASH_PAGE_SIZE != 0) return FLASH_ERR_ALIGN;
    
    flash_unlock();
    FLASH->CR |= FLASH_CR_PER;       // 页擦除模式
    FLASH->AR = page_addr;            // 设置页地址
    FLASH->CR |= FLASH_CR_STRT;       // 开始擦除
    
    uint8_t ret = flash_wait_busy(100);
    FLASH->CR &= ~FLASH_CR_PER;       // 关闭页擦除模式
    flash_lock();
    return ret ? FLASH_ERR_PROG : FLASH_OK;
}

// 半字写入，地址必须2字节对齐
static uint8_t flash_program_halfword(uint32_t addr, uint16_t data)
{
    flash_unlock();
    FLASH->CR |= FLASH_CR_PG;        // 编程模式
    
    *(volatile uint16_t *)addr = data;
    
    uint8_t ret = flash_wait_busy(50);
    FLASH->CR &= ~FLASH_CR_PG;        // 关闭编程模式
    flash_lock();
    
    if (*(volatile uint16_t *)addr != data) return FLASH_ERR_PROG;
    return ret ? FLASH_ERR_PROG : FLASH_OK;
}

// ==================== 业务接口层 ====================
/**
 * @brief  擦除整个App分区
 */
uint8_t FlashIF_EraseApp(void)
{
    uint32_t addr = APP_ADDR;
    uint8_t ret;
    
    while (addr < APP_ADDR + APP_MAX_SIZE)
    {
        ret = flash_erase_page(addr);
        if (ret != FLASH_OK) return ret;
        addr += FLASH_PAGE_SIZE;
    }
    return FLASH_OK;
}

/**
 * @brief  写入App分区，offset是相对于App起始地址的偏移
 */
uint8_t FlashIF_Write(uint32_t offset, const uint8_t *buf, uint32_t len)
{
    uint32_t abs_addr = APP_ADDR + offset;
    
    // 地址越界检查：绝对不能超出App分区
    if (abs_addr + len > APP_ADDR + APP_MAX_SIZE) return FLASH_ERR_ADDR;
    
    uint32_t i = 0;
    uint8_t ret;
    
    // 处理起始非半字对齐的单个字节（极少遇到，兼容处理）
    if ((abs_addr & 1) && len > 0)
    {
        uint16_t val = *(volatile uint8_t *)abs_addr;
        val |= ((uint16_t)buf[0]) << 8;
        ret = flash_program_halfword(abs_addr & ~1, val);
        if (ret != FLASH_OK) return ret;
        i++;
        abs_addr++;
    }
    
    // 主体半字写入
    while (i + 1 < len)
    {
        uint16_t data = buf[i] | ((uint16_t)buf[i+1] << 8);
        ret = flash_program_halfword(abs_addr, data);
        if (ret != FLASH_OK) return ret;
        i += 2;
        abs_addr += 2;
    }
    
    // 处理最后剩余的单个字节
    if (i < len)
    {
        uint16_t val = *(volatile uint8_t *)(abs_addr + 1);
        val <<= 8;
        val |= buf[i];
        ret = flash_program_halfword(abs_addr, val);
        if (ret != FLASH_OK) return ret;
    }
    
    return FLASH_OK;
}

/**
 * @brief  读取App分区
 */
uint8_t FlashIF_Read(uint32_t offset, uint8_t *buf, uint32_t len)
{
    uint32_t abs_addr = APP_ADDR + offset;
    if (abs_addr + len > APP_ADDR + APP_MAX_SIZE) return FLASH_ERR_ADDR;
    
    for (uint32_t i = 0; i < len; i++)
    {
        buf[i] = *(volatile uint8_t *)(abs_addr + i);
    }
    return FLASH_OK;
}
