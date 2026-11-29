#include "bootloader.h"
#include "can.h"        // 访问 hcan，用于读取 CAN 错误状态寄存器 ESR

#define BUF_SIZE    256    // 分块读写缓冲区大小，平衡速度和栈占用
extern CAN_HandleTypeDef hcan;
extern CRC_HandleTypeDef hcrc;
// 外部I2C句柄，CubeMX生成
extern I2C_HandleTypeDef hi2c2;

static boot_state_t cur_state = STATE_INIT;
static uint16_t g_upgrade_flag = FLAG_NONE;
static uint8_t g_fail_cnt = 0;

static uint32_t g_fw_total_len = 0;    // 固件总长度，握手时保存
static uint16_t g_fw_crc16 = 0;        // 新固件 CRC32 低 16 位（0 = 工具端未携带，跳过幂等检查）

// ===== 断点续传全局变量 =====
static uint32_t rec_offset = 0;
static uint16_t expect_seq = 0;

static uint32_t g_fw_crc_expect = 0;   // 上位机下发的期望CRC

// ========== CRC32 查表法相关（移到最前面，解决未定义报错） ==========
static uint32_t crc32_table[256];
static uint8_t crc_table_inited = 0;
static void crc32_table_init(void);
static uint32_t calc_w25q_fw_crc(uint32_t w25q_addr, uint32_t fw_len);
static uint32_t calc_flash_crc(uint32_t flash_addr, uint32_t fw_len);
// ========================================================================


// ==================== 状态处理函数声明 ====================
static void state_init_handle(void);
static void state_idle_handle(void);
static void state_handshake_handle(void);
static void state_receive_handle(void);
static void state_write_handle(void);
static void state_rollback_handle(void);
static void state_jump_handle(void);


// ==================== Bootloader 主入口 ====================
void Bootloader_Main(void)
{
    while (1)
    {
        // 每个循环必喂看门狗（后续开启IWDG后启用）
        // HAL_IWDG_Refresh(&hiwdg);

        switch (cur_state)
        {
            case STATE_INIT:
                state_init_handle();
                break;

            case STATE_IDLE:
                state_idle_handle();
                break;

            case STATE_HANDSHAKE:
                state_handshake_handle();
                break;

            case STATE_RECEIVE:
                state_receive_handle();
                break;

            case STATE_WRITE:
                state_write_handle();
                break;

            case STATE_ROLLBACK:
                state_rollback_handle();
                break;

            case STATE_JUMP:
                state_jump_handle();
                break;

            default:
                cur_state = STATE_IDLE;
                break;
        }
    }
}

// ==================== 各状态实现（先搭骨架，后续填充） ====================

static void state_init_handle(void)
{
    // 测试用：上电强制清空所有升级状态，确保走全新流程
    #define FORCE_CLEAR_FLAG 0  // 测试完改成0
    #if FORCE_CLEAR_FLAG
    g_upgrade_flag = FLAG_NONE;
    g_fail_cnt = 0;
    rec_offset = 0;
    expect_seq = 0;
    AT24C02_Write(EEPROM_FLAG_ADDR, (uint8_t*)&g_upgrade_flag, 2);
    AT24C02_Write(EEPROM_FAIL_CNT_ADDR, &g_fail_cnt, 1);
    #endif


    // 必须放在最前面：初始化CAN驱动（配置滤波器、启动外设）
    CanDrv_Init();

    // 1. 打印启动日志
    HAL_UART_Transmit(&huart2, (uint8_t*)"[BOOT] Bootloader Start\r\n", 24, 100);

    // 2. 从AT24C02读取升级标志、失败计数
    AT24C02_Read(EEPROM_FLAG_ADDR, (uint8_t*)&g_upgrade_flag, 2);
    AT24C02_Read(EEPROM_FAIL_CNT_ADDR, &g_fail_cnt, 1);
	
	 if(g_fail_cnt > MAX_FAIL_CNT) g_fail_cnt = 0;

    // 3. 标志合法性校验：非法值直接清为FLAG_NONE
    if (g_upgrade_flag != FLAG_NONE &&
        g_upgrade_flag != FLAG_UPGRADE_READY &&
        g_upgrade_flag != FLAG_UPGRADE_DONE &&
        g_upgrade_flag != FLAG_RECEIVING)
    {
        g_upgrade_flag = FLAG_NONE;
        g_fail_cnt = 0;
        AT24C02_Write(EEPROM_FLAG_ADDR, (uint8_t*)&g_upgrade_flag, 2);
        AT24C02_Write(EEPROM_FAIL_CNT_ADDR, &g_fail_cnt, 1);
        HAL_UART_Transmit(&huart2, (uint8_t*)"[BOOT] Flag invalid, clear\r\n", 28, 100);
    }

    // 打印启动参数
    char boot_buf[64];
    int len = sprintf(boot_buf, "[BOOT] Flag: 0x%04X, FailCnt: %d\r\n", g_upgrade_flag, g_fail_cnt);
    HAL_UART_Transmit(&huart2, (uint8_t*)boot_buf, len, 100);

    // ========== CRC32 对齐测试 ==========
    uint8_t test_data[] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08};
    uint32_t crc_val;

    crc32_table_init();
    crc_val = 0xFFFFFFFF;
    for(int i = 0; i < sizeof(test_data); i++)
    {
        crc_val = (crc_val >> 8) ^ crc32_table[(crc_val ^ test_data[i]) & 0xFF];
    }
    crc_val = ~crc_val;

    char crc_buf[48];
    int crc_len = sprintf(crc_buf, "[TEST] CRC32: 0x%08X\r\n", crc_val);
    HAL_UART_Transmit(&huart2, (uint8_t*)crc_buf, crc_len, 100);

    // 4. 优先级1：失败计数达到阈值，直接进入回滚
    if(g_fail_cnt >= MAX_FAIL_CNT)
    {
        HAL_UART_Transmit(&huart2, (uint8_t*)"[BOOT] Reach max fail count, rollback\r\n", 40, 100);
        cur_state = STATE_ROLLBACK;
        return;
    }

    // 4.5 优先级1.5：APP 崩溃检测
    // Bootloader 在"新固件首次跳转"前会写一个跳跃标记，
    // APP 稳定运行到观察期满（confirm）才清除它。
    // 这里如果还能读到标记，说明上次跳过去的 APP 从未确认存活 —— 崩了，回滚。
    {
        uint8_t boot_mark = 0;
        AT24C02_Read(EEPROM_APP_BOOT_MARK_ADDR, &boot_mark, 1);

        if (boot_mark == APP_BOOT_MARK)
        {
            uint8_t backup_valid = 0;
            AT24C02_Read(EEPROM_BACKUP_VALID_ADDR, &backup_valid, 1);

            if (backup_valid == 1)
            {
                HAL_UART_Transmit(&huart2, (uint8_t*)"[BOOT] App crashed last boot, rollback\r\n", 40, 100);
                cur_state = STATE_ROLLBACK;
            }
            else
            {
                /* 没有备份可回滚：清掉标记，停在待机等工具端推固件 */
                uint8_t clr = 0;
                AT24C02_Write(EEPROM_APP_BOOT_MARK_ADDR, &clr, 1);
                HAL_UART_Transmit(&huart2, (uint8_t*)"[BOOT] App crashed, no backup, stay idle\r\n", 42, 100);
                cur_state = STATE_IDLE;
            }
            return;
        }
    }

    // 5. 优先级2：FLAG_UPGRADE_DONE，代表刚完成升级，尝试跳转新App
    if(g_upgrade_flag == FLAG_UPGRADE_DONE)
    {
        HAL_UART_Transmit(&huart2, (uint8_t*)"[BOOT] Try jump new app\r\n", 26, 100);
        cur_state = STATE_JUMP;
        return;
    }

    // 6. 优先级3：FLAG_RECEIVING，上次升级中途断电，废弃本次升级，回到空闲
    if(g_upgrade_flag == FLAG_RECEIVING)
{
    uint32_t saved_offset = 0;
    uint16_t saved_seq = 0;

    AT24C02_Read(EEPROM_RECV_OFFSET_ADDR, (uint8_t*)&saved_offset, 4);
    AT24C02_Read(EEPROM_RECV_SEQ_ADDR, (uint8_t*)&saved_seq, 2);

    // 合法性校验：不能超过分区，seq 要和 offset 对得上
    if ((saved_offset <= APP_MAX_SIZE) &&
        (saved_seq <= (APP_MAX_SIZE / 4)) &&
        (saved_offset == (uint32_t)saved_seq * 4))
    {
        rec_offset = saved_offset;
        expect_seq = saved_seq;

        if (rec_offset == 0 && expect_seq == 0)
        {
            /* APP 收到升级命令后写的就是这个组合：等第一包，不是断点续传 */
            HAL_UART_Transmit(&huart2, (uint8_t*)"[BOOT] Upgrade requested, wait data\r\n", 37, 100);
        }
        else
        {
            char rb[72];
            int rl = sprintf(rb, "[BOOT] Resume from offset:%lu, seq:%u\r\n",
                             rec_offset, expect_seq);
            HAL_UART_Transmit(&huart2, (uint8_t*)rb, rl, 100);
        }

        cur_state = STATE_RECEIVE;
        return;
    }

    // 非法，清掉重来
    HAL_UART_Transmit(&huart2, (uint8_t*)"[BOOT] Resume data invalid, restart\r\n", 38, 100);
    g_upgrade_flag = FLAG_NONE;
    AT24C02_Write(EEPROM_FLAG_ADDR, (uint8_t*)&g_upgrade_flag, 2);
    cur_state = STATE_IDLE;
    return;
}

    // 7. FLAG_NONE：没有待处理任务，只要 APP 区合法就直接跳转，
    //    避免每次冷启动都停在 Bootloader 等握手（正常产品必须能脱机启动）
    if (g_upgrade_flag == FLAG_NONE)
    {
        uint32_t app_sp = *((volatile uint32_t *)APP_ADDR);
        uint32_t app_pc = *((volatile uint32_t *)(APP_ADDR + 4));

        if ((app_sp > 0x20000000UL) && (app_sp <= 0x20005000UL) &&
            (app_pc >= APP_ADDR) && (app_pc < (APP_ADDR + APP_MAX_SIZE)))
        {
            HAL_UART_Transmit(&huart2, (uint8_t*)"[BOOT] App valid, jump\r\n", 24, 100);
            cur_state = STATE_JUMP;
            return;
        }

        HAL_UART_Transmit(&huart2, (uint8_t*)"[BOOT] App invalid, stay idle\r\n", 31, 100);
    }

    // 8. 其余情况：进入空闲，等待CAN握手升级
    cur_state = STATE_IDLE;
}





// 状态2：待机检测，优先级判断
static void state_idle_handle(void)
{



    // 优先级1：失败计数超限 → 回滚
    if (g_fail_cnt >= MAX_FAIL_CNT)
    {
        cur_state = STATE_ROLLBACK;
        return;
    }

    // 优先级2：有升级待写入标志 → 直接写片内
    if (g_upgrade_flag == FLAG_UPGRADE_READY)
    {
        cur_state = STATE_WRITE;
        return;
    }

    // ========== CAN回环自测开关 ==========
    #define CAN_LOOPBACK_TEST 0
    #if CAN_LOOPBACK_TEST
    static uint8_t test_triggered = 0;
    if(!test_triggered)
    {
        test_triggered = 1;
        HAL_UART_Transmit(&huart2, (uint8_t*)"[TEST] Start loopback OTA test\r\n", 32, 100);
        uint8_t test_buf[8];
        test_buf[0] = 0x01;
        test_buf[1] = 0x00;
        test_buf[2] = 0x00;
        test_buf[3] = 0x01;
        test_buf[4] = 0x90; // 固件总长度400字节
        CanDrv_Send(test_buf, 5);
        HAL_Delay(20);
    }
    #endif
    // ====================================

    // 检测CAN升级握手
    uint8_t rx_buf[8];
    uint8_t rx_len;
    
        // 先打印一行，确认进入了空闲等待
    HAL_UART_Transmit(&huart2, (uint8_t*)"[IDLE] wait for handshake...\r\n", 29, 100);

    if (CanDrv_Recv(rx_buf, &rx_len, 2000) == CAN_OK)
    {
        // ====== 收到任何帧都先打印原始数据（详细日志，OTA_DEBUG_ENABLE=0 可关闭）======
#if OTA_DEBUG_ENABLE
        char dbg[64];
        int len = sprintf(dbg, "[IDLE RX] len:%d | Hex:", rx_len);
        for(uint8_t i = 0; i < rx_len; i++)
        {
            len += sprintf(dbg + len, " %02X", rx_buf[i]);
        }
        len += sprintf(dbg + len, "\r\n");
        HAL_UART_Transmit(&huart2, (uint8_t*)dbg, len, 200);
#endif
        // ==========================================



        if (rx_buf[0] == 0x01)
        {
            // 当场解析固件长度，保存到全局变量
            g_fw_total_len = (uint32_t)rx_buf[1] << 24 | (uint32_t)rx_buf[2] << 16 | (uint32_t)rx_buf[3] << 8 | rx_buf[4];

            // 新版工具端在握手包里多带 2 字节 CRC16（CRC32 低 16 位），用于幂等判断
            g_fw_crc16 = 0;
            if (rx_len >= 7)
            {
                g_fw_crc16 = ((uint16_t)rx_buf[5] << 8) | (uint16_t)rx_buf[6];
            }

            cur_state = STATE_HANDSHAKE;
            return;
        }
    }

    // 超时无升级，跳转App
    cur_state = STATE_JUMP;
}



// 状态3：握手协商
static void state_handshake_handle(void)
{
    uint8_t tx_buf[8];

    // 长度合法性校验（长度已经在idle里解析完成）
    if(g_fw_total_len == 0 || g_fw_total_len > APP_MAX_SIZE)
    {
        HAL_UART_Transmit(&huart2, (uint8_t*)"[HANDSHAKE] len invalid\r\n", 24, 100);
        tx_buf[0] = 0x02;
        tx_buf[1] = 0xFF;
        CanDrv_Send(tx_buf, 2);
        cur_state = STATE_IDLE;
        return;
    }

    // ===== 幂等检查 =====
    // 当前 APP 区如果和新固件完全一致，直接回复 0x03 并跳转，一次擦写都不做。
    // 这样工具端只是复位/重启时不会白白刷一遍 Flash。
    if (g_fw_crc16 != 0)
    {
        uint32_t cur_crc = calc_flash_crc(APP_ADDR, g_fw_total_len);

        if ((uint16_t)(cur_crc & 0xFFFFu) == g_fw_crc16)
        {
            tx_buf[0] = 0x03;   // 已是最新固件，无需升级
            tx_buf[1] = 0x00;
            CanDrv_Send(tx_buf, 2);

#if OTA_DEBUG_ENABLE
            HAL_UART_Transmit(&huart2, (uint8_t*)"[HANDSHAKE] same fw, skip upgrade\r\n", 35, 100);
#endif

            // 清升级请求标志和续传进度，让下次上电按正常冷启动处理
            {
                uint16_t none = FLAG_NONE;
                uint32_t zero_off = 0;
                uint16_t zero_seq = 0;
                AT24C02_Write(EEPROM_FLAG_ADDR, (uint8_t*)&none, 2);
                AT24C02_Write(EEPROM_RECV_OFFSET_ADDR, (uint8_t*)&zero_off, 4);
                AT24C02_Write(EEPROM_RECV_SEQ_ADDR, (uint8_t*)&zero_seq, 2);
                g_upgrade_flag = FLAG_NONE;
            }

            cur_state = STATE_JUMP;
            return;
        }
    }

    // 先校验当前 App 是否合法，不合法就不备份
uint32_t cur_stack = *((volatile uint32_t *)APP_ADDR);
uint8_t backup_valid = 0;
uint8_t backup_ok = 0;

if (cur_stack >= 0x20000000 && cur_stack <= 0x20005000)
{
#if OTA_DEBUG_ENABLE
    HAL_UART_Transmit(&huart2, (uint8_t*)"[HANDSHAKE] backup old app start\r\n", 34, 100);
#endif

    /* 先擦备份区，任一扇区擦除失败就放弃备份 */
    {
        uint8_t  buf[BUF_SIZE];
        uint32_t offset = 0;
        uint32_t backup_erase_addr = W25Q_BACKUP_ADDR;

        backup_ok = 1;
        while (backup_erase_addr < W25Q_BACKUP_ADDR + APP_MAX_SIZE)
        {
            if (W25Q_EraseSector(backup_erase_addr) != W25Q_OK)
            {
                backup_ok = 0;
                break;
            }
            backup_erase_addr += W25Q_SECTOR_SIZE;
        }

        /* 擦除成功后再逐块拷贝，每块写完回读比对 */
        if (backup_ok)
        {
            while (offset < APP_MAX_SIZE)
            {
                uint32_t op_len = (APP_MAX_SIZE - offset > BUF_SIZE) ? BUF_SIZE : (APP_MAX_SIZE - offset);

                FlashIF_Read(offset, buf, op_len);
                if (W25Q_Write(W25Q_BACKUP_ADDR + offset, buf, op_len) != W25Q_OK)
                {
                    backup_ok = 0;
                    break;
                }

                /* 回读校验：写返回 OK 不代表数据显示正确 */
                {
                    uint8_t chk[BUF_SIZE];
                    if (W25Q_Read(W25Q_BACKUP_ADDR + offset, chk, op_len) != W25Q_OK ||
                        memcmp(chk, buf, op_len) != 0)
                    {
                        backup_ok = 0;
                        break;
                    }
                }
                offset += op_len;
            }
        }
    }
}
else
{
    HAL_UART_Transmit(&huart2, (uint8_t*)"[HANDSHAKE] no valid app, skip backup\r\n", 39, 100);
}

/* 只有备份成功才把 backup_valid 置 1。以前无条件置 1，
 * 一旦 W25Q 写失败，回滚会拿一份残缺备份去覆盖 APP 区。 */
if (backup_ok)
{
    backup_valid = 1;
    AT24C02_Write(EEPROM_BACKUP_VALID_ADDR, &backup_valid, 1);
#if OTA_DEBUG_ENABLE
    HAL_UART_Transmit(&huart2, (uint8_t*)"[HANDSHAKE] backup old app ok\r\n", 32, 100);
#endif
}
else
{
    /* 备份失败：累加失败计数。若原来已有有效备份（backup_valid 保持上次的 1），
     * 则不覆盖标志，本次升级继续，回滚仍可用上一版备份。 */
    g_fail_cnt++;
    AT24C02_Write(EEPROM_FAIL_CNT_ADDR, &g_fail_cnt, 1);

#if OTA_DEBUG_ENABLE
    {
        char bk[64];
        int  bl = sprintf(bk, "[HANDSHAKE] backup fail, fail_cnt=%d\r\n", (int)g_fail_cnt);
        HAL_UART_Transmit(&huart2, (uint8_t*)bk, (uint16_t)bl, 100);
    }
#endif
}

    // 每次握手都视为"全新升级"：清空断点续传进度，避免与工具端从 seq=0 起发冲突
    rec_offset = 0;
    expect_seq = 0;
    {
        uint32_t zero_off = 0;
        uint16_t zero_seq = 0;
        AT24C02_Write(EEPROM_RECV_OFFSET_ADDR, (uint8_t*)&zero_off, 4);
        AT24C02_Write(EEPROM_RECV_SEQ_ADDR,    (uint8_t*)&zero_seq, 2);
    }


    // ========== 新增：擦除W25Q新固件缓存区（必须做！否则写入数据错乱） ==========
#if OTA_DEBUG_ENABLE
    HAL_UART_Transmit(&huart2, (uint8_t*)"[HANDSHAKE] erase new fw area\r\n", 30, 100);
#endif
    {
        uint32_t new_erase_addr = W25Q_NEW_FW_ADDR;
        while(new_erase_addr < W25Q_NEW_FW_ADDR + APP_MAX_SIZE)
        {
            W25Q_EraseSector(new_erase_addr);
            new_erase_addr += W25Q_SECTOR_SIZE;
        }
    }



    // 回复握手应答，通知上位机可以发包
    tx_buf[0] = 0x02;
    tx_buf[1] = 0x00; // 同意升级
    tx_buf[2] = 0x00;
    tx_buf[3] = 0x00;
    {
        uint8_t ack_ret = CanDrv_Send(tx_buf, 4);
#if OTA_DEBUG_ENABLE
        char ack_dbg[48];
        int ack_len = sprintf(ack_dbg, "[HANDSHAKE] ack sent, ret=%d\r\n", ack_ret);
        HAL_UART_Transmit(&huart2, (uint8_t*)ack_dbg, ack_len, 100);
#else
        (void)ack_ret;
#endif
    }

    // 进入接收状态
    cur_state = STATE_RECEIVE;
}




// 状态4：固件接收
static void state_receive_handle(void)
{
    uint8_t rx_buf[8];
    uint8_t rx_len;
    uint8_t tx_buf[8];
    uint8_t resend_cnt = 0;

    // 如果不是断点续传，全新升级，清空进度、打接收中标志
    if(g_upgrade_flag != FLAG_RECEIVING)
    {
        rec_offset = 0;
        expect_seq = 0;
        g_upgrade_flag = FLAG_RECEIVING;
        AT24C02_Write(EEPROM_FLAG_ADDR, (uint8_t*)&g_upgrade_flag, 2);
    }

#if OTA_DEBUG_ENABLE
    {
        uint8_t m_en[] = "[RECV] enter, wait first packet\r\n";
        HAL_UART_Transmit(&huart2, m_en, sizeof(m_en)-1, 100);
    }
#endif

    while (1)
    {
        // ========== 回环自测：自动发下一包数据 ==========
        #if CAN_LOOPBACK_TEST
        static uint16_t test_seq = 0;
        if(test_seq < 100)
        {
            uint8_t test_buf[8];
            test_buf[0] = 0x03;
            test_buf[1] = (test_seq >> 8) & 0xFF;
            test_buf[2] = test_seq & 0xFF;
            test_buf[3] = 4;    // 每包4字节有效数据

            if(test_seq == 0)
            {
                // 第0包：小端合法栈指针 0x20001000
                test_buf[4] = 0x00;
                test_buf[5] = 0x10;
                test_buf[6] = 0x00;
                test_buf[7] = 0x20;
            }
            else
            {
                // 其余包固定测试数据
                test_buf[4] = 0x11;
                test_buf[5] = 0x22;
                test_buf[6] = 0x33;
                test_buf[7] = 0x44;
            }

            CanDrv_Send(test_buf, 8);
            test_seq++;
            HAL_Delay(1);
        }
        else if(test_seq == 100)
        {
            // 100包发完，发结束帧（CRC = Python计算结果 0x521dba1a）
            uint8_t test_buf[8];
            uint32_t test_crc = 0x12345678;
            test_buf[0] = 0x06;
            test_buf[1] = (test_crc >> 24) & 0xFF;
            test_buf[2] = (test_crc >> 16) & 0xFF;
            test_buf[3] = (test_crc >> 8) & 0xFF;
            test_buf[4] = test_crc & 0xFF;
            CanDrv_Send(test_buf, 5);
            test_seq = 101; // 标记结束帧已发送
        }
        #endif
        // ==============================================

        // 等待数据包
        if (CanDrv_Recv(rx_buf, &rx_len, 8000) != CAN_OK)
        {
            uint8_t m_to[] = "[RECV] wait data timeout, back to idle\r\n";
            HAL_UART_Transmit(&huart2, m_to, sizeof(m_to)-1, 100);
            cur_state = STATE_IDLE;
            return;
        }

#if OTA_DEBUG_ENABLE
        // 调试：只打印非数据帧（0x03 数据帧每包一次，太频繁会拖垮串口）
        if (rx_buf[0] != 0x03)
        {
            char rdbg[64];
            int rlen = sprintf(rdbg, "[RECV] rx cmd=0x%02X seq=%d dlc=%d\r\n",
                               rx_buf[0],
                               (int)(((uint16_t)rx_buf[1] << 8) | rx_buf[2]),
                               (int)rx_len);
            HAL_UART_Transmit(&huart2, (uint8_t*)rdbg, rlen, 100);
        }
#endif

        // 收到握手命令：工具端重新发起一轮升级，回到握手状态重新协商
        if (rx_buf[0] == 0x01)
        {
            g_fw_total_len = (uint32_t)rx_buf[1] << 24 | (uint32_t)rx_buf[2] << 16
                           | (uint32_t)rx_buf[3] << 8  | (uint32_t)rx_buf[4];
            g_fw_crc16 = 0;
            if (rx_len >= 7)
            {
                g_fw_crc16 = ((uint16_t)rx_buf[5] << 8) | (uint16_t)rx_buf[6];
            }
            uint8_t m_hs[] = "[RECV] got handshake, restart negotiation\r\n";
            HAL_UART_Transmit(&huart2, m_hs, sizeof(m_hs)-1, 100);
            cur_state = STATE_HANDSHAKE;
            return;
        }

        // 结束帧处理
        if (rx_buf[0] == 0x06)
        {
            // 解析期望CRC（大端）
            g_fw_crc_expect = (uint32_t)rx_buf[1] << 24 | (uint32_t)rx_buf[2] << 16 | (uint32_t)rx_buf[3] << 8 | rx_buf[4];

            // 回复结束应答
            tx_buf[0] = 0x07;
            CanDrv_Send(tx_buf, 1);
            
            // CRC校验 + 调试打印
            uint32_t crc_calc = calc_w25q_fw_crc(W25Q_NEW_FW_ADDR, g_fw_total_len);
            char crc_dbg[128];
            int dbg_len = sprintf(crc_dbg,
                "[CRC] Expect: 0x%08X | Calc: 0x%08X | recv_len: %d | total_len: %d\r\n",
                g_fw_crc_expect, crc_calc, rec_offset, g_fw_total_len);
            HAL_UART_Transmit(&huart2, (uint8_t*)crc_dbg, dbg_len, 100);

            if(crc_calc != g_fw_crc_expect)
            {
                HAL_UART_Transmit(&huart2, (uint8_t*)"[CRC] Check FAIL\r\n", 18, 100);
                g_upgrade_flag = FLAG_NONE;
                AT24C02_Write(EEPROM_FLAG_ADDR, (uint8_t*)&g_upgrade_flag, 2);
                cur_state = STATE_IDLE;
                return;
            }
            HAL_UART_Transmit(&huart2, (uint8_t*)"[CRC] Check PASS\r\n", 18, 100);

            // 清零断点进度
            uint32_t zero32 = 0;
            uint16_t zero16 = 0;
            AT24C02_Write(EEPROM_RECV_OFFSET_ADDR, (uint8_t*)&zero32, 4);
            AT24C02_Write(EEPROM_RECV_SEQ_ADDR, (uint8_t*)&zero16, 2);

            g_upgrade_flag = FLAG_UPGRADE_READY;
            AT24C02_Write(EEPROM_FLAG_ADDR, (uint8_t*)&g_upgrade_flag, 2);
            cur_state = STATE_WRITE;
            return;
        }

        // 数据包处理
        if (rx_buf[0] == 0x03)
        {
            uint16_t seq = (uint16_t)rx_buf[1] << 8 | rx_buf[2];
            uint8_t data_len = rx_buf[3];

            if (seq == expect_seq)
            {
                resend_cnt = 0;
                W25Q_Write(W25Q_NEW_FW_ADDR + rec_offset, &rx_buf[4], data_len);
                rec_offset += data_len;
                expect_seq++;

                // 保存断点：每 16 包存一次，把 EEPROM 磨损降低 16 倍
                // 代价：掉电最多重传 16 包（64 字节），可忽略
                if ((expect_seq % 16) == 0)
                {
                    AT24C02_Write(EEPROM_RECV_OFFSET_ADDR, (uint8_t*)&rec_offset, 4);
                    AT24C02_Write(EEPROM_RECV_SEQ_ADDR, (uint8_t*)&expect_seq, 2);
                }

                // 回复本包已正确接收（先 ACK，保证实时性，打印绝不能挡在 ACK 前面）
                tx_buf[0] = 0x04;
                tx_buf[1] = rx_buf[1];
                tx_buf[2] = rx_buf[2];
                CanDrv_Send(tx_buf, 3);

                // 每 1000 包打印一次进度，避免每包一行把串口挤爆
#if OTA_DEBUG_ENABLE
                if ((expect_seq % 1000) == 0)
                {
                    char adbg[96];
                    int alen = sprintf(adbg,
                                       "[RECV] seq=%d offset=%lu/%lu ESR=0x%08lX TEC=%d REC=%d LEC=%d\r\n",
                                       (int)seq, (unsigned long)rec_offset, (unsigned long)g_fw_total_len,
                                       (unsigned long)hcan.Instance->ESR,
                                       (int)((hcan.Instance->ESR >> 24) & 0xFF),
                                       (int)((hcan.Instance->ESR >> 16) & 0xFF),
                                       (int)((hcan.Instance->ESR >> 4) & 0x07));
                    HAL_UART_Transmit(&huart2, (uint8_t*)adbg, alen, 100);
                }
#endif
            
			
            }
            else
            {
                resend_cnt++;
                if(resend_cnt >= 10)
                {
                    g_upgrade_flag = FLAG_NONE;
                    AT24C02_Write(EEPROM_FLAG_ADDR, (uint8_t*)&g_upgrade_flag, 2);
                    cur_state = STATE_IDLE;
                    return;
                }
                tx_buf[0] = 0x05;
                tx_buf[1] = (expect_seq >> 8) & 0xFF;
                tx_buf[2] = expect_seq & 0xFF;
                {
                    uint8_t nack_ret = CanDrv_Send(tx_buf, 3);
                    char ndbg[64];
                    int nlen = sprintf(ndbg, "[RECV] seq mismatch got=%d want=%d ret=%d\r\n",
                                       (int)seq, (int)expect_seq, (int)nack_ret);
                    HAL_UART_Transmit(&huart2, (uint8_t*)ndbg, nlen, 100);
                }
            }
        }
    }
}



// 状态5：固件写入片内Flash（核心，带调试打印）
static void state_write_handle(void)
{
    uint8_t buf[BUF_SIZE];
    uint32_t offset = 0;
    uint8_t res;

    // ========== 前置校验：检查W25Q缓存固件合法性 ==========
    uint32_t cache_stack;
    W25Q_Read(W25Q_NEW_FW_ADDR, (uint8_t*)&cache_stack, 4);
    if ((cache_stack < 0x20000000) || (cache_stack > 0x20005000))
    {
        HAL_UART_Transmit(&huart2, (uint8_t*)"[WRITE] cache fw invalid, abort\r\n", 32, 100);
        g_upgrade_flag = FLAG_NONE;
        AT24C02_Write(EEPROM_FLAG_ADDR, (uint8_t*)&g_upgrade_flag, 2);
        cur_state = STATE_IDLE;
        return;
    }

    // ========== 2. 擦除片内App分区 ==========
    res = FlashIF_EraseApp();
    char erase_msg[32];
    int erase_len = sprintf(erase_msg, "[WRITE] erase ret: %d\r\n", res);
    HAL_UART_Transmit(&huart2, (uint8_t*)erase_msg, erase_len, 100);

    if (res != FLASH_OK)
    {
        g_fail_cnt++;
        AT24C02_Write(EEPROM_FAIL_CNT_ADDR, &g_fail_cnt, 1);
        HAL_UART_Transmit(&huart2, (uint8_t*)"[WRITE] erase fail, rollback\r\n", 28, 100);
        cur_state = STATE_ROLLBACK;
        return;
    }

    // ========== 3. 从W25Q缓存区写入片内App（带重试） ==========
    offset = 0;
    HAL_UART_Transmit(&huart2, (uint8_t*)"[WRITE] start program\r\n", 22, 100);
    while (offset < APP_MAX_SIZE)
    {
        uint32_t op_len = (APP_MAX_SIZE - offset > BUF_SIZE) ? BUF_SIZE : (APP_MAX_SIZE - offset);
        W25Q_Read(W25Q_NEW_FW_ADDR + offset, buf, op_len);

        uint8_t retry = 0;
        do {
            res = FlashIF_Write(offset, buf, op_len);
            if (res == FLASH_OK) break;
            retry++;
            HAL_Delay(1);
        } while (retry < 3);

        if (res != FLASH_OK)
        {
            char prog_err[64];
            int err_len = sprintf(prog_err,
                "[WRITE] program fail at 0x%04X, ret:%d, retry:%d\r\n", offset, res, retry);
            HAL_UART_Transmit(&huart2, (uint8_t*)prog_err, err_len, 100);

            g_fail_cnt++;
            AT24C02_Write(EEPROM_FAIL_CNT_ADDR, &g_fail_cnt, 1);
            cur_state = STATE_ROLLBACK;
            return;
        }
        offset += op_len;
    }
    HAL_UART_Transmit(&huart2, (uint8_t*)"[WRITE] program done\r\n", 21, 100);

    // ========== 4. 回读校验 ==========
    offset = 0;
    uint8_t verify_ok = 1;
    HAL_UART_Transmit(&huart2, (uint8_t*)"[WRITE] start verify\r\n", 21, 100);
    while (offset < APP_MAX_SIZE)
    {
        uint32_t op_len = (APP_MAX_SIZE - offset > BUF_SIZE) ? BUF_SIZE : (APP_MAX_SIZE - offset);
        uint8_t flash_buf[BUF_SIZE];
        uint8_t w25q_buf[BUF_SIZE];

        FlashIF_Read(offset, flash_buf, op_len);
        W25Q_Read(W25Q_NEW_FW_ADDR + offset, w25q_buf, op_len);

        for (uint32_t i = 0; i < op_len; i++)
        {
            if (flash_buf[i] != w25q_buf[i])
            {
                char verify_err[64];
                int err_len = sprintf(verify_err, "[WRITE] verify fail at 0x%04X, flash:0x%02X, w25q:0x%02X\r\n", offset+i, flash_buf[i], w25q_buf[i]);
                HAL_UART_Transmit(&huart2, (uint8_t*)verify_err, err_len, 100);
                verify_ok = 0;
                break;
            }
        }
        if (!verify_ok) break;
        offset += op_len;
    }

    // ========== 5. 结果处理 ==========
    if (verify_ok)
    {
        uint32_t check_stack = *((volatile uint32_t *)APP_ADDR);
        if ((check_stack < 0x20000000) || (check_stack > 0x20005000))
        {
            HAL_UART_Transmit(&huart2, (uint8_t*)"[WRITE] fw header invalid, rollback\r\n", 34, 100);
            g_fail_cnt++;
            AT24C02_Write(EEPROM_FAIL_CNT_ADDR, &g_fail_cnt, 1);
            cur_state = STATE_ROLLBACK;
            return;
        }

        HAL_UART_Transmit(&huart2, (uint8_t*)"[WRITE] verify pass, jump app\r\n", 29, 100);
        g_fail_cnt = 0;
        AT24C02_Write(EEPROM_FAIL_CNT_ADDR, &g_fail_cnt, 1);
        g_upgrade_flag = FLAG_UPGRADE_DONE;
        AT24C02_Write(EEPROM_FLAG_ADDR, (uint8_t*)&g_upgrade_flag, 2);
        cur_state = STATE_JUMP;
    }
    else
    {
        /* 以前校验失败只 break、不设状态：cur_state 仍是 STATE_WRITE，
         * 主循环会整片重擦重写，校验一直失败就无限循环，永远进不了回滚。
         * 现在直接转回滚：有备份恢复旧固件，没备份则清计数回 IDLE。 */
        g_fail_cnt++;
        AT24C02_Write(EEPROM_FAIL_CNT_ADDR, &g_fail_cnt, 1);
        HAL_UART_Transmit(&huart2, (uint8_t*)"[WRITE] verify fail, rollback\r\n", 32, 100);
        cur_state = STATE_ROLLBACK;
        return;
    }
}



// 状态6：异常回滚
static void state_rollback_handle(void)
{
    uint8_t buf[BUF_SIZE];
    uint32_t offset = 0;
    uint8_t res;

    HAL_UART_Transmit(&huart2, (uint8_t*)"[ROLLBACK] Start restore old app\r\n", 35, 100);

// 0. 没有有效备份，绝不擦 App 区
uint8_t backup_valid = 0;
AT24C02_Read(EEPROM_BACKUP_VALID_ADDR, &backup_valid, 1);
if (backup_valid != 1)
{
    HAL_UART_Transmit(&huart2, (uint8_t*)"[ROLLBACK] no valid backup, abort\r\n", 34, 100);
    g_fail_cnt = 0;
    AT24C02_Write(EEPROM_FAIL_CNT_ADDR, &g_fail_cnt, 1);
    cur_state = STATE_IDLE;
    return;
}

// 1. 擦除损坏的App分区
res = FlashIF_EraseApp();
    if(res != FLASH_OK)
    {
        HAL_UART_Transmit(&huart2, (uint8_t*)"[ROLLBACK] Erase app fail\r\n", 27, 100);
        cur_state = STATE_IDLE;
        return;
    }

    // ========== 2. 从W25Q备份区恢复旧固件 ==========
    while (offset < APP_MAX_SIZE)
    {
        uint32_t op_len = (APP_MAX_SIZE - offset > BUF_SIZE) ? BUF_SIZE : (APP_MAX_SIZE - offset);
        W25Q_Read(W25Q_BACKUP_ADDR + offset, buf, op_len);
        res = FlashIF_Write(offset, buf, op_len);
        
        if (res != FLASH_OK)
        {
            HAL_UART_Transmit(&huart2, (uint8_t*)"[ROLLBACK] Write app fail\r\n", 28, 100);
            // 极端情况：回滚也失败，回到待机等待人工干预
            cur_state = STATE_IDLE;
            return;
        }
        offset += op_len;
    }

    // ========== 3. 回滚后整块校验 ==========
    offset = 0;
    uint8_t verify_ok = 1;
    while (offset < APP_MAX_SIZE)
    {
        uint32_t op_len = (APP_MAX_SIZE - offset > BUF_SIZE) ? BUF_SIZE : (APP_MAX_SIZE - offset);
        uint8_t flash_buf[BUF_SIZE];
        uint8_t backup_buf[BUF_SIZE];

        FlashIF_Read(offset, flash_buf, op_len);
        W25Q_Read(W25Q_BACKUP_ADDR + offset, backup_buf, op_len);

        for (uint32_t i = 0; i < op_len; i++)
        {
            if (flash_buf[i] != backup_buf[i])
            {
                verify_ok = 0;
                break;
            }
        }
        if (!verify_ok) break;
        offset += op_len;
    }

    if(!verify_ok)
    {
        HAL_UART_Transmit(&huart2, (uint8_t*)"[ROLLBACK] Verify failed, keep fail flag\r\n", 42, 100);
        // 校验失败：不清零计数、不清标志，下次上电还能重试回滚
        cur_state = STATE_IDLE;
        return;
    }

    HAL_UART_Transmit(&huart2, (uint8_t*)"[ROLLBACK] Restore verify ok\r\n", 31, 100);
    // ========== 4. 校验成功才复位状态，准备跳转App ==========
    g_fail_cnt = 0;
    AT24C02_Write(EEPROM_FAIL_CNT_ADDR, &g_fail_cnt, 1);
    g_upgrade_flag = FLAG_NONE;
    AT24C02_Write(EEPROM_FLAG_ADDR, (uint8_t*)&g_upgrade_flag, 2);

    /* 清崩溃检测标记：回滚恢复的旧固件可能不认识这个标记，
     * 不清掉会让下次上电再次误判崩溃，形成无限回滚。 */
    {
        uint8_t clr = 0;
        AT24C02_Write(EEPROM_APP_BOOT_MARK_ADDR, &clr, 1);
    }

    cur_state = STATE_JUMP;
}


    // 函数指针类型定义，指向App的复位向量
typedef void (*app_reset_handler_t)(void);



// 标准CRC32查表法（和zlib完全兼容，多项式0xEDB88320）

static void crc32_table_init(void)
{
    if(crc_table_inited) return;
    for(uint32_t i = 0; i < 256; i++)
    {
        uint32_t crc = i;
        for(uint8_t j = 0; j < 8; j++)
        {
            if(crc & 1)
                crc = (crc >> 1) ^ 0xEDB88320;
            else
                crc >>= 1;
        }
        crc32_table[i] = crc;
    }
    crc_table_inited = 1;
}

static uint32_t calc_w25q_fw_crc(uint32_t w25q_addr, uint32_t fw_len)
{
    uint8_t buf[64];
    uint32_t offset = 0;
    uint32_t crc = 0xFFFFFFFF; // 标准CRC32初始值

    crc32_table_init();

    while(offset < fw_len)
    {
        uint32_t read_len = ((fw_len - offset) > 64) ? 64 : (fw_len - offset);
        W25Q_Read(w25q_addr + offset, buf, read_len);
        for(uint32_t i = 0; i < read_len; i++)
        {
            crc = (crc >> 8) ^ crc32_table[(crc ^ buf[i]) & 0xFF];
        }
        offset += read_len;
    }
    // 标准CRC32最后按位取反
    return ~crc;
}

/* 计算片内 Flash 指定区域的 CRC32（同一多项式，结果与工具端一致） */
static uint32_t calc_flash_crc(uint32_t flash_addr, uint32_t fw_len)
{
    uint32_t crc = 0xFFFFFFFF;
    const uint8_t *p = (const uint8_t *)flash_addr;

    crc32_table_init();

    for (uint32_t i = 0; i < fw_len; i++)
    {
        crc = (crc >> 8) ^ crc32_table[(crc ^ p[i]) & 0xFF];
    }

    return ~crc;
}




// 状态7：跳转至App
static void state_jump_handle(void)
{
    // 1. 先校验App固件合法性（此时串口还工作，能正常打印）
    uint32_t app_stack = *((volatile uint32_t *)APP_ADDR);
    if ((app_stack < 0x20000000) || (app_stack > 0x20005000))
    {
        // 固件非法，直接打印报错，返回待机
        HAL_UART_Transmit(&huart2, (uint8_t*)"[JUMP] App invalid, skip\r\n", 23, 100);
        cur_state = STATE_IDLE;
        return;
    }

    // 1.5 新固件首次跳转前写"崩溃检测标记"
    //     只有 APP 在观察期内确认存活（confirm）才会清掉它；
    //     若 APP 崩溃，下次上电 state_init_handle 读到标记自动回滚。
    //     正常冷启动（FLAG_NONE）和回滚跳转都不写，避免不兼容旧固件。
    if (g_upgrade_flag == FLAG_UPGRADE_DONE)
    {
        uint8_t boot_mark = APP_BOOT_MARK;
        AT24C02_Write(EEPROM_APP_BOOT_MARK_ADDR, &boot_mark, 1);
    }

    // 2. 校验通过，再等待串口数据发完
	uint32_t t0 = HAL_GetTick();
while (HAL_UART_GetState(&huart2) != HAL_UART_STATE_READY)
{
    if (HAL_GetTick() - t0 > 100) break;   // 最多等 100ms
}
    HAL_Delay(1);

    // ========== 关键：跳转前必须停掉所有中断源 ==========
    // 否则 SCB->VTOR 切到 APP 的瞬间，残留的 SysTick 中断会进入
    // APP 向量表里的 xPortSysTickHandler，而此时 FreeRTOS 调度器
    // 还没启动（pxCurrentTCB 为空），必然 HardFault。
    __disable_irq();
    SysTick->CTRL = 0;                  // 彻底停掉 SysTick 计数与中断
    for (uint8_t i = 0; i < 3; i++)     // F103 只有 3 组 NVIC 寄存器
    {
        NVIC->ICER[i] = 0xFFFFFFFFU;    // 失能所有外部中断
        NVIC->ICPR[i] = 0xFFFFFFFFU;    // 清除所有挂起位
    }

    // 3. 关闭所有外设，清理硬件痕迹
    HAL_I2C_DeInit(&hi2c2);
    HAL_SPI_DeInit(&hspi1);
    HAL_UART_DeInit(&huart2);
    HAL_CAN_DeInit(&hcan);

    // ========== 强制RCC复位外设，清除中断挂起状态 ==========
    __HAL_RCC_GPIOA_FORCE_RESET();
    __HAL_RCC_GPIOB_FORCE_RESET();
    __HAL_RCC_GPIOC_FORCE_RESET();
    __HAL_RCC_USART2_FORCE_RESET();
    __HAL_RCC_SPI1_FORCE_RESET();
    __HAL_RCC_I2C2_FORCE_RESET();

    __HAL_RCC_GPIOA_RELEASE_RESET();
    __HAL_RCC_GPIOB_RELEASE_RESET();
    __HAL_RCC_GPIOC_RELEASE_RESET();
    __HAL_RCC_USART2_RELEASE_RESET();
    __HAL_RCC_SPI1_RELEASE_RESET();
    __HAL_RCC_I2C2_RELEASE_RESET();

    // 4. 重定向中断向量表到App分区
    SCB->VTOR = APP_ADDR;

    // 5. 获取App复位向量，设置栈指针
    uint32_t app_reset_addr = *((volatile uint32_t *)(APP_ADDR + 4));
    app_reset_handler_t app_reset = (app_reset_handler_t)app_reset_addr;
    __set_MSP(app_stack);

    // 6. 跳转至App
    app_reset();

    while(1);
}



