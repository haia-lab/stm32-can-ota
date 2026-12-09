/**
 * @file    modbus_slave.h
 * @brief   Modbus RTU 从站协议核心（纯 C，不依赖 HAL / FreeRTOS）
 *
 * 设计要点：
 *   1. 只做协议层：接收字节流、3.5 字符断帧、解析、组包。串口/GPIO 由 port 层负责。
 *   2. 时间由外部注入（now_us），因此可以在 PC 上用假时钟测试 3.5 字符判定。
 *   3. 寄存器表带读写权限，0x03/0x06/0x10 三个功能码 + 四个异常码。
 *
 * 使用方式（在任务里轮询）：
 *   mb_rx_byte() 由串口接收中断调用，每收到一个字节调一次；
 *   mb_poll()    由任务调用（建议 1 ms 一次），断帧后解析并返回响应帧长度。
 */
#ifndef MODBUS_SLAVE_H
#define MODBUS_SLAVE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------- 功能码 ---------------- */
#define MB_FUNC_READ_HOLDING    0x03u
#define MB_FUNC_WRITE_SINGLE    0x06u
#define MB_FUNC_WRITE_MULTIPLE  0x10u

/* ---------------- 异常码 ---------------- */
#define MB_EX_ILLEGAL_FUNCTION  0x01u
#define MB_EX_ILLEGAL_ADDRESS   0x02u
#define MB_EX_ILLEGAL_VALUE     0x03u
#define MB_EX_SLAVE_FAILURE     0x04u

/* ---------------- 协议限制 ---------------- */
#define MB_MAX_ADU              256u    /* 最大帧长（含地址与 CRC） */
#define MB_MAX_READ_REGS        125u    /* 0x03 单次最多读 125 个寄存器 */
#define MB_MAX_WRITE_REGS       123u    /* 0x10 单次最多写 123 个寄存器 */

/* 3.5 字符时间（9600 8N1：1 字符 = 10 bit = 1041.7 us，3.5 字符 = 3645.8 us）
 * 可用编译选项覆盖，例如 -DMB_T35_US=3650 */
#ifndef MB_T35_US
#define MB_T35_US               3650u
#endif

/* 寄存器读写权限 */
#define MB_REG_RO               0u
#define MB_REG_RW               1u

/* ---------------- 数据结构 ---------------- */
typedef struct
{
    uint16_t addr;      /* 寄存器地址 */
    uint16_t value;     /* 当前值 */
    uint8_t  rw;        /* MB_REG_RO / MB_REG_RW */
} mb_reg_t;

/* 运行统计：用于定位偶发丢帧（不参与协议逻辑） */
typedef struct
{
    uint32_t rx_bytes;   /* 收到的字节总数 */
    uint32_t frames;     /* 成功解析并响应的帧数 */
    uint32_t crc_err;    /* CRC 校验失败的帧数 */
    uint32_t short_err;  /* 长度不足的帧数 */
} mb_stats_t;

typedef struct
{
    /* 配置 */
    uint8_t   slave_addr;   /* 从站地址 1~247，0 为广播 */
    mb_reg_t *regs;         /* 寄存器表 */
    uint16_t  reg_count;    /* 寄存器个数 */

    /* 接收状态 */
    uint8_t   rx_buf[MB_MAX_ADU];
    uint16_t  rx_len;
    uint8_t   rx_overflow;  /* 超长帧，丢弃 */
    uint8_t   frame_pending;/* 收到数据、等待 3.5 字符断帧 */
    uint32_t  last_byte_us; /* 最后一个字节的到达时刻 */

    mb_stats_t stats;       /* 运行统计 */
} mb_slave_t;

/* ---------------- API ---------------- */

/** 初始化从站（不涉及任何硬件） */
void mb_init(mb_slave_t *s, uint8_t slave_addr, mb_reg_t *regs, uint16_t reg_count);

/** 重置接收状态（上电或总线异常后调用） */
void mb_reset(mb_slave_t *s);

/**
 * @brief 送入一个接收字节（在串口接收中断里调用）
 * @param now_us 当前时刻（微秒，自由运行计数即可，允许回绕）
 */
void mb_rx_byte(mb_slave_t *s, uint8_t byte, uint32_t now_us);

/**
 * @brief 轮询：若已断帧则解析并生成响应
 * @param now_us   当前时刻（微秒）
 * @param out      响应缓冲区
 * @param out_size 响应缓冲区大小
 * @return 响应帧长度；0 表示不需要响应（广播、地址不匹配、CRC 错等）
 */
uint16_t mb_poll(mb_slave_t *s, uint32_t now_us, uint8_t *out, uint16_t out_size);

/** 计算 Modbus CRC16（多项式 0xA001，初值 0xFFFF） */
uint16_t mb_crc16(const uint8_t *data, uint16_t len);

/** 工具：按地址查寄存器，找到返回下标，否则返回 -1 */
int16_t mb_find_reg(const mb_slave_t *s, uint16_t addr);

#ifdef __cplusplus
}
#endif

#endif /* MODBUS_SLAVE_H */
