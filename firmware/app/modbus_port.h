/**
 * @file    modbus_port.h
 * @brief   Modbus RTU 的硬件适配层（STM32F103：USART1 + RS485 方向控制）
 *
 * 为什么用寄存器而不是 CubeMX 的 USART1：
 *   本模块不修改 usart.c / gpio.c / stm32f1xx_hal_msp.c 等 CubeMX 生成文件，
 *   避免下次重新生成代码时被覆盖。所有配置都集中在 ModbusPort_Init()。
 *
 * 引脚：
 *   PA9  = USART1_TX  → SP3485 DI
 *   PA10 = USART1_RX  ← SP3485 RO
 *   PB0  = DE/RE 控制（高=发送，低=接收），外部建议 10k 下拉
 */
#ifndef MODBUS_PORT_H
#define MODBUS_PORT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ==================== 调试开关（默认关闭） ==================== */
/* MB_DEBUG_TX_TEST：每秒通过 USART1 发一帧固定数据。
 *   用途：未接 RS485 模块时，用逻辑分析仪同时抓 PB0(DE) 与 PA9(TX)，
 *        验证 (1) DE 是否在最后一个停止位之后才拉低；(2) 波特率是否 9600。
 *   接法：逻辑分析仪 CH0→PB0, CH1→PA9, GND→板子 GND；UART 解码 9600 8N1。 */
#ifndef MB_DEBUG_TX_TEST
#define MB_DEBUG_TX_TEST   0
#endif

/* MB_DEBUG_LOOPBACK：上电时用跳线把 PA9 与 PA10 短接，自动做一次收发回环自测，
 *   结果通过 USART2 打印。用途：在没有 RS485 模块时验证 USART1 收发与接收中断。 */
#ifndef MB_DEBUG_LOOPBACK
#define MB_DEBUG_LOOPBACK  0
#endif

/** 接收字节回调：每收到一个字节调用一次（在中断上下文） */
typedef void (*mb_byte_handler_t)(uint8_t byte, uint32_t now_us);

/**
 * @brief 初始化 USART1（9600 8N1）、PA9/PA10、PB0 方向脚、DWT 微秒计时
 * @param handler 接收字节回调，不能为 NULL
 */
void ModbusPort_Init(mb_byte_handler_t handler);

/** 当前时刻（微秒），来自 DWT 周期计数器，允许回绕 */
uint32_t ModbusPort_NowUs(void);

/**
 * @brief 发送一帧并切换回接收方向
 * @note  必须先拉高 DE、发完所有字节、等 TC 置位后再拉低 DE。
 *        只用 TXE 会截断最后一个字节，表现为对端 CRC 永远错。
 */
void ModbusPort_Send(const uint8_t *data, uint16_t len);

#if MB_DEBUG_LOOPBACK
/**
 * @brief 收发回环自测（需要 PA9 与 PA10 用跳线短接）
 * @param data 待发送数据；out 接收缓冲；out_max 缓冲大小
 * @return 实际收到的字节数（应等于 len）
 */
uint16_t ModbusPort_DebugLoopback(const uint8_t *data, uint16_t len,
                                  uint8_t *out, uint16_t out_max);
#endif

#ifdef __cplusplus
}
#endif

#endif /* MODBUS_PORT_H */
