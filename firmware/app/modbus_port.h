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

#ifdef __cplusplus
}
#endif

#endif /* MODBUS_PORT_H */
