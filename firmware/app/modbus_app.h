/**
 * @file    modbus_app.h
 * @brief   Modbus 从站与业务数据的绑定（寄存器映射 + FreeRTOS 任务）
 */
#ifndef MODBUS_APP_H
#define MODBUS_APP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 保持寄存器地址（与 docs/06-modbus.md 的寄存器表一致） */
#define MB_REG_STATUS           0x0000u  /* R  设备状态 */
#define MB_REG_VERSION          0x0001u  /* R  固件版本 0x0103 */
#define MB_REG_OTA_FLAG         0x0002u  /* R  OTA 标志 */
#define MB_REG_FAIL_CNT         0x0003u  /* R  失败计数 */
#define MB_REG_RECV_OFF_HI      0x0004u  /* R  接收偏移高 16 位 */
#define MB_REG_RECV_OFF_LO      0x0005u  /* R  接收偏移低 16 位 */
#define MB_REG_RECV_SEQ         0x0006u  /* R  期望序号 */
#define MB_REG_APP_SIZE_KB      0x0007u  /* R  APP 大小（KB） */
#define MB_REG_APP_SIZE_HI      0x0008u  /* R  APP 大小（字节，高 16 位） */
#define MB_REG_APP_SIZE_LO      0x0009u  /* R  APP 大小（字节，低 16 位） */
#define MB_REG_TEMP_X100        0x0010u  /* R  温度 ×100，int16 */
#define MB_REG_HUMI_X100        0x0011u  /* R  湿度 ×100，int16 */
#define MB_REG_UPTIME_LO        0x0012u  /* R  运行秒数低 16 位 */
#define MB_REG_UPTIME_HI        0x0013u  /* R  运行秒数高 16 位 */
#define MB_REG_STAT_RX_LO       0x0020u  /* R  诊断：收到字节数低 16 位 */
#define MB_REG_STAT_RX_HI       0x0021u  /* R  诊断：收到字节数高 16 位 */
#define MB_REG_STAT_FRM_LO      0x0022u  /* R  诊断：成功响应帧数低 16 位 */
#define MB_REG_STAT_FRM_HI      0x0023u  /* R  诊断：成功响应帧数高 16 位 */
#define MB_REG_STAT_CRC         0x0024u  /* R  诊断：CRC 错误帧数 */
#define MB_REG_STAT_ORE         0x0025u  /* R  诊断：USART 接收溢出次数 */
#define MB_REG_TEST_BASE        0x0100u  /* R/W 测试区 16 个寄存器 */
#define MB_REG_TEST_COUNT       16u

/** 在 main() 里、调度器启动前调用：初始化协议栈与 USART1 */
void ModbusApp_Init(void);

/** FreeRTOS 任务入口 */
void ModbusApp_Task(void const *argument);

#ifdef __cplusplus
}
#endif

#endif /* MODBUS_APP_H */
