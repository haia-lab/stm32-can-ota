#ifndef __APP_DBG_H
#define __APP_DBG_H

#include <stdio.h>
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "usart.h"

/* 串口打印互斥量，在 freertos.c 的 MX_FREERTOS_Init() 里创建 */
extern SemaphoreHandle_t dbgMutex;

/*
 * 整行打印锁：
 *   - 用递归锁，允许 fputc 内部再取一次而不会自锁
 *   - 调度器未启动（osKernelStart 之前）时不加锁，直接打印
 *
 * 用法：
 *   DBG_LOCK();
 *   printf("...\r\n");
 *   DBG_UNLOCK();
 */
#define DBG_LOCK()                                                              \
    do {                                                                        \
        if (dbgMutex != NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) { \
            xSemaphoreTakeRecursive(dbgMutex, portMAX_DELAY);                    \
        }                                                                       \
    } while (0)

#define DBG_UNLOCK()                                                            \
    do {                                                                        \
        if (dbgMutex != NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) { \
            xSemaphoreGiveRecursive(dbgMutex);                                  \
        }                                                                       \
    } while (0)

/* 整块缓冲区发送（用于已经 sprintf 好的字符串），自动加锁 */
#define DBG_SEND(buf, len)                                                      \
    do {                                                                        \
        DBG_LOCK();                                                             \
        HAL_UART_Transmit(&huart2, (uint8_t *)(buf), (uint16_t)(len), 200);     \
        DBG_UNLOCK();                                                           \
    } while (0)

#endif /* __APP_DBG_H */
