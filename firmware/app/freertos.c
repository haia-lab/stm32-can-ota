/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "queue.h"
#include "semphr.h"
#include "app_dbg.h"
#include "can.h"
#include "app_ota_confirm.h"
#include "app_sensor_log.h"
#include "modbus_app.h"

/* IWDG 开关在 iwdg.h 里（APP_IWDG_ENABLE），这里只负责把头文件带进来 */
#include "iwdg.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
QueueHandle_t canRxQueueHandle = NULL;   /* CAN 接收队列，中断 -> 任务 */
osThreadId canTaskHandle = NULL;         /* CAN 命令任务句柄，用于查栈水位 */
SemaphoreHandle_t dbgMutex = NULL;       /* 串口打印互斥锁，防止多任务 printf 交错/丢字符 */
SemaphoreHandle_t i2c2Mutex = NULL;      /* I2C2 总线锁：SHT30 与 AT24C02 共用 PB10/PB11 */
QueueHandle_t logQueueHandle = NULL;     /* 传感器采集 -> 存储任务的数据队列 */
volatile int16_t g_mb_temp_x100 = 0;     /* 供 Modbus 读取的最新温度（×100） */
volatile int16_t g_mb_humi_x100 = 0;     /* 供 Modbus 读取的最新湿度（×100） */
/* USER CODE END Variables */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void vTaskLed(void const * argument);
void vTaskPrint(void const * argument);
void vTaskCanCmd(void const * argument);
void vTaskMonitor(void const * argument);
void vTaskSensor(void const * argument);
void vTaskStorage(void const * argument);
/* USER CODE END FunctionPrototypes */

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* 串口打印互斥量：递归锁，允许"整行锁 + fputc 内部锁"嵌套 */
  dbgMutex = xSemaphoreCreateRecursiveMutex();
  configASSERT(dbgMutex != NULL);

  /* I2C2 总线互斥量：SHT30 与 AT24C02 挂在同一条总线上，访问必须串行 */
  i2c2Mutex = xSemaphoreCreateMutex();
  configASSERT(i2c2Mutex != NULL);
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* CAN 接收队列：8 帧深度，每项一个 CanFrame_t */
  canRxQueueHandle = xQueueCreate(8, sizeof(CanFrame_t));
  configASSERT(canRxQueueHandle != NULL);

  /* 温湿度记录队列：8 条深度，每项一个 LogRecord_t */
  logQueueHandle = xQueueCreate(8, sizeof(LogRecord_t));
  configASSERT(logQueueHandle != NULL);
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  // LED任务：优先级 AboveNormal，栈128字
  osThreadDef(ledTask, vTaskLed, osPriorityAboveNormal, 0, 128);
  osThreadCreate(osThread(ledTask), NULL);

  // 打印任务：优先级 Low，栈256字
  osThreadDef(printTask, vTaskPrint, osPriorityLow, 0, 256);
  osThreadCreate(osThread(printTask), NULL);

  // CAN命令任务：优先级 High，栈256字
  osThreadDef(canCmdTask, vTaskCanCmd, osPriorityHigh, 0, 256);
  canTaskHandle = osThreadCreate(osThread(canCmdTask), NULL);

  // 系统监控任务：优先级 Low，栈256字（喂狗 + OTA confirm + 健康度打印）
  osThreadDef(monitorTask, vTaskMonitor, osPriorityLow, 0, 256);
  osThreadCreate(osThread(monitorTask), NULL);

  // 传感器任务：优先级 BelowNormal，栈192字（每 1s 采一次 SHT30 + 滑动滤波）
  osThreadDef(sensorTask, vTaskSensor, osPriorityBelowNormal, 0, 192);
  osThreadCreate(osThread(sensorTask), NULL);

  // 存储任务：优先级 BelowNormal，栈256字（每 5s 一条写入 W25Q 环形日志）
  osThreadDef(storageTask, vTaskStorage, osPriorityBelowNormal, 0, 256);
  osThreadCreate(osThread(storageTask), NULL);

  // Modbus RTU 从站任务：优先级 Low，栈 256 字
  // 轮询协议核心：断帧后解析并发送响应；每 1s 刷新一次寄存器快照
  osThreadDef(modbusTask, ModbusApp_Task, osPriorityLow, 0, 256);
  osThreadCreate(osThread(modbusTask), NULL);
  /* USER CODE END RTOS_THREADS */

}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
/**
  * @brief  LED闪烁任务，高优先级
  */
void vTaskLed(void const * argument)
{
  for(;;)
  {
    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    osDelay(500);  // 延时500ms
  }
}

/**
  * @brief  串口打印任务，低优先级
  */
void vTaskPrint(void const * argument)
{
  for(;;)
  {
    DBG_LOCK();
    printf("FreeRTOS running...\r\n");
    DBG_UNLOCK();
    osDelay(1000); // 延时1000ms
  }
}

/**
  * @brief  CAN 升级命令任务
  *         中断把帧塞进队列，本任务负责解析并处理升级流程
  */
void vTaskCanCmd(void const * argument)
{
    CanFrame_t frame;
    CAN_TxHeaderTypeDef tx = {0};
    uint32_t mailbox;
    uint8_t ack = 0xBB;

    tx.StdId = 0x101;
    tx.ExtId = 0;
    tx.RTR   = CAN_RTR_DATA;
    tx.IDE   = CAN_ID_STD;
    tx.DLC   = 1;

    for (;;)
    {
        /* 阻塞等待 CAN 帧，最多 10ms 超时 */
        if (xQueueReceive(canRxQueueHandle, &frame, pdMS_TO_TICKS(10)) != pdTRUE)
            continue;

        /* 匹配 ID + 升级命令字 */
        if (frame.id == 0x101 && frame.data[0] == 0xAA)
        {
            /* 先回 ACK，带 100ms 超时，避免总线无应答时死等 */
            if (HAL_CAN_AddTxMessage(&hcan, &tx, &ack, &mailbox) == HAL_OK)
            {
                uint32_t t0 = HAL_GetTick();
                while (HAL_CAN_IsTxMessagePending(&hcan, mailbox))
                {
                    if (HAL_GetTick() - t0 > 100) break;
                    osDelay(1);
                }
            }

            DBG_LOCK();
            printf("[APP] Receive upgrade cmd, reboot\r\n");
            DBG_UNLOCK();

            /* 关键：复位前必须先写"升级请求"标志。
             * 否则 Bootloader 重启后读到 FLAG_NONE，会当成普通冷启动直接跳回 APP，
             * 永远进不了接收状态。
             * 用 FLAG_RECEIVING + offset/seq 清零，Bootloader 会直接进 STATE_RECEIVE 等第一包。 */
            {
                uint16_t req_flag = FLAG_RECEIVING;
                uint32_t zero32   = 0;
                uint16_t zero16   = 0;

                AT24C02_Write(EEPROM_FLAG_ADDR, (uint8_t *)&req_flag, 2);
                AT24C02_Write(EEPROM_RECV_OFFSET_ADDR, (uint8_t *)&zero32, 4);
                AT24C02_Write(EEPROM_RECV_SEQ_ADDR, (uint8_t *)&zero16, 2);
            }

            osDelay(200);       /* EEPROM 写周期 + 等串口发完 */

            NVIC_SystemReset(); /* 软复位，回到 Bootloader */
        }
    }
}

/**
  * @brief  系统监控任务
  *         1. 启动时读一次升级标志（OTA confirm 机制）
  *         2. 周期喂独立看门狗
  *         3. 观察期满后清除 FLAG_UPGRADE_DONE，标记新固件可用
  *         4. 周期打印堆余量、任务栈水位
  */
void vTaskMonitor(void const * argument)
{
    uint8_t cnt = 0;

    /* 上电只读一次 EEPROM 标志 */
    APP_OTA_Init();

    for (;;)
    {
#if APP_IWDG_ENABLE
        HAL_IWDG_Refresh(&hiwdg);   /* 喂狗 */
#endif
        /* 观察期满则清除升级标志 */
        APP_OTA_TaskConfirm();

        if (++cnt >= 5)
        {
            cnt = 0;
            DBG_LOCK();
            printf("[SYS] heap=%u, canStackMin=%u\r\n",
                   (unsigned)xPortGetFreeHeapSize(),
                   (unsigned)uxTaskGetStackHighWaterMark((TaskHandle_t)canTaskHandle));
            DBG_UNLOCK();
        }

        osDelay(1000);
    }
}

/**
  * @brief  传感器采集任务
  *         每 1 秒读一次 SHT30，10 点滑动平均，每 5 秒产出一条记录投给存储任务
  */
void vTaskSensor(void const * argument)
{
    Sht30Data_t d;
    LogRecord_t rec;
    Filter_t    fTemp, fHumi;
    uint8_t     cnt = 0;
    uint8_t     fail_cnt = 0;
    uint8_t     err;
    char        line[32];
    int         n;

    (void)argument;

    Filter_Init(&fTemp, 10);
    Filter_Init(&fHumi, 10);

    if (SHT30_Init() != 0)
    {
        DBG_SEND("[SENSOR] SHT30 init fail\r\n", 26);
    }

    for (;;)
    {
        err = SHT30_Read(&d);

        if (err == 0 && d.valid)
        {
            Filter_Push(&fTemp, d.temp_x100);
            Filter_Push(&fHumi, d.humi_x100);

            if (fail_cnt >= 3)
            {
                DBG_SEND("[SENSOR] recovered\r\n", 20);
            }
            fail_cnt = 0;
        }
        else
        {
            /* 连续失败 3 次才报一次，避免每秒刷屏 */
            if (fail_cnt < 3)
            {
                fail_cnt++;
                if (fail_cnt == 3)
                {
                    n = sprintf(line, "[SENSOR] read err=%d\r\n", (int)err);
                    DBG_SEND(line, (uint32_t)n);
                }
            }
        }

        if (++cnt >= 5)
        {
            cnt = 0;
            rec.tick_sec  = HAL_GetTick() / 1000U;
            rec.temp_x100 = Filter_Get(&fTemp);
            rec.humi_x100 = Filter_Get(&fHumi);
            g_mb_temp_x100 = rec.temp_x100;   /* 同步给 Modbus（16 位对齐写，原子） */
            g_mb_humi_x100 = rec.humi_x100;
            (void)xQueueSend(logQueueHandle, &rec, 0);   /* 队列满就丢本次，不阻塞采集 */
        }

        osDelay(1000);
    }
}

/**
  * @brief  存储任务
  *         从队列取温湿度记录写入 W25Q 环形日志；每 60 秒回读最新一条做自检
  */
void vTaskStorage(void const * argument)
{
    LogRecord_t rec;
    LogRecord_t chk;
    uint32_t    last_chk = 0;
    uint8_t     err_shown = 0;
    char        line[72];
    int         n;

    (void)argument;

    AppLog_Init();

#if LOG_SELFTEST_ENABLE
    /* 环形覆盖自测：灌 LOG_SELFTEST_COUNT 条假记录（比 8192 条多，必然绕一圈），
     * 验证"写满自动回绕 + 到扇区首地址先擦除"。会覆盖日志区真实数据。 */
    {
        LogRecord_t fake;
        uint32_t    i;
        uint32_t    t0 = HAL_GetTick();

        AppLog_Reset();

        for (i = 0; i < LOG_SELFTEST_COUNT; i++)
        {
#if APP_IWDG_ENABLE
            if ((i & 0x7FU) == 0)
            {
                HAL_IWDG_Refresh(&hiwdg);    /* 每 128 条喂一次狗，防止自测中途被复位 */
            }
#endif
            fake.tick_sec  = i;
            fake.temp_x100 = (int16_t)(2000 + (int32_t)(i % 50));
            fake.humi_x100 = (int16_t)(5000 + (int32_t)(i % 50));
            (void)AppLog_Append(&fake);
        }

        DBG_LOCK();
        printf("[LOG] selftest: recs=%lu, ms=%lu, erased=%lu, wrap=%lu, ptr=%lu\r\n",
               (unsigned long)LOG_SELFTEST_COUNT,
               (unsigned long)(HAL_GetTick() - t0),
               (unsigned long)AppLog_GetEraseCount(),
               (unsigned long)AppLog_GetWrapCount(),
               (unsigned long)AppLog_GetWriteOffset());
        DBG_UNLOCK();
    }
#endif

    for (;;)
    {
        if (xQueueReceive(logQueueHandle, &rec, pdMS_TO_TICKS(1000)) == pdTRUE)
        {
            if (AppLog_Append(&rec) != 0)
            {
                if (err_shown == 0)
                {
                    err_shown = 1;
                    DBG_SEND("[LOG] write fail\r\n", 18);
                }
            }
            else
            {
                err_shown = 0;
            }
        }

        /* 周期性回读最新一条，证明日志真的落盘了 */
        if ((HAL_GetTick() - last_chk) >= LOG_REPORT_PERIOD_MS)
        {
            last_chk = HAL_GetTick();

            if (AppLog_ReadLatest(&chk, 0) == 0)
            {
                n = sprintf(line, "[LOG] card=%lu T=%d H=%d (x100)\r\n",
                            (unsigned long)(AppLog_GetWriteOffset() / LOG_RECORD_SIZE),
                            (int)chk.temp_x100, (int)chk.humi_x100);
                DBG_SEND(line, (uint32_t)n);
            }
        }
    }
}

/* ===== 4.1 钩子函数：栈溢出 / 堆分配失败 ===== */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    __disable_irq();
    printf("[FATAL] Stack overflow in task: %s\r\n", pcTaskName);
    while (1);
}

void vApplicationMallocFailedHook(void)
{
    __disable_irq();
    printf("[FATAL] Malloc failed\r\n");
    while (1);
}
/* USER CODE END Application */

