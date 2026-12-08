# 系统架构

## 1. 三端职责划分

| 端 | 运行位置 | 职责 |
| --- | --- | --- |
| **Bootloader** | 片内 `0x08000000` | 状态机调度、协议解析、W25Q 缓存、片内擦写、回滚、跳转 |
| **APP** | 片内 `0x08008000` | 正常业务（FreeRTOS 6 任务）、接收升级请求、观察期确认 |
| **工具端** | 另一块 STM32 板 | 固件打包、分包发送、等待 ACK、超时重传、CRC 校验 |

三端通过 **CAN 标准帧（StdId = 0x101）** 通信，靠首字节命令字区分语义。

工具端固件以 `const uint8_t g_app_bin[]` 数组形式编译进代码（`app_bin.h`），换固件只需重新生成该头文件并重编，不依赖 PC 软件。

---

## 2. Flash 分区设计

```
0x08000000  ┌──────────────────────┐
            │  Bootloader  (32 KB) │  状态机 / 协议 / 擦写 / 回滚
0x08008000  ├──────────────────────┤
            │  APP         (32 KB) │  FreeRTOS 业务
0x08010000  └──────────────────────┘
```

**为什么是 32 KB + 32 KB**

- Bootloader 实际占用 20132 B，留 12636 B 余量给后续功能（Modbus 协议栈、日志回读命令）
- APP 实际占用 23884 B（纯 OTA，-O2）；含 Modbus 模块后为 25876 B，仍留 6892 B 余量
- F103C8T6 只有 64 KB Flash，两分区各半是最直接的选择；若 APP 继续膨胀，需换 F103CBT6（128 KB）并扩为 32 KB + 96 KB

**为什么 APP 起始地址必须 8 KB 对齐**

Cortex-M3 的向量表偏移寄存器 `SCB->VTOR` 低 9 位保留为 0，要求向量表基址 **≥ 512 字节对齐**。选 `0x08008000` 既满足对齐，也让 Bootloader 有充足空间。

---

## 3. 启动流程

```mermaid
flowchart TD
    PWR["上电 / 复位"] --> INIT["STATE_INIT<br/>初始化 CAN、读 EEPROM 标志"]
    INIT --> CHK1{"fail_cnt >= 3 ?"}
    CHK1 -- 是 --> RB["STATE_ROLLBACK"]
    CHK1 -- 否 --> CHK2{"崩溃标记 = 0x5A ?"}
    CHK2 -- 是 --> CHK2B{"备份有效 ?"}
    CHK2B -- 是 --> RB
    CHK2B -- 否 --> IDLE
    CHK2 -- 否 --> CHK3{"升级标志"}
    CHK3 -- "0x5555 升级完成" --> WR
    CHK3 -- "0xBBBB 升级请求" --> RC
    CHK3 -- "0x0000 无任务" --> CHK4{"APP 合法 ?"}
    CHK4 -- 是 --> JP["STATE_JUMP"]
    CHK4 -- 否 --> IDLE["STATE_IDLE<br/>等握手 2 s"]
    IDLE -- "收到 0x01" --> HS
    IDLE -- "2 s 超时" --> JP
    HS["STATE_HANDSHAKE<br/>备份旧固件 / 幂等判断"] --> RC
    HS -- "CRC 一致" --> JP
    RC["STATE_RECEIVE<br/>逐包接收写 W25Q"] --> WR
    RC -- "CRC PASS" --> WR
    RC -- "CRC FAIL / 超时" --> IDLE
    WR["STATE_WRITE<br/>擦 APP 区 + 逐块写入 + 校验"] --> JP
    WR -- "失败" --> RB
    RB["STATE_ROLLBACK<br/>从备份区恢复"] --> JP
    RB -- "失败" --> IDLE
    JP["STATE_JUMP<br/>关中断 / 复位外设 / VTOR / MSP"] --> APP["APP 运行"]
```

### 关键设计点：`FLAG_NONE` 也要跳 APP

早期实现里 `FLAG_NONE` 一律进 `STATE_IDLE` 等握手，导致**不接工具端时每次冷启动设备都停在 Bootloader**。

修正后增加 APP 合法性校验：

```c
uint32_t app_sp = *((volatile uint32_t *)APP_ADDR);        /* 栈顶 */
uint32_t app_pc = *((volatile uint32_t *)(APP_ADDR + 4));  /* 复位向量 */

if ((app_sp > 0x20000000UL) && (app_sp <= 0x20005000UL) &&
    (app_pc >= APP_ADDR) && (app_pc < (APP_ADDR + APP_MAX_SIZE)))
{
    cur_state = STATE_JUMP;      /* 脱机启动 */
}
else
{
    cur_state = STATE_IDLE;      /* APP 区为空或损坏，等工具端 */
}
```

栈顶必须落在 SRAM（`0x20000000 ~ 0x20005000`，20 KB），复位向量必须落在 APP 分区。两条都满足才认为是有效固件——这条校验挡住了「Flash 被全片擦除后跳进 0xFFFFFFFF」的死机。

---

## 4. 跳转实现

跳转是 Bootloader 里最容易出问题的环节，必须按顺序完成：

```c
/* 1. 停掉所有中断源（顺序不可颠倒） */
__disable_irq();
SysTick->CTRL = 0;                    /* 关掉 SysTick 计数与中断 */
for (uint8_t i = 0; i < 3; i++)       /* F103 只有 3 组 NVIC 寄存器 */
{
    NVIC->ICER[i] = 0xFFFFFFFFU;      /* 失能全部外部中断 */
    NVIC->ICPR[i] = 0xFFFFFFFFU;      /* 清全部挂起位 */
}

/* 2. 去初始化外设 */
HAL_I2C_DeInit(&hi2c2);
HAL_SPI_DeInit(&hspi1);
HAL_UART_DeInit(&huart2);
HAL_CAN_DeInit(&hcan);

/* 3. RCC 强制复位，清除残留挂起状态 */
__HAL_RCC_GPIOA_FORCE_RESET();  /* ... RELEASE_RESET() */

/* 4. 重定向向量表 */
SCB->VTOR = APP_ADDR;

/* 5. 设 MSP 并跳转 */
__set_MSP(app_stack);
app_reset_handler_t app_reset = (app_reset_handler_t)*(uint32_t *)(APP_ADDR + 4);
app_reset();
```

**为什么 `__disable_irq()` 必须在 `HAL_Delay(1)` 之后**

`HAL_Delay` 依赖 SysTick 中断累加计数。先关中断再调 `HAL_Delay` 会永久阻塞。所以顺序是：等串口发完 → `HAL_Delay(1)` 让最后一个 tick 落地 → 再关中断。

**为什么 NVIC 只循环 3 次**

Cortex-M3 的 `NVIC->ICER` 是 8 个 32 位寄存器数组（共 240 条中断线），但 **STM32F103 只实现了 60 条中断线**，对应 `ICER[0]` 和 `ICER[1]`；写 `ICER[2]` 以后虽不报错但无效。循环 3 次是保守写法，覆盖实际实现范围。

---

## 5. APP 任务划分

| 任务 | 优先级 | 栈（字） | 周期 | 职责 |
| --- | --- | --- | --- | --- |
| `canCmdTask` | High | 256 | 事件驱动 | 等 CAN 队列，处理 `0x101/0xAA` 升级命令 |
| `ledTask` | AboveNormal | 128 | 500 ms | PC13 心跳 |
| `monitorTask` | Low | 256 | 200 ms | 初始化 confirm、喂狗、观察期检查 |
| `printTask` | Low | 256 | 1 s | 打印运行状态 |
| `sensorTask` | BelowNormal | 192 | 1 s | SHT30 采集、10 点滑窗、每 5 s 投递一条 |
| `storageTask` | BelowNormal | 256 | 阻塞 | 取队列写 W25Q 环形日志、周期回读自检 |

**栈配置依据**

`configCHECK_FOR_STACK_OVERFLOW = 2` + `uxTaskGetStackHighWaterMark` 实测：`canCmdTask` 最低水位 210 字（配置 256），余量 46 字。其余任务余量均 > 100 字。

**堆用量**

`configTOTAL_HEAP_SIZE = 8192`，实测启动后 `xPortGetFreeHeapSize()` 返回 1664 字节。曾因误留 CubeMX 默认任务（128 字栈 + TCB ≈ 604 B）降到 1056，删除后恢复。

---

## 6. 中断与并发

### I2C2 总线共享

AT24C02（EEPROM）与 SHT30（温湿度）共用 I2C2（PB10/PB11）。两个任务并发访问会导致时序错乱，用普通互斥量串行化：

```c
if (osMutexWait(i2c2MutexHandle, 100) == osOK)
{
    HAL_I2C_Master_Transmit(&hi2c2, ...);
    osMutexRelease(i2c2MutexHandle);
}
```

### 串口打印互斥

多个任务同时 `printf` 会让输出交错成乱码。方案是**递归互斥锁 + 整行锁**双层结构：

- `app_dbg.h` 提供 `DBG_LOCK() / DBG_UNLOCK() / DBG_SEND(buf, len)`
- `fputc` 内部也取同一把递归锁（`configUSE_RECURSIVE_MUTEXES = 1`）
- `fputc` 中判断 `(__get_PRIMASK() & 1U) == 0U`，避免中断上下文取锁导致死锁

只用普通互斥量不行：外层已持锁时 `printf` 内部的 `fputc` 再取同一把锁会自锁死。递归锁允许同一任务重入。

---

## 7. 模块职责

| 模块 | 位置 | 职责 |
| --- | --- | --- |
| `bootloader.c` | Bootloader | 7 状态机、协议解析、EEPROM 断点、回滚、跳转 |
| `flash_if.c` | Bootloader | 片内 Flash 页擦除 / 半字编程封装 |
| `w25q64.c` | 共用 | SPI Flash 读 / 页写 / 扇区擦 |
| `at24c02.c` | 共用 | EEPROM 字节读写（8 B 页边界处理） |
| `can_drv.c` | 共用 | CAN 初始化、滤波器、收发封装 |
| `app_ota_confirm.c` | APP | 新固件识别、5 s 观察期、标志清除 |
| `app_sensor_log.c` | APP | SHT30 驱动 + CRC8 + 滑窗滤波 + 环形日志 |
| `app_dbg.h` | APP | 打印互斥封装 |
