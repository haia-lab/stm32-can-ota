# 可靠性设计

## 1. 威胁模型

升级与运行过程中可能出现的坏情况，以及对应的防护：

| 威胁 | 后果 | 防护 |
| --- | --- | --- |
| 传输丢包 / 乱序 | 固件内容错乱 | 序号 + ACK + 重传 |
| 传输中掉电 | 固件只收了一半 | EEPROM 断点 + 续传 |
| 写 Flash 失败 | APP 区残缺，无法启动 | 写前备份 + 失败计数 + 回滚 |
| 新固件本身有 bug，启动即崩 | 设备变砖 | 观察期确认 + 崩溃检测标记 |
| 程序跑飞 / 死循环 | 设备无响应 | 独立看门狗 |
| 扇区擦除耗时过长 | 误触发看门狗 | 超时窗口留 8 倍余量 + 自测时手动喂狗 |
| 反复调试验证 | Flash / EEPROM 磨损 | 幂等升级 + EEPROM 批量写 |

---

## 2. 升级标志状态机

AT24C02 地址 `0x00`，2 字节：

| 值 | 名称 | 含义 | 谁写 |
| --- | --- | --- | --- |
| `0x0000` | `FLAG_NONE` | 无待办任务 | Bootloader / APP |
| `0xBBBB` | `FLAG_RECEIVING` | 请求升级 / 正在接收 | APP / Bootloader |
| `0xAAAA` | `FLAG_UPGRADE_READY` | 接收完成，待写入 | Bootloader |
| `0x5555` | `FLAG_UPGRADE_DONE` | 已写入，待确认 | Bootloader |

```mermaid
stateDiagram-v2
    [*] --> NONE
    NONE --> RECEIVING: APP 收到 0xAA
    RECEIVING --> READY: CRC 校验通过
    READY --> DONE: 写入片内 + 校验通过
    DONE --> NONE: APP 观察期满确认
    RECEIVING --> NONE: 超时 / 重传超限 / CRC 失败
    READY --> NONE: 擦写失败（随后回滚）
    DONE --> ROLLBACK: 未确认且再次上电
    ROLLBACK --> NONE: 恢复并校验通过
```

启动时先做合法性校验：不属于上述四个值的直接清为 `FLAG_NONE` 并清零失败计数，避免 EEPROM 位翻转导致状态机卡死。

---

## 3. 三级回滚

回滚不是「一个条件」，而是三个互相独立、覆盖不同失败模式的触发点。

### 第一级：连续失败计数

```c
if (g_fail_cnt >= MAX_FAIL_CNT)   /* 3 次 */
    cur_state = STATE_ROLLBACK;
```

计数增加点：

- 握手阶段备份旧 APP 失败（擦除失败、写入失败、回读比对不一致）
- 擦除 APP 分区失败
- 逐块写入片内 Flash 失败
- 写入后回读校验不一致

只在**写入阶段**失败时累加，成功写入后由 APP 确认时清零。

备份失败的处理有个细节：只有备份**成功**才把 `backup_valid` 置 1。若本次备份失败但 `backup_valid` 原本就是 1（上一版备份仍有效），则不覆盖该标志——此时本次升级可以继续，回滚仍然可用旧备份；若原本就没有备份，`backup_valid` 保持 0，后续回滚会走「无有效备份，绝不擦 APP 区」分支，而不是拿一份残缺备份去覆盖。

### 第二级：观察期未确认

Bootloader 写完固件、校验通过后，把标志置为 `0x5555` 再跳转。APP 启动后读到 `0x5555`，进入 5 秒观察期：

```c
if (HAL_GetTick() - s_boot_tick < APP_CONFIRM_DELAY_MS) return;   /* 5000 ms */
/* 观察期满，认定固件可运行 */
AT24C02_Write(EEPROM_FLAG_ADDR, &none, 2);        /* 0x0000 */
AT24C02_Write(EEPROM_FAIL_CNT_ADDR, &zero, 1);
AT24C02_Write(EEPROM_APP_BOOT_MARK_ADDR, &zero, 1);
```

**为什么是 5 秒**

需要覆盖「跑起来但不干活」的情况——外设初始化失败、任务创建失败、看门狗没喂上。这类问题通常在前几秒内就会暴露（本项目实测 APP 从上电到 `FreeRTOS running` 约 200 ms，到看门狗首次超时 3.2 s）。5 秒 = 看门狗至少一次完整超时周期 + 余量。

### 第三级：崩溃检测标记

前两级都拦不住一种情况：**APP 跳过去之后直接 HardFault，卡在死循环里，既没确认也没复位。**

方案是加一个 1 字节标记（EEPROM `0x18`）：

| 时刻 | 动作 |
| --- | --- |
| Bootloader 决定跳新固件前（标志 = `0x5555`） | 写 `0x5A` |
| APP 稳定跑满观察期 | 清 `0x00` |
| 下次上电，Bootloader 读到 `0x5A` | 判定上次那个 APP 从未活过来 → 回滚 |

```c
uint8_t boot_mark = 0;
AT24C02_Read(EEPROM_APP_BOOT_MARK_ADDR, &boot_mark, 1);

if (boot_mark == APP_BOOT_MARK)
{
    uint8_t backup_valid = 0;
    AT24C02_Read(EEPROM_BACKUP_VALID_ADDR, &backup_valid, 1);

    if (backup_valid == 1)  cur_state = STATE_ROLLBACK;
    else                    /* 无备份可用，清标记回 IDLE 等工具端 */
}
```

**三个必须注意的边界**

1. **只在标志为 `0x5555` 时写标记。** 正常冷启动（`FLAG_NONE`）不写，否则老固件不认识这个标记，会被永久判为崩溃、每次上电都回滚。
2. **回滚成功后必须清标记。** 回滚恢复的是旧固件，旧固件可能没有清标记的代码。不清就会形成「回滚 → 下次上电又判崩溃 → 再回滚」的无限擦写循环。
3. **回滚后的跳转不能重写标记。** 回滚函数在跳转前已把标志置为 `FLAG_NONE`，而写标记的条件是 `0x5555`，天然不成立。

### 回滚执行流程

```c
/* 1. 无有效备份，绝不擦 APP 区 */
if (backup_valid != 1) { 清失败计数; cur_state = STATE_IDLE; return; }

/* 2. 擦除损坏的 APP 分区 */
FlashIF_EraseApp();

/* 3. 从 W25Q 备份区逐块恢复 */
while (offset < APP_MAX_SIZE)
{
    W25Q_Read(W25Q_BACKUP_ADDR + offset, buf, op_len);
    FlashIF_Write(offset, buf, op_len);
    offset += op_len;
}

/* 4. 逐块回读比对 */
FlashIF_Read(offset, flash_buf, op_len);
W25Q_Read(W25Q_BACKUP_ADDR + offset, backup_buf, op_len);
/* 逐字节比较 */

/* 5. 只有比对通过才清标志、清计数、清崩溃标记，然后跳转 */
```

**校验失败时不清任何标志。** 这样下次上电还能再试一次回滚，而不是把一个坏的 APP 区当作正常固件跳进去。

实测回滚耗时约 2.2 秒（擦 32 KB + 写 32 KB + 全块比对）。

---

## 4. 独立看门狗

### 参数选择

| 项 | 值 |
| --- | --- |
| 预分频 | 64 |
| 重装载值 | 2000 |
| 标称超时 | 3.2 s |
| LSI 实际范围 | 30 ~ 60 kHz（对应 2.1 ~ 4.2 s） |

**为什么是 3.2 秒而不是 1.6 秒**

系统最长单次阻塞操作是 W25Q 扇区擦除，约 400 ms。3.2 秒给出 8 倍余量，同时仍能在 APP 挂死后 3 秒左右触发复位——足够快，不影响用户体验。

### 调试兼容

```c
/* main.c 的 USER CODE BEGIN SysInit 段 */
DBGMCU->CR |= DBGMCU_CR_DBG_IWDG_STOP;
```

断点停下时冻结看门狗计数，否则单步调试必然被复位。

### 开关位置

`APP_IWDG_ENABLE` 定义在 `iwdg.h` 而不是 `freertos.c`，因为 `main.c`（初始化）和 `freertos.c`（喂狗）都要引用。

### 防 CubeMX 覆盖

CubeMX 重新生成会把 `iwdg.c` 的重装载值改回工具里的默认值。对策是在 `USER CODE BEGIN IWDG_Init 2` 段强制覆盖：

```c
hiwdg.Init.Prescaler = IWDG_PRESCALER_64;
hiwdg.Init.Reload    = 2000;      /* 3.2 s */
HAL_IWDG_Init(&hiwdg);
```

`USER CODE` 段不会被 CubeMX 删除，这是唯一可靠的位置。

### 验证方法

注释掉 `monitorTask` 里的 `HAL_IWDG_Refresh(&hiwdg)`，上电后应看到设备每 3 秒左右重复一遍完整的启动日志：

```
[BOOT] Bootloader Start
[BOOT] Flag: 0x0000, FailCnt: 0
[BOOT] App valid, jump
[APP] entered main
```

看到就说明超时复位生效。

---

## 5. 环形日志

### 布局

| 项 | 值 |
| --- | --- |
| 起始地址 | W25Q `0x00010000` |
| 大小 | 64 KB（16 扇区） |
| 单条记录 | 8 B（`tick_sec` 4 B + `temp_x100` 2 B + `humi_x100` 2 B） |
| 每扇区 | 512 条 |
| 总容量 | 8192 条 |
| 写入频率 | 每 5 秒一条（10 点滑窗后的均值） |
| 覆盖时长 | 约 11.4 小时 |

### 写指针持久化

写指针存在 EEPROM `0x20`（4 字节），每 128 条存一次。这个地址避开了 `0x00 ~ 0x16` 的升级标志区。

### 掉电续写

上电时 `AppLog_Init()` 读取 EEPROM 指针，然后**从该位置向后扫描最多 128 条，找第一个全 `0xFF` 的空位**作为续写点：

```c
/* 逐条检查，全 0xFF 说明是空白区 */
for (i = 0; i < LOG_PTR_SAVE_EVERY; i++)
{
    W25Q_Read(addr, &rec, LOG_RECORD_SIZE);
    if (is_all_ff(&rec)) { write_off = addr; break; }
    addr += LOG_RECORD_SIZE;
}
/* 连续扫满 128 条仍无空位 → 保守回退到扇区头 */
```

**为什么不能简单「对齐到扇区头」**

最初的实现是「指针落在扇区中间就擦整个扇区、从扇区头重写」。这会导致两个问题：

1. 每次上电都丢掉整个扇区的历史数据
2. 指针比实际写入位置落后 1 ~ 127 条时（因为每 128 条才存一次），上电会误判并擦掉有效数据

实测现象：`card=16` 断电重启后变成 `card=2`，历史全丢。改成扫描找空位后，`card=172` 重启变 `card=174`，正常续写。

### 环形覆盖

写到日志区末尾时回绕到起点，并把对应扇区整块擦除：

```c
if (write_off >= LOG_BASE_ADDR + LOG_AREA_SIZE)
    write_off = LOG_BASE_ADDR;

if ((write_off % LOG_SECTOR_SIZE) == 0)   /* 扇区首地址先擦 */
{
    W25Q_EraseSector(write_off);
    s_erase_count++;
}
```

### 自测验证

提供编译期开关 `LOG_SELFTEST_ENABLE`（正常固件为 0），打开后上电灌入 8300 条假记录（比 8192 多一圈），验证回绕与扇区擦除：

```
[LOG] selftest: recs=8300, ms=2625, erased=17, wrap=1, ptr=864
```

| 指标 | 期望 | 实测 |
| --- | --- | --- |
| 擦除次数 | 16 扇区 + 回绕再擦 1 次 = 17 | 17 ✓ |
| 回绕次数 | 1 | 1 ✓ |
| 最终指针 | (8300 - 8192) × 8 = 864 | 864 ✓ |
| 耗时 | 预估约 17 s | 2625 ms（远快于预估） |

自测循环里每 128 条手动喂一次狗，否则 2.6 秒的连续擦写会撞上 3.2 秒超时窗口。

---

## 6. 打印互斥

多任务 `printf` 交错是嵌入式里最常见的可观测性问题。方案演进过三代：

| 方案 | 问题 |
| --- | --- |
| 只给 `fputc` 加锁 | 一行被拆成多次 `fputc`，任务切换仍发生在字符之间 → 仍交错 |
| 普通互斥量 + 整行锁 | 外层持锁时 `printf` 内部 `fputc` 再取同一把锁 → 自锁死 |
| **递归互斥量 + 整行锁** | 解决 |

```c
/* app_dbg.h */
#define DBG_LOCK()   do { if (dbgMutex && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) \
                              xSemaphoreTakeRecursive(dbgMutex, portMAX_DELAY); } while (0)
#define DBG_UNLOCK() do { if (dbgMutex && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) \
                              xSemaphoreGiveRecursive(dbgMutex); } while (0)
#define DBG_SEND(buf, len) do { DBG_LOCK(); HAL_UART_Transmit(&huart2, (uint8_t*)(buf), (len), 200); DBG_UNLOCK(); } while (0)
```

`FreeRTOSConfig.h` 需开 `configUSE_RECURSIVE_MUTEXES = 1`。

`fputc` 里额外加中断上下文判断，避免在中断中取锁导致死锁：

```c
if (dbgMutex != NULL &&
    xTaskGetSchedulerState() == taskSCHEDULER_RUNNING &&
    (__get_PRIMASK() & 1U) == 0U)
{
    xSemaphoreTakeRecursive(dbgMutex, portMAX_DELAY);
    HAL_UART_Transmit(...);
    xSemaphoreGiveRecursive(dbgMutex);
}
else
{
    HAL_UART_Transmit(...);   /* 中断上下文直接发，不取锁 */
}
```

---

## 7. 可靠性验证清单

| 场景 | 构造方法 | 预期 |
| --- | --- | --- |
| 传输丢包 | 逻辑分析仪干扰 / 拔 CAN 线 1 秒 | 触发 `0x05`，工具端跳转重发，升级继续 |
| 传输中掉电 | 发到 50% 时断电 | 重新上电后从断点续传 |
| 新固件崩溃 | 升级后 5 秒内断电 | 下次上电 `App crashed last boot, rollback` |
| 看门狗 | 注释 `HAL_IWDG_Refresh` | 3 秒周期复位 |
| 环形覆盖 | `LOG_SELFTEST_ENABLE = 1` | 17 擦除 / 1 回绕 / ptr=864 |
| 幂等 | 同版本重复复位工具端 | 3 秒内返回，零擦写 |
| 脱机启动 | 不接工具端，直接上电 | `App valid, jump` 进 APP |
