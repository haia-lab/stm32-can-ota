# 踩坑记录

按「现象 → 排查 → 根因 → 修复」记录本项目里 16 个真实问题。前 12 条是真机复现；§13、§14 是验收时走查代码发现的防御性缺陷；§15 是修 §13 时引入、又在真机自测第一轮抓到的回归；§16 是 -O2 优化后实测暴露的 ACK 丢失问题（尚未修复，已定位根因）——它本身就是改完必须测失败路径的最好例子。

---

## 1. 跳转 APP 必 HardFault

**现象**

`[WRITE] verify pass, jump app` 之后没有任何输出，设备静默。调试器停在 `HardFault_Handler`，`LR` 指向 `xPortSysTickHandler`。

**排查**

1. 确认 APP 单独烧录能正常跑 → 固件本身没问题
2. 确认跳转前已设 `SCB->VTOR = APP_ADDR` → 正确
3. 单步跟到 `app_reset()` 前，发现 `SysTick->CTRL` 的 `TICKINT` 位仍为 1 → 中断还开着

**根因**

`SCB->VTOR` 切到 APP 向量表的瞬间，如果 SysTick 中断恰好到来，CPU 会去 APP 向量表的 SysTick 槽位取函数地址——那里填的是 FreeRTOS 的 `xPortSysTickHandler`。而此时 FreeRTOS 调度器还没启动，`pxCurrentTCB` 是空指针，第一次解引用就 HardFault。

**修复**

跳转前按顺序关中断源：

```c
__disable_irq();
SysTick->CTRL = 0;
for (uint8_t i = 0; i < 3; i++) { NVIC->ICER[i] = 0xFFFFFFFFU; NVIC->ICPR[i] = 0xFFFFFFFFU; }
```

顺序不能颠倒：先 `__disable_irq()` 再写 `SysTick->CTRL`，否则关 SysTick 的过程中可能又进一次中断。

**教训**

Bootloader 跳 APP 的本质是「把 CPU 交给另一个程序」，交接前必须把**所有可能打断交接的东西**停掉。中断、DMA、外设时钟状态，一个都不能留。

---

## 2. 多任务 printf 输出交错

**现象**

```
[APP] [SENSOR] addr=0x44
entered main
[APP] W25Q64 OK
```

一行被拆成两半，中间插进别的任务的输出。

**排查**

初版只给 `fputc` 加了互斥量，但交错仍然出现——说明锁的粒度不够。

**根因**

`printf("...")` 内部会调用多次 `fputc`。加锁在 `fputc` 上，等于每个字符加一次锁，任务切换照样能发生在字符之间。

**修复**

改成两层：

1. **整行锁**：`DBG_LOCK()` 包住整个 `printf`
2. **递归锁**：`fputc` 内部也取同一把锁，用 `xSemaphoreCreateRecursiveMutex()`

必须递归，因为外层已持锁时 `fputc` 会再取一次，普通互斥量直接自锁死。

**教训**

锁的粒度要匹配「不可分割的语义单元」。日志的语义单元是**一行**，不是**一个字符**。

---

## 3. EEPROM 每包写一次，寿命告急

**现象**

算了一下：单次升级 5971 包 × 2 次写（offset + seq）= 11942 次。AT24C02 标称 100 万次擦写寿命，**按这个量级只够升级约 84 次**。调试期每天升 10 次，不到 9 天就废。

**修复**

改成每 16 包写一次：

```c
if ((expect_seq % 16) == 0) { /* 写 offset 和 seq */ }
```

单次升级写次数从 11942 降到 746，可升级次数提升到约 1340 次，寿命延长 16 倍。代价是掉电后最多重传 16 包（64 字节），可以忽略。

**教训**

**存储介质寿命是一个必须提前算的量**，不是等坏了再想。做任何周期性写非易失存储的设计，先算「一天写多少次 × 能撑多少天」。

---

## 4. CubeMX 重新生成把手工修改全冲掉

**现象**

按建议去 `.ioc` 里勾选 IWDG 并重新生成代码后：

- `iwdg.c` 的 `Reload` 从 2000 变回 1000（超时从 3.2 s 变 1.6 s）
- `freertos.c` 里已经删掉的 `defaultTask` 四处全部复活
- `main.c` 里多出一行裸的 `MX_IWDG_Init()`
- **堆从 1664 字节掉到 1056 字节**

**根因**

CubeMX 以 `.ioc` 为唯一真相源，重新生成时会用模板覆盖 `/* USER CODE BEGIN */` 之外的**全部**内容。手工改的代码只要不在 USER CODE 段内，一律丢失。

`defaultTask` 复活后，128 字栈 + TCB ≈ 604 字节，正好对上 1664 - 1056 = 608 的差值。

**修复**

| 项 | 做法 |
| --- | --- |
| IWDG 重装载值 | 在 `USER CODE BEGIN IWDG_Init 2` 段强制覆盖并再调一次 `HAL_IWDG_Init()` |
| `defaultTask` | 重新删除四处；并在 `.ioc` 的 Tasks and Queues 里同步删除 |
| 裸 `MX_IWDG_Init()` | 重新包回 `#if APP_IWDG_ENABLE` |

**教训**

用 CubeMX 的项目，**所有手工修改必须落在 USER CODE 段内**。如果某个配置无法在 USER CODE 段里表达（比如删除任务），就必须同步改 `.ioc`，否则下次生成等于回滚。

另外一个具体信号：**堆用量突然掉了 600 字节左右，先查是不是 defaultTask 回来了。**

---

## 5. 掉电续写失效，历史日志全丢

**现象**

临时把 `LOG_PTR_SAVE_EVERY` 改成 4 方便观察。写入到 `card=16` 时断电，重新上电后 `card=2`——不是从 16 继续，而是回到了很早的位置。

**排查**

打印上电时从 EEPROM 读到的指针和实际扇区内容，发现指针位置之后的数据是有效的，但被擦掉了。

**根因**

原实现：

```c
if (ptr % SECTOR_SIZE != 0)
{
    EraseSector(ptr 所在扇区);   /* 无条件擦整个扇区 */
    ptr = 扇区起始地址;          /* 从扇区头重写 */
}
```

两个问题：

1. 指针只要落在扇区中间，整个扇区的历史数据就没了
2. 指针每 4 条才存一次，实际写入位置可能比指针超前 1 ~ 3 条。上电时看到「指针位置有数据」，误判为「扇区已满需重写」，把刚写的数据擦掉

**修复**

改成**从指针位置向后扫描，找第一个全 `0xFF` 的空位**：

```c
addr = ptr;
for (i = 0; i < LOG_PTR_SAVE_EVERY; i++)
{
    W25Q_Read(addr, &rec, 8);
    if (全 0xFF) { write_off = addr; break; }
    addr += 8;
}
/* 扫满仍无空位 → 保守回退到扇区头 */
```

**效果**

`card=172` 断电重启后 `card=174`，正常续写。同时解决了「指针落后 1~N 条」的误判。

**教训**

**用「数据本身」判断写到哪了，比用「存的指针」更可靠。** 指针是缓存，数据是真相。凡是「指针 + 数据」双写的一致性场景，恢复逻辑都应该以数据为准。

---

## 6. SHT30 一个字节都读不到

**现象**

```
[SENSOR] read fail, keep last value
[SENSOR] read fail, keep last value
...
```

每秒刷一次，永远读不到数据。

**排查过程（两个独立的 bug 叠在一起）**

**Bug A：打印逻辑写错**

```c
if (err) fail_cnt++;
if (fail_cnt == 3) printf("read fail");   /* 错误 */
```

`fail_cnt` 涨到 3 之后 `fail_cnt++` 仍在执行，`== 3` 只有一瞬间成立——但实际观察到每秒都在打，说明还有别的问题。检查后发现真正的写法是 `if (fail_cnt >= 3)`，那当然每秒都打。

改成「只在刚到达 3 时打一次」，并把打印内容改成带错误码 `[SENSOR] read err=%d`。

**Bug B：命令字与读取时序不匹配**

原来用 `0x2C06`：

| 位 | 含义 |
| --- | --- |
| `0x2C` | 高重复性测量 |
| 末位 `6` | **时钟拉伸使能** |

时钟拉伸（clock stretching）的含义是：传感器没准备好时会把 SCL 拉低，主机必须等它释放。但代码流程是「发命令 → `HAL_Delay(15)` → 直接读」，这是**无时钟拉伸**的配合方式。两种模式冲突，总线直接异常。

改成 `0x2400`（高重复性、**关闭时钟拉伸**），等待时间从 15 ms 加到 20 ms。

**修复后**

读到真实数据：21.94 ℃ / 51.56 %RH，后续多轮 23.02 / 49.17、23.55 / 47.30 等，全部合理。

**教训**

1. **传感器的命令字每一位都有含义**，不能抄个能用的数值就走。要看数据手册的位定义表。
2. **「发命令 → 延时 → 读」和「时钟拉伸」是互斥的两种时序**，选了延时读取就必须关掉时钟拉伸。
3. 错误打印要带错误码，否则「读失败」这三个字对排查毫无帮助。

---

## 7. 工具端重传判断写错，连续 4 次实测才定位

**现象**

升级进行到某个位置后卡住，工具端不断打印重试，设备端持续回 `0x05`，但两边永远对不上。

**排查**

这个 bug 花了 4 轮真机实测才定位，因为**表象一直在变**：

| 轮次 | 观察 | 误判方向 |
| --- | --- | --- |
| 1 | 传输到一半停住 | 以为 CAN 丢包率太高 |
| 2 | 加了 CAN 错误寄存器打印，ESR/TEC/REC 全为 0 | 排除总线错误 |
| 3 | 发现设备一直在发 `0x05`，但工具端没跳转 | 以为 `0x05` 解析错 |
| 4 | 打印 `g_retry_seq` 和 `send_cnt` 的实际值 | 定位到判断条件写反 |

**根因**

```c
/* 错误写法 */
if (g_retry_seq != send_cnt) { 跳转; }
```

`g_retry_seq` 是设备期望的序号，`send_cnt` 是工具端当前序号。正常情况下两者本来就**不相等**（设备期望下一个，工具端刚发完当前）——所以这个条件永远成立，工具端每包都在跳转，然后又把 `send_cnt` 设回同一个值……

**修复**

改成显式标志位，由解析 `0x05` 的地方置位：

```c
/* can_wait_ack 里 */
if (rx_data[0] == 0x05) { g_retry_seq = ...; g_retry_flag = 1; }

/* 主循环顶部 */
if (g_retry_flag) { g_retry_flag = 0; send_cnt = g_retry_seq; offset = send_cnt * 4; }
```

**教训**

**用「值的比较」推断「事件的发生」是不可靠的。** 需要表达「刚刚收到了重传请求」这个事件，就该用一个显式的事件标志，而不是去比两个本该不相等的值。

另外：**CAN 的错误寄存器（ESR/TEC/REC/LEC）要提前接入日志**。它在第 2 轮直接排除了一整类可能性，省了大量时间。

---

## 8. 工具端固件版本与 APP 实际 bin 不同步

**现象**

编译显示成功，但推过去的固件 CRC 和设备算出来的不一致；或者推送长度和最新编译的 bin 对不上（29516 vs 29636）。

**根因**

用 `UV4.exe -b` 命令行编译时，如果 Keil GUI 已经打开了同一个工程，命令行会把编译请求**转交给 GUI 实例并立刻返回**。脚本以为编译完了，马上去读 `APP.bin` 生成 `app_bin.h`，此时 bin 还没写盘——生成的是上一版。

**修复**

1. 编译后 `Start-Sleep -Seconds 8` 再读产物
2. 生成 `app_bin.h` 时从 `APP.bin` 的实际字节数取 `APP_BIN_LEN`，不写死
3. 工具端启动时打印真实长度：`[OTA TOOL] Start, Firmware len: 23884 B (packets: 5971)`，和设备收到的 `total_len` 一对就知道是否同步

**教训**

**构建流程的时序假设要显式验证。** 「命令返回了」不等于「任务完成了」，尤其是把请求转交给另一个进程的场景。

---

## 9. `CanDrv_Send` 返回 OK 不代表 ACK 送达

**现象**

握手日志 `[HANDSHAKE] ack sent, ret=0`，看起来一切正常，但工具端收不到应答。

**根因**

`CanDrv_Send` 封装的 `HAL_CAN_AddTxMessage` 只要把报文放进发送邮箱就返回 `HAL_OK`。此时报文还在等总线仲裁，如果总线上没有其他节点（或对方没开），发送会一直失败/重试，最终进入错误状态——但函数早已返回成功。

**修复**

不能靠 `ret` 判断送达。可靠的判断方式是**等对端回一个应答帧**，这也是协议里 `0x02 / 0x04 / 0x07` 存在的原因。

**教训**

**发送成功 ≠ 对方收到。** 任何跨设备通信的确认必须来自对端的显式应答，不能依赖本端的发送返回值。这条对 UART、SPI、CAN 全部适用。

---

## 10. 每次冷启动都跑一遍 Bootloader

**现象**

不接工具端，直接给设备上电，串口输出：

```
[BOOT] Bootloader Start
[BOOT] Flag: 0x0000, FailCnt: 0
[IDLE] wait for handshake...
```

等 2 秒才跳 APP。用户以为「设备坏了，每次上电都要升级」。

**根因**

`state_init_handle` 里 `FLAG_NONE` 一律走 `cur_state = STATE_IDLE`。而 APP 确认固件后正好把标志清成 `FLAG_NONE`——所以每次正常冷启动都停在 Bootloader 等握手。

**修复**

增加 APP 合法性校验，合法则直接跳转：

```c
if (g_upgrade_flag == FLAG_NONE)
{
    uint32_t app_sp = *(volatile uint32_t *)APP_ADDR;
    uint32_t app_pc = *(volatile uint32_t *)(APP_ADDR + 4);

    if ((app_sp > 0x20000000UL && app_sp <= 0x20005000UL) &&
        (app_pc >= APP_ADDR && app_pc < APP_ADDR + APP_MAX_SIZE))
        cur_state = STATE_JUMP;
    else
        cur_state = STATE_IDLE;
}
```

**教训**

**状态机的「默认分支」必须覆盖「正常情况」，而不是「异常情况」。** 「没标志」= 正常启动，不是「等升级」。这类错误在开发期因为总是接着工具端所以看不出来，一脱机就暴露——**必须专门测一次「什么都不接，直接上电」**。

---

## 11. 修改后设备卡在 3 秒复位循环，只能 ST-Link 救

**现象**

验证看门狗后设备每 3 秒重启一次，工具端推不进固件——因为 Bootloader 一看 `Flag=0x5555` 就直接跳 APP，压根不回 CAN 握手。

**根因**

`FLAG_UPGRADE_DONE` 分支的设计是「已写入，跳转试跑」，但试跑失败后没有回到「可接收升级」状态的路径。设备陷入「跳转 → APP 崩 → 看门狗复位 → 再跳转」的循环。

**恢复手段**

临时打开 `bootloader.c` 里的 `FORCE_CLEAR_FLAG`：

```c
#define FORCE_CLEAR_FLAG 1   /* 上电强制清零所有升级状态 */
```

编译后**用 ST-Link 烧 Bootloader**（Flash Download 必须选 **Erase Sectors**，选 Full Chip 会把 APP 区一起擦掉），上电得到 `Flag: 0x0000` → 进 IDLE → 推新固件 → 恢复后改回 0。

**最终修复**

后来加的「崩溃检测标记」（见 `03-reliability.md` §3）正是为了自动处理这种情况，不必再靠 ST-Link。

**教训**

1. **一定要留一个「恢复入口」**。任何会改 EEPROM 状态的固件，都要有办法在不拆机、不烧写的情况下清零。
2. **烧 Bootloader 时 Erase 选 Sectors 不选 Full Chip**，这是操作层面的常识但极易踩。
3. 「试跑失败」必须有回退路径，否则就是死循环。

> **补记（11/29 又踩了一次）**：用 STM32 ST-Link Utility 的 "Full chip erase" 按钮重烧 Bootloader，把整片 64KB 一起擦了。结果上电变成 `App invalid, stay idle`——`0x08008000` 处的 APP 没了。
>
> 当时第一反应是"是不是幂等判断认为固件没变所以不升级"，其实是两回事：幂等判断发生在**握手阶段**（工具端发 `0x01` 时比对 CRC），而 `App invalid` 是**上电启动**时读 `0x08008000` 的栈顶/复位向量失败。**擦除范围是整个芯片，跟 Bootloader 自己的 32KB 大小无关。**
>
> 这个坑的正面价值是：Full Chip Erase 之后设备就处在"APP 区为空"的状态，正好用来测"无 APP 可备份"这条路径——**失败路径很难自然构造，但 Full Chip Erase 一秒就能造出来**。

---

## 12. 环形日志自测被看门狗打断

**现象**

打开 `LOG_SELFTEST_ENABLE = 1` 灌 8300 条记录，跑到一半设备复位，`[LOG] selftest` 那行永远打不出来。

**根因**

连续擦写 17 个扇区，耗时超过 3.2 秒的看门狗窗口。而自测代码在 `monitorTask` 之外，没有喂狗。

**修复**

自测循环里每 128 条喂一次：

```c
for (i = 0; i < LOG_SELFTEST_COUNT; i++)
{
    AppLog_Append(&rec);
    if ((i % 128) == 0) HAL_IWDG_Refresh(&hiwdg);
}
```

**教训**

**任何长耗时操作都要评估与看门狗窗口的关系。** 如果单次操作接近超时时间，要么拆分、要么在中间喂狗。这个项目里正常路径最长的单次操作是扇区擦除（约 400 ms），3.2 秒窗口有 8 倍余量——但自测路径不同，不能套用同一个假设。

---

## 13. 备份"成功"了，但备份可能是坏的

**现象**

代码走查时发现：握手阶段备份旧 APP 的代码完全不检查返回值。

```c
while (backup_erase_addr < W25Q_BACKUP_ADDR + APP_MAX_SIZE)
{
    W25Q_EraseSector(backup_erase_addr);          /* 返回值没接 */
    backup_erase_addr += W25Q_SECTOR_SIZE;
}
while (offset < APP_MAX_SIZE)
{
    W25Q_Write(W25Q_BACKUP_ADDR + offset, buf, op_len);  /* 返回值没接 */
    offset += op_len;
}
AT24C02_Write(EEPROM_BACKUP_VALID_ADDR, &backup_valid, 1);  /* 无条件置 1 */
```

**根因**

`W25Q_EraseSector` / `W25Q_Write` 失败时返回非 `W25Q_OK`，但返回值被丢弃；随后 `backup_valid` 被无条件置 1。一旦备份区写坏，回滚会拿一份**残缺备份**去覆盖 APP 区——比不回滚更危险，因为"回滚"本来是为了救命。

**修复**

1. 擦除、写入的返回值逐个检查，任一失败立即放弃备份。
2. 每写完一块，从备份区**回读并逐字节比对**——写返回 OK 不代表数据正确。
3. 只有全部成功才置 `backup_valid = 1`；失败时累加 `g_fail_cnt`。
4. 失败时如果原来已有有效备份（`backup_valid` 原本是 1），不覆盖该标志，保留上一版备份——本次升级仍可继续。

```c
if (backup_ok)
{
    backup_valid = 1;
    AT24C02_Write(EEPROM_BACKUP_VALID_ADDR, &backup_valid, 1);
}
else
{
    g_fail_cnt++;
    AT24C02_Write(EEPROM_FAIL_CNT_ADDR, &g_fail_cnt, 1);
}
```

**教训**

**"备份成功"要由回读来证明，不能由"函数没报错"来推断。** 凡是"先备份、后破坏性操作"的流程，备份这一步必须自带校验；否则备份本身就是一个未经验证的假设。

---

## 14. 校验失败不设状态，设备卡在无限重擦

**现象**

代码走查发现：`state_write_handle()` 回读校验失败时只把 `verify_ok` 置 0 然后 `break`，函数返回时 `cur_state` 仍然是 `STATE_WRITE`。

**根因**

主循环下一轮又进 `state_write_handle()`，从擦除开始重来。只要这次校验一直失败（Flash 坏块、W25Q 缓存损坏），设备就会无限循环：擦 32KB → 写 32KB → 校验失败 → 再擦……既不回滚，也不报错，看起来像"卡死"。

**修复**

校验失败直接转入回滚；有备份就恢复旧固件，没有备份就清失败计数回 IDLE 等工具端。

```c
if (verify_ok)
{
    /* 校验栈顶、置 FLAG_UPGRADE_DONE、跳转 */
}
else
{
    g_fail_cnt++;
    AT24C02_Write(EEPROM_FAIL_CNT_ADDR, &g_fail_cnt, 1);
    HAL_UART_Transmit(&huart2, (uint8_t*)"[WRITE] verify fail, rollback\r\n", 32, 100);
    cur_state = STATE_ROLLBACK;
    return;
}
```

**教训**

**状态机的每个分支都必须有出口。** 写完一个 `if`，要问一句"else 呢"；尤其是"失败"分支，它才是状态机真正要处理的情况。这个 bug 和 §10 的"FLAG_NONE 默认分支"是同一类错误：只覆盖了正常路径。

---

## 15. 修 §13 时引入的回归：没有 APP 可备份，却被判成"备份失败"

**现象**

修完 §13 重新烧录后，第一次升级（此时 APP 区为空，栈顶是 `0xFFFFFFFF`）串口打出：

```
[HANDSHAKE] no valid app, skip backup
[HANDSHAKE] backup fail, fail_cnt=1
```

"没有合法 APP"和"备份失败"同时出现，自相矛盾，而且失败计数被无端加了 1。

**排查**

看自己的补丁：

```c
uint8_t backup_ok = 0;              /* ← 根因在这里 */

if (cur_stack 合法)
{
    backup_ok = 1;                  /* 只有"有 APP"分支才置 1 */
    ...擦除、写入、回读...
}
else
{
    /* 没有 APP 可备份，直接跳过 */
}

if (backup_ok) { backup_valid = 1; }
else { g_fail_cnt++; }              /* 无 APP 时误入这里 */
```

**根因**

把"是否需要备份"和"备份是否成功"混成了一个标志。**没有 APP 可备份，等于没有东西需要备份，应该视为成功**；但我把 `backup_ok` 的初始值设成 0，只在"有 APP"分支里置 1，于是"无 APP"路径被误判为失败。

**修复（两轮）**

第一轮：把初始值改成 1，只在擦除/写入/回读真正失败时置 0。

```c
uint8_t backup_ok = 1;   /* 无 APP 可备份 = 没有东西需要备份，视为成功 */
```

第一轮修完后，失败计数不再被误加了，但**日志又出错了**：

```
[HANDSHAKE] no valid app, skip backup
[HANDSHAKE] backup old app ok        ← 什么都没备份，却打"备份成功"
```

第二轮：引入 `app_valid`，把"有没有 APP"和"备份成没成功"彻底拆成两个变量，日志也按三种情况分开打。

```c
uint8_t app_valid  = 0;   /* 1 = APP 区有可运行的固件 */
uint8_t backup_ok  = 0;   /* 仅当 app_valid = 1 时有意义 */

if (cur_stack 合法) { app_valid = 1; backup_ok = 1; ...擦写校验... }
else                { /* 无 APP 可备份，什么都不做 */ }

if (app_valid)
{
    if (backup_ok) { backup_valid = 1; 打印 "backup old app ok"; }
    else           { g_fail_cnt++;     打印 "backup fail"; }
}
/* app_valid = 0 时：既不算失败、也不打印"成功" */
```

**教训**

1. **布尔标志的初始值必须对应"默认状态"**。这里默认状态是"没有需要备份的东西 = 备份成功"，不是"备份失败"。初始值写错，所有没走主路径的情况都会掉进错误分支。
2. **一个变量不要同时表达两件事**。"需不需要备份"和"备份成不成功"是两个概念，硬塞进一个 `backup_ok` 就会出现这种歧义。第一轮我只改了初始值，没拆分变量，结果同一个病又以"日志自相矛盾"的形式冒了出来——**症状换了个地方出现，说明根因没除**。
3. **改完必须真机跑一次"空 APP"这条路径**。这次是自测第一个场景（APP 区为空）就把它撞出来了；如果只在"已有 APP"时测，两个问题都会一直藏着。**测失败路径的价值，就在这里。**
4. **日志本身也是被测试的对象**。"skip backup" 后面紧跟 "backup ok"，是日志在告诉你状态机有歧义——别忽略这种自相矛盾的输出，它往往指向真实的设计问题。

---

## 16. 开头的几秒特别慢：ACK 静默丢失，靠 0x05 自愈

**现象**

APP 改为 -O2 后跑完整升级，功能全部正常，但**开头的 3.8 秒只推进了 426 包**（稳定速率是 719 包/秒，正常 0.6 秒就该走完），串口打出三条：

```
[RECV] seq mismatch got=425 want=426 ret=0
[RECV] seq mismatch got=425 want=427 ret=0
[RECV] seq mismatch got=426 want=427 ret=0
```

**排查**

1. 看时间轴：握手应答在 `40.571`，第一条 mismatch 在 `44.350`——中间 3.8 秒没有进度打印（进度每 1000 包才打一次，所以这段时间的实际速率要反推）
2. 从 `seq=999`（46.146）到 `seq=4999`（51.706）算出稳定速率 719 包/秒
3. 反推：3.8 秒只走了 426 包 → 平均 112 包/秒 → 说明中间发生了多次**约 1 秒的停顿**
4. 1 秒正好是工具端 `can_wait_ack()` 的 ACK 超时值 → 结论：**ACK 多次丢失**

**根因**

Bootloader 发 ACK 用的是 `CanDrv_Send()`：

```c
if (HAL_CAN_AddTxMessage(&hcan, &tx_header, data, &tx_mailbox) != HAL_OK)
    return CAN_ERR_TX;

uint32_t tick = HAL_GetTick();
while (HAL_CAN_IsTxMessagePending(&hcan, tx_mailbox))
{
    if (HAL_GetTick() - tick > 100) return CAN_ERR_TX;   /* 邮箱忙，100 ms 后放弃 */
}
```

发送邮箱忙时函数会超时返回 `CAN_ERR_TX`，**但发 ACK 的调用处没有检查返回值**：

```c
tx_buf[0] = 0x04;
tx_buf[1] = rx_buf[1];
tx_buf[2] = rx_buf[2];
CanDrv_Send(tx_buf, 3);      /* 返回值被丢弃 */
```

于是 ACK 静默丢失 → 工具端等 1000 ms 超时 → 重发同一包 → 设备发现是重复包 → 回 `0x05 + expect_seq` → 工具端跳转 → 恢复。

**为什么这不算致命**

0x05 机制本来就是为丢包设计的，30 ms 内能自愈，固件完整性不受影响（最终 CRC 仍然一致）。这也是「用期望序号而不是重发指定包」这个设计的价值——丢 ACK、丢数据、乱序、设备重启，四种情况用同一套逻辑覆盖。

**可选的修复**

| 方案 | 做法 | 代价 |
| --- | --- | --- |
| A. 检查返回值并重试 | `CanDrv_Send` 失败时重发 1~2 次 | 改动最小，但邮箱持续忙时仍会丢 |
| B. ACK 入队 | 把 ACK 放进发送队列，由独立逻辑按序发出 | 需要队列 + 状态管理，改动大 |
| C. 提高发送优先级 | 清理邮箱 / 用最高优先级邮箱 | 依赖硬件细节 |

**教训**

**「函数返回失败」和「调用方是否处理」是两件事。** `CanDrv_Send` 的返回值设计是对的，但调用处丢弃了它，等于设计失效。凡是「返回值可能失败」的函数，调用处必须有明确决策：要么处理、要么显式 `(void)` 并注释为什么可以忽略——本项目多数地方是后者，而 ACK 这一处连 `(void)` 都没写，属于**隐性丢弃**。

另外：**性能问题不要只看总量，要看时间轴**。这次如果只看「升级成功了」就收工，就永远发现不了开头那 3.8 秒的异常。
