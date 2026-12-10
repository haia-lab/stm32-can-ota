# STM32 CAN OTA 固件升级系统

> **关于这个仓库**：个人独立项目。Bootloader、OTA 协议、可靠性机制（断点续传 / 三级回滚 / 幂等升级）的设计与调试由我完成；外设驱动层在 AI 辅助下起草，已按数据手册逐行核对并在真机验证；文档中的每个数字都来自实测。
>
> 代码在 [`firmware/`](firmware/)，实测串口日志在 [`media/`](media/)，测试用例与证据对应关系见 [`docs/05-test-matrix.md`](docs/05-test-matrix.md)。

基于 STM32F103C8T6 的**三端协同** CAN 总线远程升级方案，包含 Bootloader、APP 与上位机工具端三个独立工程。

支持断点续传、三级自动回滚、幂等升级与脱机启动，已完成多轮真机验证。
另在 APP 上实现了 **Modbus RTU 从站**（RS485 / USART1），已完成差分链路真机验证：1200 次连续读 0 失败。

---

## 实测数据

| 指标 | 数值 |
| --- | --- |
| APP 固件大小（纯 OTA） | 23884 B / 32 KB（-O2 编译） |
| APP 固件大小（含 Modbus） | 25876 B / 32 KB（余量 6892 B） |
| Bootloader 大小 | 20132 B / 32 KB（余量 12636 B） |
| 数据接收（23884 B / 5971 包） | 约 8.3 s（250 kbps，无重传） |
| 完整升级流程（握手→跳转 APP） | 约 11 s（无重传）；含重传恢复时实测 16.5 s |
| CRC32 校验 | 两端结果一致，多轮零失败 |
| 擦写与跳转 | 零失败 |
| 备份旧固件耗时 | 约 1.1 s（擦 8 扇区 + 读 32 KB + 写 32 KB + 回读比对） |
| 回滚恢复耗时 | 约 2.2 s（擦 32 KB + 写 32 KB + 全块比对） |
| 同版本重复升级 | < 3 s 返回，零擦写 |
| 环形日志容量 | 64 KB / 8192 条 / 约 11.4 小时 |

---

## 功能特性

- **双区 Flash 布局**：32 KB Bootloader + 32 KB APP，向量表重定向 + MSP 重设实现可靠跳转
- **分包传输协议**：序号 + 数据 + ACK/重传，每包 4 B 有效数据，适配 CAN 单帧 8 B 上限
- **断点续传**：EEPROM 记录传输偏移与期望序号，掉电后从断点继续
- **三级回滚保护**：传输失败计数、启动观察期未确认、崩溃检测标记，任一命中自动恢复备份固件
- **幂等升级**：握手携带固件 CRC16，与 APP 区现有内容一致则直接跳转，不做任何擦写
- **脱机启动**：无升级请求时冷启动直接跳转 APP，不阻塞在 Bootloader
- **可观测性**：W25Q64 环形日志（掉电续写 + 环形覆盖）、独立看门狗、FreeRTOS 栈水位监控
- **Modbus RTU 从站**（新增）：RS485 半双工，0x03/0x06/0x10 + 四个异常码，CRC16，逐字节时间戳判定 3.5 字符断帧；把 OTA 状态、固件版本、温湿度、运行时间映射为保持寄存器

---

## 系统架构

```mermaid
flowchart LR
    subgraph PC["上位机工具端"]
        T["Text_1 工程<br/>固件打包 / 分包发送 / CRC 校验"]
    end

    subgraph MCU["STM32F103C8T6"]
        B["Bootloader<br/>0x08000000 ~ 0x08007FFF"]
        A["APP<br/>0x08008000 ~ 0x0800FFFF"]
    end

    subgraph EXT["外部存储"]
        W["W25Q64 · SPI Flash<br/>8 MB"]
        E["AT24C02 · EEPROM<br/>256 B"]
    end

    T -- "CAN 250 kbps" --> B
    T -- "CAN 0xAA 请求升级" --> A
    B -- "SPI1" --> W
    B -- "I2C2" --> E
    A -- "SPI1" --> W
    A -- "I2C2" --> E
    B == "跳转：VTOR + MSP" ==> A
```

上位机工具端运行在**另一块 STM32 板**上，通过 CAN 收发器与设备相连。固件以 `const uint8_t[]` 数组形式编译进工具端，无需依赖 PC 端软件。

---

## 存储布局

### 片内 Flash（64 KB）

| 区间 | 大小 | 用途 |
| --- | --- | --- |
| `0x08000000 ~ 0x08007FFF` | 32 KB | Bootloader |
| `0x08008000 ~ 0x0800FFFF` | 32 KB | APP |

### W25Q64（8 MB）

| 区间 | 大小 | 用途 |
| --- | --- | --- |
| `0x000000 ~ 0x007FFF` | 32 KB | 新固件缓存区 |
| `0x008000 ~ 0x00FFFF` | 32 KB | 旧固件备份区 |
| `0x010000 ~ 0x01FFFF` | 64 KB | 环形运行日志（16 扇区） |

### AT24C02（256 B）

| 地址 | 长度 | 内容 |
| --- | --- | --- |
| `0x00` | 2 B | 升级标志（`0x0000` / `0xAAAA` / `0x5555` / `0xBBBB`） |
| `0x02` | 1 B | 连续失败计数 |
| `0x10` | 4 B | 断点偏移 |
| `0x14` | 2 B | 期望序号 |
| `0x16` | 1 B | 备份是否有效 |
| `0x18` | 1 B | APP 崩溃检测标记 |
| `0x20` | 4 B | 日志写指针 |

---

## 目录结构

```
.
├── README.md
├── firmware/                  # 核心源码（三端）
│   ├── bootloader/            # Bootloader：状态机、协议、擦写、回滚、跳转
│   │   ├── bootloader.c/h     # 7 状态状态机、协议解析、EEPROM 断点、回滚、跳转
│   │   ├── flash_if.c/h       # 片内 Flash 页擦除 / 半字编程
│   │   ├── w25q64.c/h         # SPI Flash 驱动
│   │   ├── at24c02.c/h        # EEPROM 驱动
│   │   └── can_drv.c/h        # CAN 收发封装
│   ├── app/                   # APP：CubeMX + FreeRTOS
│   │   ├── freertos.c         # 6 个任务
│   │   ├── app_ota_confirm.c/h# 新固件观察期确认
│   │   ├── app_sensor_log.c/h # SHT30 + 滑窗滤波 + 环形日志
│   │   ├── app_dbg.h          # 打印互斥封装
│   │   ├── iwdg.c/h           # 看门狗开关
│   │   ├── modbus_slave.c/h   # Modbus 协议核心（纯 C，可 PC 测试）
│   │   ├── modbus_port.c/h    # USART1 + PB0 方向控制 + DWT 计时
│   │   ├── modbus_app.c/h     # 寄存器表 / OTA 映射 / FreeRTOS 任务
│   │   └── test/test_main.c   # Modbus 协议层 PC 单元测试（52 条断言）
│   └── tool/                  # 上位机工具端工程
│       ├── main.c             # 握手、分包发送、重传、CRC
│       └── gen_app_bin.py     # 由 APP.bin 生成 app_bin.h
├── docs/                      # 设计文档
│   ├── 01-architecture.md     # 分区设计、启动流程、任务划分、模块职责
│   ├── 02-ota-protocol.md     # CAN 帧格式、命令字表、完整升级时序、断点续传
│   ├── 03-reliability.md      # 三级回滚、崩溃检测、看门狗、环形日志、幂等升级
│   ├── 04-pitfalls.md         # 十六个真实踩坑与根因分析
│   └── 05-test-matrix.md      # 测试矩阵：构造方法 / 预期 / 实测 / 证据
└── media/                     # 实测串口日志（待补实物照片）
```

> 完整可编译工程还需要 CubeMX 生成的 HAL 驱动与 Keil 工程文件，还原方法见 [`firmware/README.md`](firmware/README.md)。

---

## 文档索引

| 文档 | 内容 |
| --- | --- |
| [01-architecture.md](docs/01-architecture.md) | 分区设计、启动流程、任务划分、模块职责 |
| [02-ota-protocol.md](docs/02-ota-protocol.md) | CAN 帧格式、命令字表、完整升级时序、断点续传 |
| [03-reliability.md](docs/03-reliability.md) | 三级回滚、崩溃检测、看门狗、环形日志、幂等升级 |
| [04-pitfalls.md](docs/04-pitfalls.md) | 十六个真实踩坑与根因分析 |
| [05-test-matrix.md](docs/05-test-matrix.md) | 测试矩阵：每个用例怎么构造、预期、实测与证据 |
| [06-modbus.md](docs/06-modbus.md) | Modbus RTU 从站：寄存器表、帧格式、3.5 字符断帧、TC 时序、单测 |

---

## 快速验证

1. 用 ST-Link 烧录 `Project_1.hex`（Flash Download 选 **Erase Sectors**，不可 Full Chip）
2. 烧录 `APP.hex` 到 `0x08008000`
3. 上电，串口 115200 8N1 应输出：

```
[BOOT] Bootloader Start
[BOOT] Flag: 0x0000, FailCnt: 0
[BOOT] App valid, jump
[APP] entered main
[APP] W25Q64 OK
[APP] AT24C02 OK
[APP] Running v1.0
```

4. 复位工具端板，观察完整升级流程（约 9 秒）

---

## 已知不足

| 项 | 现状 | 改进方向 |
| --- | --- | --- |
| 单分区 | 升级中断需回滚，无法 A/B 无缝切换 | 增加双 APP 分区 + 分区表 |
| 升级入口依赖 APP 应答 | APP 若完全挂死，无法通过 CAN 唤醒 Bootloader | 加长按按键或 CAN 静默超时进 Bootloader |
| 固件数组编译进工具端 | 换固件需重编工具端 | 改为读取 SD 卡或串口传入 |
| 单包 4 B 有效数据 | 5971 包传输约 8.3 s | 提高波特率至 500 kbps，或改用 ISO-TP 多帧 |
| ACK 发送失败未处理 | 发送邮箱忙时 ACK 静默丢失，靠 0x05 自愈，每次丢 ACK 多花约 1 s | ACK 加重试或入队（见 `04-pitfalls.md` §16） |
| Modbus 长线未验证 | 差分链路 1200 次读 0 失败已通过；20 米双绞线 + 120Ω 终端未测 | 见 `docs/06-modbus.md` 第 10 节 |

---

## 硬件环境

| 项目 | 配置 |
| --- | --- |
| 主控 | STM32F103C8T6（72 MHz，64 KB Flash / 20 KB SRAM） |
| CAN | PA11 (RX) / PA12 (TX)，TJA1050 收发器，250 kbps |
| SPI Flash | SPI1：PA5 (SCK) / PA6 (MISO) / PA7 (MOSI)，PA4 (CS)，W25Q64 |
| EEPROM | I2C2：PB10 (SCL) / PB11 (SDA)，100 kHz，AT24C02 |
| 温湿度 | SHT30，接于 I2C2，地址 0x44 |
| 调试串口 | USART2：PA2 (TX) / PA3 (RX)，115200 8N1 |
| 工具链 | Keil MDK 5 + STM32CubeMX + ST-Link V2 |

