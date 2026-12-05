# firmware/ 源码说明

这个目录放的是项目里**自己写的**核心代码，按三端分开。CubeMX 自动生成的 HAL 驱动、CMSIS 启动文件、Keil 工程文件没有放进来，需要完整工程时按下面的方法还原。

## 三端职责

| 目录 | 对应原工程 | 内容 |
| --- | --- | --- |
| `bootloader/` | `Project_1/interface/` | 状态机、协议解析、分区擦写、回滚、跳转；W25Q64 / AT24C02 / CAN 驱动 |
| `app/` | `APP/Core/` | FreeRTOS 六任务、OTA 观察期确认、SHT30 + 环形日志、IWDG |
| `tool/` | `Text_1/Core/` | 工具端：握手、分包发送、重传、CRC；`gen_app_bin.py` 生成固件数组 |

## 关键文件

- `bootloader/bootloader.c`：7 状态状态机，项目核心。入口 `Bootloader_Main()`。
- `bootloader/flash_if.c`：片内 Flash 页擦除 / 半字编程（直接操作 `FLASH->` 寄存器）。
- `app/app_ota_confirm.c`：新固件 5 秒观察期确认 + 清崩溃标记。
- `app/app_sensor_log.c`：SHT30 驱动（CRC-8）、10 点滑窗、W25Q 环形日志。
- `tool/main.c`：`0xAA` 唤醒 → 握手 → 5971 包（23884 B）→ CRC 结束帧。

## 怎么还原成可编译的工程

1. 用 STM32CubeMX 打开原工程的 `.ioc`（`P02_bootloader.ioc` 等），或者直接用 Keil 打开 `MDK-ARM/*.uvprojx`。
2. 把本目录下对应文件替换回原位置（`Project_1/interface/`、`APP/Core/Src|Inc/`、`Text_1/Core/Src|Inc/`）。
3. 工具端的 `app_bin.h` 不是手写的，按下面生成：

```bash
# 1) 先编译 APP，得到 APP.bin
# 2) 在 tool/ 目录下生成固件数组
python gen_app_bin.py ../../APP/MDK-ARM/APP/APP.bin app_bin.h
```

4. 烧录顺序：Bootloader 烧到 `0x08000000`（Flash Download 选 **Erase Sectors**，不要 Full Chip，否则会连 APP 区一起擦），APP 烧到 `0x08008000`。

## 没有放进来的是什么

- `Drivers/`（STM32 HAL + CMSIS）、`Startup/`、`*.uvprojx`、`*.map`、`*.hex`：属于标准库和构建产物，换台电脑用 CubeMX / Keil 重新生成即可。
- `Text_1/Core/Inc/app_bin.h`（约 190KB）：固件二进制数组，用 `gen_app_bin.py` 生成，不入库。
