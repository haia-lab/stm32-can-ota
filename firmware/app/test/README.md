# Modbus 协议层 PC 单元测试

`test_main.c` 是 Modbus 协议核心（`../modbus_slave.c`）的单元测试，
**不需要任何硬件**，在 PC 上用 gcc 编译运行。

## 为什么协议核心能脱离硬件测

`modbus_slave.c` 不 include 任何 HAL / FreeRTOS 头文件，时间戳由调用方注入：

```c
void     mb_rx_byte(mb_slave_t *s, uint8_t byte, uint32_t now_us);
uint16_t mb_poll(mb_slave_t *s, uint32_t now_us, uint8_t *out, uint16_t out_size);
```

因此测试里可以"手动喂字节 + 伪造时间"，精确验证 3.5 字符断帧这种时序逻辑。

## 编译与运行（Windows / MinGW）

```bat
set PATH=C:\Program Files\CodeBlocks\MinGW\bin;%PATH%
gcc -std=c99 -Wall -Wextra -O2 -I .. test_main.c ..\modbus_slave.c -o modbus_test.exe
modbus_test.exe
```

> 注意：Code::Blocks 自带的 MinGW 需要把 `bin` 目录加进 PATH，
> 否则 cc1.exe 会因找不到 DLL 而静默失败（退出码 0xC0000135）。

Linux / MSYS2：

```bash
gcc -std=c99 -Wall -Wextra -O2 -I .. test_main.c ../modbus_slave.c -o modbus_test && ./modbus_test
```

## 覆盖范围

20 个用例、52 条断言：

| 类别 | 用例 |
| --- | --- |
| CRC | 已知向量 `01 03 00 00 00 01` → `84 0A` |
| 0x03 | 读 1 个 / 读 2 个 / 数量 0 / 数量 126 / 地址越界 / 跨空地址 |
| 0x06 | 回显 / 写只读 / 地址越界 / 写入后读回 |
| 0x10 | 正常写 / 数量超限 / 字节数不符 / 数量 0 / 写只读 |
| 异常 | 非法功能码 → `0x84 0x01`；`0x10` 的异常码是 `0x90` 不是 `0x83` |
| 过滤 | 地址不匹配静默；广播写执行不响应；广播读不响应 |
| 错误处理 | CRC 错静默且不影响下一帧；257 字节超长帧丢弃；3 字节短帧丢弃 |
| 时序 | 帧内 1.5 字符不拆帧；帧间 3.0 字符粘连后 CRC 错丢弃；3.7 字符正确断帧 |
| 边界 | 125 个寄存器（响应 255 字节）；126 个拒绝 |

## 已经踩过的坑

1. **0x10 的异常响应是 `0x90`**（功能码 | 0x80），不是 `0x83`——第一次写测试时按 0x03 的格式写，5 条用例全挂。
2. **`0x10` 数量 124 的帧最短 257 字节**，超过 ADU 上限 256，物理上不可能合法发送；要测"数量超限"分支，只能用"数量写大、字节数写小"的短帧。
3. 测试里构造 255 字节请求时，缓冲区要给够（`req[300]`），否则栈溢出直接访问违例。
