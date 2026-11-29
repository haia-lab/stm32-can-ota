# media/

放实测证据。面试官点开仓库最先看这里——"文档说有实测数据"，这里就是证据。

建议放这些（文件名带日期，方便按时间讲）：

| 文件 | 内容 | 怎么来 |
| --- | --- | --- |
| `upgrade-log.txt` | 一次完整升级的串口日志 | 串口助手 / TSMaster 导出 |
| `rollback-log.txt` | 回滚那次从 `[BOOT] App crashed last boot, rollback` 到跳转的日志 | 升级后 5 秒内断电，再上电抓串口 |
| `same-fw-log.txt` | 幂等：同版本复位工具端，`[HANDSHAKE] same fw, skip upgrade` | 工具端不复位 APP，直接重跑 |
| `board.jpg` / `board.png` | 两块板子 + CAN 收发器 + W25Q64 的照片 | 手机拍，能看清接线 |
| `can-frames.png` | CAN 报文列表（可选） | TSMaster / PCAN 截图 |
| `watchdog-log.txt` | 注释喂狗后 3 秒周期的复位日志（可选） | 临时改代码抓一次，改回来 |

> 只放和 README"实测数据"表能对上的日志。没有证据的数字，要么补证据，要么从 README 删掉。
