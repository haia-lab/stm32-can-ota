# -*- coding: utf-8 -*-
"""
Modbus RTU 从站自动测试（PC 主站）

用法：
    python test_master.py [COM口] [从站地址]
    python test_master.py COM8 1

前置条件：
    1. 设备已烧录带 Modbus 的 APP
    2. CH340 接 USART1：TXD→PA10, RXD→PA9, GND→GND
    3. 关闭 Modbus Poll（否则串口被占用）

输出：屏幕摘要 + modbus_test_report.txt（UTF-8）
"""
import sys
import time
import datetime

try:
    import serial
except ImportError:
    print("缺少 pyserial：pip install pyserial")
    sys.exit(2)

# ---------------- 协议工具 ----------------
FUNC_READ = 0x03
FUNC_WRITE_ONE = 0x06
FUNC_WRITE_MANY = 0x10


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if (crc & 1) else (crc >> 1)
    return crc


def build(slave: int, body: bytes) -> bytes:
    frame = bytes([slave]) + body
    c = crc16(frame)
    return frame + bytes([c & 0xFF, c >> 8])


def read_exact(ser, n, timeout=1.0):
    """读满 n 字节或超时；返回已读到的字节"""
    buf = b""
    deadline = time.time() + timeout
    while len(buf) < n and time.time() < deadline:
        chunk = ser.read(n - len(buf))
        if chunk:
            buf += chunk
    return buf


def transact(ser, frame: bytes, expect_len: int, timeout=1.0):
    ser.reset_input_buffer()
    ser.write(frame)
    ser.flush()
    return read_exact(ser, expect_len, timeout)


def resp_ok(resp: bytes) -> bool:
    if len(resp) < 5:
        return False
    body, got = resp[:-2], resp[-2] | (resp[-1] << 8)
    return crc16(body) == got


# ---------------- 测试框架 ----------------
class Tester:
    def __init__(self, ser, slave):
        self.ser = ser
        self.slave = slave
        self.lines = []
        self.pass_n = 0
        self.fail_n = 0

    def log(self, s=""):
        print(s)
        self.lines.append(s)

    def check(self, cond, name, detail=""):
        if cond:
            self.pass_n += 1
            self.log(f"  [PASS] {name}" + (f"  {detail}" if detail else ""))
        else:
            self.fail_n += 1
            self.log(f"  [FAIL] {name}" + (f"  {detail}" if detail else ""))
        return cond

    # ---- 基础操作 ----
    def read_regs(self, addr, qty, slave=None):
        s = self.slave if slave is None else slave
        body = bytes([FUNC_READ, addr >> 8, addr & 0xFF, qty >> 8, qty & 0xFF])
        frame = build(s, body)
        resp = transact(self.ser, frame, 5 + qty * 2)
        if len(resp) < 5 or not resp_ok(resp):
            return None
        if resp[1] & 0x80:
            return ("EXC", resp[2])
        return [resp[3 + i * 2] << 8 | resp[4 + i * 2] for i in range(qty)]

    def write_one(self, addr, value, slave=None):
        s = self.slave if slave is None else slave
        body = bytes([FUNC_WRITE_ONE, addr >> 8, addr & 0xFF, value >> 8, value & 0xFF])
        return transact(self.ser, build(s, body), 8)

    def write_many(self, addr, values, slave=None):
        s = self.slave if slave is None else slave
        n = len(values)
        payload = b"".join(bytes([v >> 8, v & 0xFF]) for v in values)
        body = bytes([FUNC_WRITE_MANY, addr >> 8, addr & 0xFF,
                      n >> 8, n & 0xFF, n * 2]) + payload
        return transact(self.ser, build(s, body), 8)


# ---------------- 测试项 ----------------
def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "COM8"
    slave = int(sys.argv[2]) if len(sys.argv) > 2 else 1

    stamp = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    t = Tester(None, slave)
    t.log("=" * 62)
    t.log("Modbus RTU 从站测试报告")
    t.log(f"时间: {stamp}")
    t.log(f"端口: {port}  9600 8N1  从站地址: {slave}")
    t.log("=" * 62)

    try:
        ser = serial.Serial(port, 9600, bytesize=8, parity="N", stopbits=1, timeout=0.2)
    except Exception as e:
        t.log(f"[错误] 打不开 {port}: {e}")
        t.log("提示：关闭 Modbus Poll / 串口助手后重试")
        save(t.lines)
        return 2

    t.ser = ser

    # ---- 1. 读设备信息（寄存器表在 0x000A~0x000F 有空洞，分两段读） ----
    t.log("\n[1] 读保持寄存器：0x0000 起 10 个 + 0x0010 起 4 个")
    low = t.read_regs(0x0000, 10)
    high = t.read_regs(0x0010, 4)
    if not isinstance(low, list) or not isinstance(high, list):
        t.check(False, "读取失败", f"low={low} high={high}")
        save(t.lines)
        return 1

    names = {
        0x0000: "设备状态", 0x0001: "固件版本", 0x0002: "OTA 标志",
        0x0003: "失败计数", 0x0004: "接收偏移高", 0x0005: "接收偏移低",
        0x0006: "期望序号", 0x0007: "APP大小KB", 0x0008: "APP大小高",
        0x0009: "APP大小低", 0x0010: "温度x100", 0x0011: "湿度x100",
        0x0012: "运行秒数低", 0x0013: "运行秒数高",
    }
    for i, v in enumerate(low):
        t.log(f"    0x{i:04X}  {names.get(i, ''):<10} = {v}")
    for i, v in enumerate(high):
        a = 0x0010 + i
        t.log(f"    0x{a:04X}  {names.get(a, ''):<10} = {v}")

    t.check(low[0] & 0x0005 == 0x0005, "状态位（运行中 + APP 有效）", f"0x{low[0]:04X}")
    t.check(low[1] == 0x0103, "固件版本 = 0x0103", f"0x{low[1]:04X}")
    size_bytes = (low[8] << 16) | low[9]
    t.check(20000 < size_bytes < 33000, "APP 大小合理", f"{size_bytes} B")
    t.check(abs(high[0]) < 6000, "温度量程合理", f"{high[0] / 100:.2f} ℃")
    t.check(0 <= high[1] <= 10000, "湿度量程合理", f"{high[1] / 100:.2f} %RH")

    # ---- 2. 写单个 ----
    t.log("\n[2] 0x06 写单个寄存器 0x0100 = 0x1234")
    resp = t.write_one(0x0100, 0x1234)
    t.check(len(resp) == 8 and resp_ok(resp) and resp[4] == 0x12 and resp[5] == 0x34,
            "回显正确", resp.hex(" ") if resp else "无响应")
    back = t.read_regs(0x0100, 1)
    t.check(isinstance(back, list) and back[0] == 0x1234, "读回 0x1234",
            f"0x{back[0]:04X}" if isinstance(back, list) else str(back))

    # ---- 3. 写多个 ----
    t.log("\n[3] 0x10 写多个寄存器 0x0100~0x0103 = 1,2,3,4")
    resp = t.write_many(0x0100, [1, 2, 3, 4])
    t.check(len(resp) == 8 and resp_ok(resp), "响应正确", resp.hex(" ") if resp else "无响应")
    back = t.read_regs(0x0100, 4)
    t.check(isinstance(back, list) and back == [1, 2, 3, 4], "读回 1,2,3,4",
            str(back))

    # ---- 4. 异常码 ----
    t.log("\n[4] 异常响应")
    r = t.read_regs(0x0200, 1)
    t.check(isinstance(r, tuple) and r == ("EXC", 0x02), "非法地址 → 0x83 0x02", str(r))

    resp = t.write_one(0x0000, 0x0001)
    exc_ok = len(resp) == 5 and (resp[1] & 0x80) and resp[2] == 0x02
    t.check(exc_ok, "写只读 → 0x86 0x02", resp.hex(" ") if resp else "无响应")

    body = bytes([0x04, 0x00, 0x00, 0x00, 0x01])
    resp = transact(ser, build(slave, body), 5)
    exc_ok = len(resp) == 5 and (resp[1] & 0x80) and resp[2] == 0x01
    t.check(exc_ok, "非法功能码 → 0x84 0x01", resp.hex(" ") if resp else "无响应")

    # ---- 5. 广播 ----
    t.log("\n[5] 广播（地址 0）：执行但不响应")
    ser.reset_input_buffer()
    ser.write(build(0, bytes([FUNC_WRITE_ONE, 0x01, 0x00, 0x56, 0x78])))
    ser.flush()
    time.sleep(0.3)
    silent = len(ser.read(16)) == 0
    t.check(silent, "广播无响应")
    back = t.read_regs(0x0100, 1)
    t.check(isinstance(back, list) and back[0] == 0x5678, "广播写已生效",
            f"0x{back[0]:04X}" if isinstance(back, list) else str(back))

    # ---- 6. 压测 ----
    t.log("\n[6] 压测：连续读 1200 次（每次 10 个寄存器）")

    def diag():
        d = t.read_regs(0x0020, 6)
        if not isinstance(d, list):
            return None
        return {
            "rx":   (d[1] << 16) | d[0],   # 0x0020=低16位, 0x0021=高16位
            "frm":  (d[3] << 16) | d[2],   # 0x0022=低16位, 0x0023=高16位
            "crc":  d[4],
            "ore":  d[5],
        }

    d0 = diag()
    if d0:
        t.log(f"    压测前计数: rx={d0['rx']} frm={d0['frm']} crc={d0['crc']} ore={d0['ore']}")

    ok = 0
    fail = 0
    lat = []
    fail_detail = []
    for idx in range(1200):
        t0 = time.perf_counter()
        r = t.read_regs(0x0000, 10)
        dt = (time.perf_counter() - t0) * 1000
        if isinstance(r, list) and len(r) == 10:
            ok += 1
            lat.append(dt)
        else:
            fail += 1
            kind = "timeout" if dt > 800 else f"bad({r if isinstance(r, tuple) else 'short'})"
            if len(fail_detail) < 8:
                fail_detail.append(f"#{idx} {kind} {dt:.0f}ms")
    t.check(fail == 0, "1200 次读取零失败", f"成功 {ok} / 失败 {fail}")
    if fail_detail:
        t.log("    失败样本: " + "; ".join(fail_detail))
    if lat:
        lat.sort()
        t.log(f"    延迟: 最小 {lat[0]:.1f} ms, 中位 {lat[len(lat) // 2]:.1f} ms, "
              f"最大 {lat[-1]:.1f} ms")

    d1 = diag()
    if d0 and d1:
        drx = d1["rx"] - d0["rx"]
        dfrm = d1["frm"] - d0["frm"]
        dcrc = d1["crc"] - d0["crc"]
        dore = d1["ore"] - d0["ore"]
        t.log(f"    压测后计数: rx={d1['rx']} frm={d1['frm']} crc={d1['crc']} ore={d1['ore']}")
        t.log(f"    增量: 收到字节 {drx} / 响应帧 {dfrm} / CRC错 {dcrc} / 溢出 {dore}")

        expect_bytes = (ok + fail) * 8
        # 计数寄存器由 refresh() 每秒刷新一次，最多滞后 1 秒（约 25 帧 = 200 字节）
        lag_bytes = 200
        t.log(f"    期望字节数: {expect_bytes}（{ok + fail} 次请求 × 8 字节，"
              f"计数有 ≤{lag_bytes} B 的刷新滞后）")
        if fail == 0:
            t.log("    [判读] 压测零失败，链路正常")
        elif dore > 0:
            t.log("    [判读] 设备接收溢出 → 中断被长时间屏蔽，需查临界区/高优先级中断")
        elif dcrc > 0:
            t.log("    [判读] 设备收到帧但 CRC 错 → 线上误码（接线/电平/干扰）")
        elif drx < expect_bytes - 8:
            t.log("    [判读] 设备少收了字节 → 请求在到达设备前丢失（CH340/接线）")
        elif dfrm < (ok + fail) - 1:
            t.log("    [判读] 字节都到了但没响应 → 解析/任务调度问题")
        else:
            t.log("    [判读] 设备侧计数正常，丢帧发生在回传方向")

    ser.close()

    t.log("\n" + "=" * 62)
    t.log(f"结果: {t.pass_n} 项通过, {t.fail_n} 项失败")
    t.log("结论: " + ("全部通过 ✓" if t.fail_n == 0 else "存在失败项 ✗"))
    t.log("=" * 62)
    save(t.lines)
    return 0 if t.fail_n == 0 else 1


def save(lines):
    path = "modbus_test_report.txt"
    with open(path, "w", encoding="utf-8", newline="\r\n") as f:
        f.write("\n".join(lines))
    print(f"\n报告已保存: {path}")


if __name__ == "__main__":
    sys.exit(main())
