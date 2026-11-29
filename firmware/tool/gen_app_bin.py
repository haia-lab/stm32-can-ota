#!/usr/bin/env python3
# -*- coding: utf-8 -*-
r"""
把 APP 编译出来的 bin 固件转换成工具端用的 C 头文件 app_bin.h。

用法：
    python gen_app_bin.py <APP.bin> <输出路径 app_bin.h>

示例：
    python gen_app_bin.py ..\..\APP\MDK-ARM\APP\APP.bin app_bin.h

注意：
    - 生成的是 const uint8_t 数组，会被编译进工具端片内 Flash，所以 APP.bin
      不能超过工具端剩余 Flash 空间。
    - 数组长度自动按实际字节数生成，不写死；工具端启动会打印真实长度，
      和设备握手时收到的 total_len 一对，就能确认两端是否同步。
"""
import sys
import os


def main() -> int:
    if len(sys.argv) != 3:
        print(__doc__)
        return 1

    bin_path, out_path = sys.argv[1], sys.argv[2]

    if not os.path.isfile(bin_path):
        print(f"[ERROR] 找不到输入文件: {bin_path}")
        return 2

    with open(bin_path, "rb") as f:
        data = f.read()

    if not data:
        print("[ERROR] 输入文件是空的")
        return 3

    lines = []
    lines.append("/* 本文件由 gen_app_bin.py 自动生成，请勿手工修改。")
    lines.append(f" * 源文件: {os.path.basename(bin_path)}")
    lines.append(f" * 大小  : {len(data)} B")
    lines.append(" */")
    lines.append("")
    lines.append("#ifndef __APP_BIN_H")
    lines.append("#define __APP_BIN_H")
    lines.append("")
    lines.append("#include <stdint.h>")
    lines.append("")
    lines.append(f"#define APP_BIN_LEN  {len(data)}U")
    lines.append("")
    lines.append("const uint8_t g_app_bin[APP_BIN_LEN] = {")

    for i in range(0, len(data), 12):
        chunk = data[i:i + 12]
        lines.append("    " + ", ".join(f"0x{b:02X}" for b in chunk) + ",")

    lines.append("};")
    lines.append("")
    lines.append("#endif /* __APP_BIN_H */")
    lines.append("")

    with open(out_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))

    print(f"[OK] {bin_path} ({len(data)} B) -> {out_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
