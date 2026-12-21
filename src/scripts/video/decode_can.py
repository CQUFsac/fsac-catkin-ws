#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""decode_can.py —— 把 candump 抓到的 0x1800105（IPC→VCU 控制帧）解成人类可读的一行。

【为什么要它】视频里一串 `1D 4C 00 00 01 00 00 00` 没人看得懂；解成 `steer=+75.00°` 才有说服力。
**数据全部来自真实 CAN 帧**，只是把字节翻译成人话 —— 这是显示层，不产生任何数据。

【用法】
    # ① 只改时间戳（推荐给视频用）：UNIX 秒 -> [HH:MM:SS.mmm] 本地时间，**原始帧一字不动**
    #    ⚠️ 前面加 stdbuf -oL：candump 的输出接管道时会变成 4KB 块缓冲，不加就"一顿一顿"
    stdbuf -oL candump -t a can0,01800105:1FFFFFFF | python decode_can.py --ts-only

    # ② 完全不处理（零依赖，时间戳是纪元秒）
    candump -t a can0,01800105:1FFFFFFF

    # ③ 翻译成 speed/steer（可选，本次不采用）
    stdbuf -oL candump -t a can0,01800105:1FFFFFFF | python decode_can.py
    stdbuf -oL candump -t a can0,01800105:1FFFFFFF | python decode_can.py --pass   # 额外回显原始行

    cat /tmp/can.log | python decode_can.py --ts-only     # 也可以先存再看

【为什么需要 --ts-only】`candump` 的 `-t a` 打出来的是 UNIX 纪元秒（`(1791002629.754399)`），
  视频里没人看得懂，而且工控机时钟不准时那个数字还是错的。`--ts-only` 只做"纪元秒 -> 本地时间"
  这一步替换，**CAN 数据本身不解析、不改写**（`--ts-only` 与数据翻译互斥）。

【⚠️ 关于"帧率特别低 / 一顿一顿"】两个独立的缓冲坑，都已处理：
  1) **candump 侧**：stdout 接管道后 C stdio 变成 4KB 块缓冲（≈57 行才吐一次）⇒ **命令前加 `stdbuf -oL`**；
  2) **本脚本侧**：Python 2.7 的 `for line in sys.stdin` 有 ~8KB 预读（≈115 行才返回一次）
     ⇒ 本文件一律用 `readline()` 逐行读（见 `_iter_lines`），**不要**改回 `for line in sys.stdin`。

【字段定义（0x1800105，载荷 = struct.pack('>hhBBBB', ...)，共 8 字节）】
    B0-B1  S16BE  Speed_Request         ×0.01 m/s
    B2-B3  S16BE  Steer_Angle_Request   ×0.01 度   （本项目按"方向盘转角"理解）
    B4     mode    0=手动 / 1=自动（代码恒发 1）
    B5     保留 0
    B6     enable  1=使能
    B7     保留 0

已知取值对照（来自本项目记录，可用来验证解码是否对）：
    1D 4C = 0x1D4C = 7500 ⇒ +75.00 °      0B B8 = 3000 ⇒ +30.00 °
    13 88 = 5000 ⇒ 50.00 m/s              00 1E = 30   ⇒ 0.30 m/s

py2.7 / py3 兼容；纯 LF。
"""

import binascii
import re
import struct
import sys
import time

CTL_ID = "1800105"


def fmt_ts(ts):
    """candump -t a 给的是 UNIX 秒（如 1757000000.123456）⇒ 转成本地时间 HH:MM:SS.mmm。

    视频里给裁判看的是"几点几分"，而不是一串纪元秒。转不了就原样返回（不吞数据）。
    """
    if not ts:
        return "--:--:--.---"
    try:
        sec = float(ts)
    except ValueError:
        return ts if len(ts) <= 23 else ts[-23:]
    lt = time.localtime(sec)
    ms = int(round((sec - int(sec)) * 1000.0))
    if ms > 999:
        ms = 999
    if ms < 0:
        ms = 0
    return "%02d:%02d:%02d.%03d" % (lt.tm_hour, lt.tm_min, lt.tm_sec, ms)


def parse_line(line):
    """从 candump 一行里取 (时间戳, CAN ID, 载荷hex)。解析不了返回 None。

    兼容两种输出：
      (1757000000.123456)  can0  1800105   [8]  1D 4C 00 00 01 00 00 00
      (1757000000.123456)  can0  1800105#1D4C000001000000
    """
    ts = ""
    m = re.match(r"\s*\(([^)]*)\)", line)
    if m:
        ts = m.group(1)

    m = re.search(r"\b([0-9A-Fa-f]{3,8})#([0-9A-Fa-f]{2,16})\b", line)
    if m:
        return ts, m.group(1), m.group(2)

    m = re.search(r"\b([0-9A-Fa-f]{3,8})\b\s+\[(\d+)\]\s+((?:[0-9A-Fa-f]{2}\s*)+)", line)
    if m:
        return ts, m.group(1), "".join(m.group(3).split())

    return None


def decode_ctl(hexstr):
    """解 0x1800105 载荷，返回 (speed_mps, steer_deg, mode, enable, raw_hex) 或 None。"""
    try:
        data = binascii.unhexlify(hexstr)
    except Exception:
        return None
    if len(data) < 4:
        return None
    speed_raw = struct.unpack(">h", data[0:2])[0]
    steer_raw = struct.unpack(">h", data[2:4])[0]
    bs = struct.unpack(">%dB" % len(data), data)     # py2/py3 都给 int 元组
    mode = bs[4] if len(bs) > 4 else -1
    enable = bs[6] if len(bs) > 6 else -1
    return (speed_raw * 0.01, steer_raw * 0.01, mode, enable, hexstr.upper())


def format_line(ts, can_id, decoded, raw_payload):
    is_ctl = can_id.lstrip("0").lower() == CTL_ID or can_id.lower() == CTL_ID
    t = fmt_ts(ts)
    if decoded is None:
        return "%s  id=0x%s  data=%s" % (t, can_id, raw_payload)
    speed, steer, mode, enable, _raw = decoded
    tag = "CTL" if is_ctl else "id=0x" + can_id
    return ("%s  %s  speed=%+.2f m/s  steer=%+.2f deg  mode=%d  enable=%d   |  %s"
            % (t, tag, speed, steer, mode, enable, raw_payload))


def _iter_lines(stream):
    """逐行读，**绝不能用 `for line in stream`**。

    Python 2.7 的 `for line in file` 会做 ~8KB 预读（read-ahead）：50 Hz × 约 70 字节/行
    ⇒ 每约 2 秒才返回一批，终端看起来就是"帧率特别低、一顿一顿"。
    `readline()` 一有整行就返回，py2/py3 行为一致。
    """
    while True:
        line = stream.readline()
        if not line:
            break
        yield line


def main(argv):
    show_raw = "--pass" in argv
    ts_only = "--ts-only" in argv

    # ---------------- 只改时间戳：CAN 数据一字不动 ----------------
    if ts_only:
        sys.stdout.write("# 只把 (UNIX秒) 换成本地时间 [HH:MM:SS.mmm]；CAN 原始数据未做任何改动\n")
        sys.stdout.flush()
        for line in _iter_lines(sys.stdin):
            if not line.strip():
                continue
            got = parse_line(line)
            if got is None or not got[0]:
                # 解析不了 / 没有时间戳：原样透传，绝不吞数据
                sys.stdout.write(line if line.endswith("\n") else line + "\n")
                sys.stdout.flush()
                continue
            out = re.sub(r"\(([0-9]+(?:\.[0-9]+)?)\)",
                         "[" + fmt_ts(got[0]) + "]", line, count=1)
            sys.stdout.write(out if out.endswith("\n") else out + "\n")
            sys.stdout.flush()          # 必须逐行 flush，否则管道里看着像卡死
        return 0

    sys.stdout.write("# 0x1800105 解码器：speed=Speed_Request(m/s)  steer=Steer_Angle_Request(deg)\n")
    sys.stdout.write("# 数据来自真实 CAN 帧，本程序只做字节翻译\n")
    sys.stdout.flush()

    for line in _iter_lines(sys.stdin):
        line = line.rstrip("\n")
        if not line.strip():
            continue
        if line.lstrip().startswith("#"):
            continue
        got = parse_line(line)
        if got is None:
            sys.stdout.write(line + "\n")        # 解析不了就原样透传，绝不吞数据
            sys.stdout.flush()
            continue
        ts, can_id, hexstr = got
        decoded = decode_ctl(hexstr) if (can_id.lstrip("0").lower() == CTL_ID) else None
        sys.stdout.write(format_line(ts, can_id, decoded, hexstr.upper()) + "\n")
        if show_raw:
            sys.stdout.write("        raw: " + line.strip() + "\n")
        sys.stdout.flush()                        # 必须逐行 flush，否则管道里看着像卡死
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
