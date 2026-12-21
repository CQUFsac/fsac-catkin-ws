#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""gen_uturn_path.py —— 生成 A11 无人车视频用的「U 型」路径 yaml。

输出格式与 scout_imu_ins 自带的 paths/lap_path.yaml 完全一致，供 imu_path_nav.py 回放。

几何（局部坐标；imu_path_nav._begin_replay 会以【回放那一刻车的位姿】作为原点与朝向，
      所以摆车时车头要对准第一段直道方向）：

        (0,0, yaw=0)
            │  直行 L
            ▼
        (L,0) ──180° 圆弧(半径 R)──▶ (L, 2R, yaw=π)
            ▲                              │
            └──────── 直行 L ──────────────┘
        终点 (0, 2R, yaw=π) —— 与起点同一水平线
        （A11.1.2：[仅无人车] 直线行驶回到初始位置，或其同一水平线位置，U 型赛道满足要求）

总里程 = 2L + πR。每点的 t = 累计里程 / --speed（与 lap_path.yaml 的做法一致；
imu_path_nav 的循迹按路点索引推进，t 仅作参考）。

用法:
    python gen_uturn_path.py                                  # 默认 L=10 R=3 spacing=0.2 speed=0.5，左掉头
    python gen_uturn_path.py --length 12 --radius 4 --speed 0.6
    python gen_uturn_path.py --right -o /tmp/uturn_right.yaml

py2.7 / py3 兼容（工控机 python = 2.7）；输出强制 LF，避免拷到车上变 CRLF。
"""

import argparse
import io
import math
import os
import sys

HERE = os.path.dirname(os.path.realpath(__file__))
DEFAULT_OUT = os.path.join(os.path.dirname(HERE), "paths", "uturn_path.yaml")


def norm_yaw(a):
    """把偏航角规整到 (-pi, pi]。"""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a <= -math.pi:
        a += 2.0 * math.pi
    return a


def build_points(length, radius, spacing, left):
    """返回 [(x, y, yaw), ...]，按弧长等间隔采样，含所有关键端点。"""
    sgn = 1.0 if left else -1.0
    pts = []

    # 1) 去程直行段：(0,0) -> (length, 0)，yaw = 0
    n1 = max(1, int(round(length / spacing)))
    for i in range(n1 + 1):
        s = length * i / float(n1)
        pts.append((s, 0.0, 0.0))

    # 2) 180 度圆弧：圆心 (length, sgn*radius)，yaw 从 0 转到 sgn*pi
    arc_len = math.pi * radius
    n2 = max(2, int(round(arc_len / spacing)))
    for i in range(1, n2 + 1):
        phi = math.pi * i / float(n2)
        x = length + sgn * radius * math.sin(phi)
        y = sgn * radius - sgn * radius * math.cos(phi)
        pts.append((x, y, norm_yaw(sgn * phi)))

    # 3) 回程直行段：(length, sgn*2R) -> (0, sgn*2R)，yaw = sgn*pi
    n3 = max(1, int(round(length / spacing)))
    for i in range(1, n3 + 1):
        s = length * i / float(n3)
        pts.append((length - s, sgn * 2.0 * radius, norm_yaw(sgn * math.pi)))

    return pts


def cum_times(pts, speed):
    """按累计平面距离 / speed 折算每点时刻。"""
    ts = [0.0]
    for i in range(1, len(pts)):
        d = math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1])
        ts.append(ts[-1] + d / speed)
    return ts


def write_yaml(path, pts, ts, frame_id):
    out = []
    out.append("frame_id: %s" % frame_id)
    # 显式声明坐标是"相对回放起点"的，避免 imu_path_nav 走 legacy 绝对坐标转换分支
    out.append("relative_to_start: true")
    out.append("points:")
    for i, (x, y, yaw) in enumerate(pts):
        out.append("- t: %.6f" % ts[i])
        out.append("  x: %.6f" % x)
        out.append("  y: %.6f" % y)
        out.append("  yaw: %.6f" % yaw)
    # newline="\n" 保证在 Windows 上也写出纯 LF；encoding 固定 utf-8 不受中文 Windows 的 GBK 影响
    f = io.open(path, "w", encoding="utf-8", newline="\n")
    try:
        f.write(u"\n".join(out) + u"\n")
    finally:
        f.close()


def main():
    ap = argparse.ArgumentParser(
        description="生成 U 型路径 yaml（A11 无人车视频用）")
    ap.add_argument("--length", type=float, default=10.0,
                    help="直行段长度 L，米（默认 10）")
    ap.add_argument("--radius", type=float, default=3.0,
                    help="掉头圆弧半径 R，米（默认 3）")
    ap.add_argument("--spacing", type=float, default=0.2,
                    help="采样间距，米（默认 0.2，与 lap_path.yaml 一致）")
    ap.add_argument("--speed", type=float, default=0.5,
                    help="折算 t 用的巡航速度 m/s（默认 0.5，应与运行时 ~replay_speed 一致）")
    ap.add_argument("--right", action="store_true",
                    help="向右掉头（默认向左，即朝 +y 侧）")
    ap.add_argument("--frame-id", default="odom", help="坐标系（默认 odom）")
    ap.add_argument("-o", "--output", default=DEFAULT_OUT, help="输出 yaml 路径")
    args = ap.parse_args()

    if args.length <= 0.0 or args.radius <= 0.0 or args.spacing <= 0.0 or args.speed <= 0.0:
        sys.stderr.write("ERROR: length / radius / spacing / speed 都必须 > 0\n")
        return 1

    pts = build_points(args.length, args.radius, args.spacing, not args.right)
    ts = cum_times(pts, args.speed)
    write_yaml(args.output, pts, ts, args.frame_id)

    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    total = ts[-1] * args.speed
    sys.stdout.write("写出: %s\n" % args.output)
    sys.stdout.write("点数: %d（间距 %.2f m）\n" % (len(pts), args.spacing))
    sys.stdout.write("总里程: %.3f m\n" % total)
    sys.stdout.write("按 %.2f m/s 跑完约: %.1f s\n" % (args.speed, ts[-1]))
    sys.stdout.write("包围盒: x=[%.2f, %.2f] y=[%.2f, %.2f]  占地 %.1f x %.1f m\n"
                     % (min(xs), max(xs), min(ys), max(ys),
                        max(xs) - min(xs), max(ys) - min(ys)))
    sys.stdout.write("起点: (%.3f, %.3f, %.3f)  终点: (%.3f, %.3f, %.3f)\n"
                     % (pts[0][0], pts[0][1], pts[0][2],
                        pts[-1][0], pts[-1][1], pts[-1][2]))
    sys.stdout.write("掉头方向: %s\n" % ("右" if args.right else "左"))
    sys.stdout.write("提示: 圆弧半径不得小于 R_min = wheelbase / tan(max_steer_angle)\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
