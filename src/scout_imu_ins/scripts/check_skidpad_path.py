#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""check_skidpad_path.py — 校验 skidpad 路径 YAML 是否满足 imu_path_nav.py 的要求。

只做只读检查，不修改任何文件。检查项：
  1. yaml.safe_load 能读（与 imu_path_nav.py:324 完全相同的加载方式）
  2. relative_to_start=true 分支下代码**不做 float() 转换**，故所有数值必须是
     float 而不是 str —— 否则 _control_loop 的 `tx - cx` 直接 TypeError
  3. yaw 字段与相邻点弦向一致（控制器追点用 atan2，终点判据用 yaw）
  4. 分段后对每段做 Kasa 圆拟合，核对半径/圆心/圈数
  5. 点间距均匀、无跳变；转向可行性（对应 vcu_bridge 的 Ackermann 换算）
"""

from __future__ import division, print_function

import math
import sys

import yaml


def norm(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def kasa(seg):
    """Kasa 最小二乘圆拟合。返回 (cx, cy, R, rms)。"""
    m = len(seg)
    Sx = sum(p[0] for p in seg)
    Sy = sum(p[1] for p in seg)
    Sxx = sum(p[0] * p[0] for p in seg)
    Syy = sum(p[1] * p[1] for p in seg)
    Sxy = sum(p[0] * p[1] for p in seg)
    Sxz = sum(p[0] * (p[0] ** 2 + p[1] ** 2) for p in seg)
    Syz = sum(p[1] * (p[0] ** 2 + p[1] ** 2) for p in seg)
    Sz = sum(p[0] ** 2 + p[1] ** 2 for p in seg)

    M = [[Sxx, Sxy, Sx], [Sxy, Syy, Sy], [Sx, Sy, m]]
    B = [-Sxz, -Syz, -Sz]
    for c in range(3):
        pv = max(range(c, 3), key=lambda r: abs(M[r][c]))
        M[c], M[pv] = M[pv], M[c]
        B[c], B[pv] = B[pv], B[c]
        for r in range(c + 1, 3):
            f = M[r][c] / M[c][c]
            for k in range(c, 3):
                M[r][k] -= f * M[c][k]
            B[r] -= f * B[c]
    D = [0.0, 0.0, 0.0]
    for r in (2, 1, 0):
        s = B[r] - sum(M[r][k] * D[k] for k in range(r + 1, 3))
        D[r] = s / M[r][r]
    cx, cy = -D[0] / 2.0, -D[1] / 2.0
    R = math.sqrt(cx * cx + cy * cy - D[2])
    rms = math.sqrt(sum((math.hypot(p[0] - cx, p[1] - cy) - R) ** 2 for p in seg) / m)
    return cx, cy, R, rms


def main(path, exp_R, wheelbase=1.55, max_steer=30.0, v=0.35):
    fails = []

    with open(path) as f:
        data = yaml.safe_load(f) or {}
    pts = data.get("points", [])
    print("[1] safe_load: frame_id=%r relative_to_start=%r npoints=%d"
          % (data.get("frame_id"), data.get("relative_to_start"), len(pts)))
    if len(pts) < 2:
        print("FAIL: 点数不足"); return 1

    bad = [(i, k, type(p[k]).__name__)
           for i, p in enumerate(pts) for k in ("x", "y", "yaw", "t")
           if not isinstance(p[k], float)]
    print("[2] 非 float 字段: %d %s" % (len(bad), bad[:5]))
    if bad:
        fails.append("字段类型不是 float（relative_to_start 分支不做转换）")

    P = [(p["x"], p["y"], p["yaw"]) for p in pts]
    n = len(P)

    # ★ 回放起点约定：_begin_replay 以启动瞬间车姿为原点且 _replay_index=0，
    #    所以 path_points[0] 必须就是车当前所在处。若首点在别处，控制器
    #    会算出 yaw_err=atan2(...) 并原地掉头 —— 跑动直接报废。
    if abs(P[0][0]) > 1e-9 or abs(P[0][1]) > 1e-9 or abs(P[0][2]) > 1e-9:
        print("    首点 (%.6f, %.6f, %.6f) 不在原点/朝向 +x"
              % P[0])
        fails.append("首点不在原点，回放会原地掉头")
    else:
        print("    首点 = 原点、朝向 +x ✓（满足 _begin_replay 起点约定）")

    # 逐点转角，用于分段
    step = []
    for i in range(1, n):
        dx = P[i][0] - P[i - 1][0]
        dy = P[i][1] - P[i - 1][1]
        ds = math.hypot(dx, dy)
        dth = norm(P[i][2] - P[i - 1][2])
        step.append((ds, dth, 0.0 if ds < 1e-9 else dth / ds))
    ds_list = [s[0] for s in step]
    kappa = [s[2] for s in step]

    # 分段：按曲率**符号**分。直线 k≈0，圆弧按正负分顺/逆时针 —— 两个圆虽然
    # 相切（中间没有直线段），但旋向相反，必须靠符号才能切开。
    THRESH = 1e-4

    def mode_of(k):
        if abs(k) <= THRESH:
            return 0
        return 1 if k > 0 else -1

    segs = []
    cur = [0]
    mode = mode_of(kappa[0])
    for i, k in enumerate(kappa):
        m = mode_of(k)
        if m != mode:
            segs.append((mode, cur))
            cur = []
            mode = m
        cur.append(i + 1)
    segs.append((mode, cur))

    print("[3] 分段 %d 段 (间隔 %.4f..%.4f m)"
          % (len(segs), min(ds_list), max(ds_list)))
    junction_idx = set()
    arcs = []
    for j, (mode_j, idxs) in enumerate(segs):
        is_arc = mode_j != 0
        kind = ("逆时针圆" if mode_j > 0 else "顺时针圆") if is_arc else "直线"
        r = kasa([P[i] for i in idxs]) if is_arc else None
        turn = sum(norm(P[i][2] - P[i - 1][2]) for i in idxs[1:])
        arc_len = sum(ds_list[i - 1] for i in idxs[1:])
        if r:
            cx, cy, R, rms = r
            print("    段%d %s 点数%4d 长%7.2f m 圆心(%8.4f,%8.4f) R=%.4f "
                  "rms=%.6f 转角%+7.2f° = %+.3f 圈"
                  % (j, kind, len(idxs), arc_len, cx, cy, R, rms,
                     math.degrees(turn), turn / (2 * math.pi)))
            if abs(R - exp_R) > 0.01:
                fails.append("段%d 半径 %.4f != 期望 %.4f" % (j, R, exp_R))
            arcs.append((j, cx, cy, R, turn, len(idxs)))
        else:
            print("    段%d %s 点数%4d 长%7.2f m 转角%+7.2f°"
                  % (j, kind, len(idxs), arc_len, math.degrees(turn)))
            if abs(turn) > 1e-6:
                fails.append("段%d 声明为直线却有转角 %.4f rad" % (j, turn))
        junction_idx.update([idxs[0], idxs[-1]])

    # 两圆关系：圆心距必须 = 2R（外切），且切点落在两圆心连线上
    if len(arcs) == 2:
        (_, c1x, c1y, R1, t1, _), (_, c2x, c2y, R2, t2, _) = arcs
        sep = math.hypot(c2x - c1x, c2y - c1y)
        print("    两圆心距 %.4f m = %.4f R (外切应为 %.4f)"
              % (sep, sep / exp_R, 2 * exp_R))
        if abs(sep - 2 * exp_R) > 0.02:
            fails.append("圆心距 %.4f != 2R %.4f，两圆非外切" % (sep, 2 * exp_R))
        # 切点应位于两圆心连线中点
        mx, my = (c1x + c2x) / 2.0, (c1y + c2y) / 2.0
        tp = min(P, key=lambda p: math.hypot(p[0] - mx, p[1] - my))
        dtp = math.hypot(tp[0] - mx, tp[1] - my)
        print("    切点 (%.4f, %.4f) 距两心连线中点 %.6f m" % (tp[0], tp[1], dtp))
        if dtp > 0.01:
            fails.append("切点偏离两心连线中点 %.4f m" % dtp)
        if abs(abs(t1) - abs(t2)) > 0.05:
            fails.append("两圈数不等 %+.3f vs %+.3f" % (t1, t2))
        if t1 * t2 >= 0:
            fails.append("两圆旋向相同，不构成八字（%+.3f / %+.3f）" % (t1, t2))
    else:
        fails.append("圆弧段数 %d != 2" % len(arcs))

    # yaw vs 弦向：接缝处半格弦-切线伪影是正常的（量级 间距/(2R)），单独统计
    worst_in, worst_in_i = 0.0, -1
    worst_j, worst_j_i = 0.0, -1
    for i in range(1, n - 1):
        chord = math.atan2(P[i + 1][1] - P[i - 1][1], P[i + 1][0] - P[i - 1][0])
        e = abs(norm(chord - P[i][2]))
        if i in junction_idx:
            if e > worst_j:
                worst_j, worst_j_i = e, i
        else:
            if e > worst_in:
                worst_in, worst_in_i = e, i
    # 段内阈值 1e-4 rad（0.0057°）：x/y 以 %.6f 输出，弦长约 0.4 m，
    # 舍入 5e-7 m 造成的弦向误差 ≈ 1.3e-6 rad，故 1e-4 已留足两个数量级余量；
    # 相比控制器自己的 0.25 m / 0.25 rad 容差更是可以忽略。
    print("[4] yaw vs 弦向  段内最大 %.2e rad @%d | 接缝最大 %.2e rad @%d "
          "(理论 %.2e)"
          % (worst_in, worst_in_i, worst_j, worst_j_i,
             max(ds_list) / (2 * exp_R)))
    if worst_in > 1e-4:
        fails.append("段内 yaw 与行进方向不符 %.3e rad" % worst_in)
    if worst_j > 2.0 * max(ds_list) / (2 * exp_R):
        fails.append("接缝 yaw 偏差超预期 %.3e rad" % worst_j)

    # 转向可行性
    kmax = max(abs(k) for k in kappa)
    rmin = 1.0 / kmax if kmax > 0 else float("inf")
    steer = math.degrees(math.atan(wheelbase / rmin))
    omega = v / rmin
    print("[5] 最小转弯半径 %.3f m | @%.2f m/s 需要 ω=%.4f rad/s, 前轮 %.2f° "
          "(max_angular=1.0, max_steer=%.0f°)"
          % (rmin, v, omega, steer, max_steer))
    if abs(steer) > max_steer:
        fails.append("前轮转角 %.2f° 超过 max_steer %.0f°" % (steer, max_steer))
    if omega > 1.0:
        fails.append("角速度 %.3f 超过 max_angular 1.0" % omega)

    length = sum(ds_list)
    print("[6] 总长 %.2f m | 路点数 %d" % (length, n))

    print()
    if fails:
        print("FAIL (%d)" % len(fails))
        for f in fails:
            print("  - %s" % f)
        return 1
    print("PASS 全部检查通过")
    return 0


if __name__ == "__main__":
    p = sys.argv[1] if len(sys.argv) > 1 else "skidpad_reg.yaml"
    sys.exit(main(p, 9.125))
