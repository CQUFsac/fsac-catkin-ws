#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""ACCEL (直线加速) 软件闭环仿真 (SIL)

目的（2026-11-17 使用者要求）：
  1) 直接给定锥桶位置，构建一条直线加速赛道；
  2) 测试"开局先给车轮一个小偏移"时，ACCEL 固定 2° 小角度转向的修正效果；
  3) 测试"识别到黄色锥桶 -> 延时(车尾过线) -> 刹车停住"的时机（黄色刹车线）。

本脚本是**离线运动学闭环仿真**，不碰实车/ROS：
  - 车辆：自行车模型（后轴为参考点），L=1.55 m（占位，未实测）；
  - 纵向：恒定驱动加速度（APPROX，对应 ACCEL 恒定转矩 327），到 40 km/h 封顶；
  - 横向：ACCEL 直发层逻辑：yolo 角速度 ω 的**符号** -> 固定 ±2° 车轮角（含 0.005 rad/s
    死区 + 0.5 滞回，与实际 accel_cmd.py 参数一致）；
  - 感知：用给定锥桶位置直接算"完美感知"的中线误差（无 YOLO 检测误差）；
  - 黄色刹车线：车头相机到黄线距离 <= d_detect 时认为"识别到黄锥很近"，
    然后按**车尾过线**计算延时 delay=(d_cam+d_detect)/v → 到点刹车；
    同时给出"固定 1.5 s 延时"的对照结果。

运行（Python 2.7/3.x 均可，需 numpy + matplotlib）：
    python sim_accel_sil.py

输出目录：./sim_out/
    summary.txt            文本汇总
    sim_summary.png        图：轨迹 / 横向误差 / 车轮角 / 速度
    sim_yellow_brake.mp4   黄色刹车线场景的俯视动画（可选，若 cv2 可用）
    *.csv                  每个场景的时序数据
"""

from __future__ import division, print_function

import math
import os
import csv

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

try:
    import cv2
except Exception:
    cv2 = None

# =============================================================================
# 场景参数（可按实车/场地修改）
# =============================================================================
TRACK = {
    "half_width": 1.9,       # 锥桶到中线横向距离 m（FSSAE 加速赛典型 3.8m 宽）
    "cone_x_start": 5.0,     # 第一个锥桶 x
    "cone_x_end": 70.0,      # 最后一个锥桶 x
    "cone_dx": 5.0,          # 锥桶间距 m
    "yellow_x": 75.0,        # 黄色刹车线（黄锥）x 位置 m
    "stop_area_x": 100.0,    # 停车区最远 x（参考值）
}

CAR = {
    "wheelbase": 1.55,       # m（占位，待实测）
    "d_cam": 2.0,            # 后轴 -> 车头相机纵向距离 m（估计值，待实测）
    "v_cap": 40.0 / 3.6,     # 目标最高车速 40 km/h = 11.11 m/s
    "a_drive": 3.0,          # 驱动加速度 m/s²（占位：与 327 转矩/车重相关，待实测标定）
    "a_brake": 8.0,          # 刹车减速度 m/s²（占位，待实测标定）
    "steer_tau": 0.08,       # 前轮角一阶响应时间常数 s
}

# accel_cmd.py 直发层参数（与车上代码一致）
ACCEL = {
    "steer_wheel_deg": 2.0,  # 固定前轮角 ±2°
    "deadband_rad": 0.005,   # ω 死区
    "hysteresis_ratio": 0.5, # 滞回比例（d_off = deadband * ratio）
    "steer_sign": 1.0,       # 与实车实测方向一致（左负右正，见 accel_cmd.py 注释）
}

# yolo 控制器参数（与 yolo_trt_cone_follower.py CFG 一致，用于模拟 /cmd_vel.angular.z）
YOLO = {
    "k_steer": 0.32,
    "max_angular": 0.22,
    "angular_output_alpha": 0.15,
    "straight_angle_deadband_rad": 0.07,   # 本仿真不模拟"直道判定"，保留参数备查
}

# 黄锥检测/刹车参数
YELLOW = {
    "d_detect": 10.0,        # 车头相机到黄线的触发距离 m（"识别到很近"的经验值）
    "delay_fixed": 1.5,      # 对照：固定延时 s（车上当前默认 yellow_brake_delay_s=1.5）
    "v_min_for_delay": 1.0,  # 计算闭环延时的最低速度，防除零
}

SIM = {
    "dt": 0.01,              # 积分步长 s
    "ctrl_dt": 1.0 / 30.0,   # yolo 30Hz
    "t_max": 20.0,
    "t_offset": 0.5,         # 开局前 0.5s 使用初始车轮偏移
}

OUT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "sim_out")


# =============================================================================
# 几何：给定锥桶位置
# =============================================================================
def build_track():
    """返回 (left_cones, right_cones, yellow_cones)，单位 m。

    真实 FSAE 加速道习惯：左侧红/橙锥（模型 rc，class 1），右侧蓝锥（模型 bc，class 0）；
    黄锥（class 2）在终点作为刹车线标记。本仿真不依赖颜色识别，只给位置。
    """
    xs = np.arange(TRACK["cone_x_start"],
                   TRACK["cone_x_end"] + 1e-9,
                   TRACK["cone_dx"])
    hw = TRACK["half_width"]
    left = [(float(x), +hw) for x in xs]     # 左侧（世界 y 正 = 左）
    right = [(float(x), -hw) for x in xs]    # 右侧
    yellow = [(TRACK["yellow_x"], +hw), (TRACK["yellow_x"], -hw)]
    return left, right, yellow


# =============================================================================
# 车辆仿真
# =============================================================================
class Vehicle(object):
    def __init__(self):
        self.x = 0.0        # 后轴世界 x
        self.y = 0.0        # 后轴世界 y（左正）
        self.psi = 0.0      # 航向（左正）
        self.v = 0.0
        self.delta = 0.0    # 前轮角（右正，单位 rad），对应 CAN θ0 正=右

    def step(self, dt, delta_target, v_brake):
        if v_brake:
            self.v = max(0.0, self.v - CAR["a_brake"] * dt)
        else:
            self.v = min(CAR["v_cap"], self.v + CAR["a_drive"] * dt)
        # 前轮角一阶响应
        tau = max(CAR["steer_tau"], 1e-3)
        self.delta += (delta_target - self.delta) * min(1.0, dt / tau)
        # 自行车模型（后轴参考点；delta 右正 -> 右转 -> psi 减小）
        if self.v > 1e-6:
            dpsi = -(self.v / CAR["wheelbase"]) * math.tan(self.delta) * dt
            self.psi += dpsi
            self.x += self.v * math.cos(self.psi) * dt
            self.y += self.v * math.sin(self.psi) * dt

    def front_x(self):
        return self.x + CAR["d_cam"] * math.cos(self.psi)


# =============================================================================
# yolo 角速度（完美感知：由锥桶位置计算中线误差） + ACCEL 符号映射
# =============================================================================
class Controller(object):
    def __init__(self, policy="fixed", kp_deg_per_rad=10.0):
        self.w_smooth = 0.0
        self.steer_state = 0
        self.policy = policy           # fixed / step / prop
        self.kp_deg_per_rad = kp_deg_per_rad
        self.last_ctrl_t = -1.0

    def yolo_omega(self, veh, t, lookahead=8.0):
        """完美感知：在车前 lookahead 处取中线点，算 yolo 的 angular.z。"""
        # 车身前方 lookahead 处的预测横向位置（左正），中线 y=0
        err_left = veh.y + lookahead * math.sin(veh.psi)
        # yolo: angle=atan2(dx,dy)；dx 与"中线相对车头左右偏差"同号；steer_sign=-1
        angle = math.atan2(err_left, lookahead)
        w = -YOLO["k_steer"] * angle
        w = max(-YOLO["max_angular"], min(YOLO["max_angular"], w))
        # yolo 30Hz 输出 + 一阶平滑
        if t - self.last_ctrl_t >= SIM["ctrl_dt"]:
            self.w_smooth = (1.0 - YOLO["angular_output_alpha"]) * self.w_smooth \
                            + YOLO["angular_output_alpha"] * w
            self.last_ctrl_t = t
        return self.w_smooth

    def accel_delta_target(self, w):
        """ACCEL 直发层：ω 符号 -> 固定 ±2° 前轮角，带死区 + 滞回。

        policy:
          fixed : 车上当前逻辑（符号 -> 固定 ±2°）
          step  : 对照（|w|<0.05 时 ±1°，否则 ±2°）
          prop  : 对照（δ = clip(-kp·ω, ±2°)，小误差自动小角）
        """
        if self.policy == "prop":
            deg = -float(self.kp_deg_per_rad) * float(w)   # ω>0=左 -> δ<0
            deg = max(-ACCEL["steer_wheel_deg"], min(ACCEL["steer_wheel_deg"], deg))
            return math.radians(deg) * ACCEL["steer_sign"]
        d_on = ACCEL["deadband_rad"]
        d_off = d_on * ACCEL["hysteresis_ratio"]
        if abs(w) >= d_on:
            self.steer_state = 1 if w > 0 else -1
        elif self.steer_state != 0 and abs(w) < d_off:
            self.steer_state = 0
        if self.steer_state > 0:        # ω>0 = 左 -> 车轮左（CAN 负）
            deg = -ACCEL["steer_wheel_deg"]
        elif self.steer_state < 0:      # ω<0 = 右 -> 车轮右（CAN 正）
            deg = +ACCEL["steer_wheel_deg"]
        else:
            deg = 0.0
        if self.policy == "step" and deg != 0.0:
            # 对照策略：小误差给 ±1°，大误差给 ±2°（|w| 阈值 0.05 仅作对比）
            if abs(w) < 0.05:
                deg = math.copysign(1.0, deg) * 1.0
        return math.radians(deg) * ACCEL["steer_sign"]


# =============================================================================
# 一次仿真
# =============================================================================
def run_case(init_offset_deg=0.0, policy="fixed", kp_deg_per_rad=10.0,
             yellow_brake=False, fixed_delay=None, record_anim=False):
    veh = Vehicle()
    ctrl = Controller(policy=policy, kp_deg_per_rad=kp_deg_per_rad)
    n = int(SIM["t_max"] / SIM["dt"]) + 1
    log = []
    anim = []
    state = {
        "yellow_triggered": False,
        "yellow_t_trig": None,
        "brake": False,
        "t_brake": None,
        "delay": None,
        "v_at_trig": None,
        "x_rear_at_brake": None,
        "x_stop": None,
        "reason": None,
    }
    for i in range(n):
        t = i * SIM["dt"]
        # --- 黄锥识别 / 刹车时序（用给定锥桶位置做"完美识别"） ---
        if yellow_brake and not state["yellow_triggered"]:
            dist_cam = TRACK["yellow_x"] - veh.front_x()
            if dist_cam <= YELLOW["d_detect"]:
                state["yellow_triggered"] = True
                state["yellow_t_trig"] = t
                state["v_at_trig"] = veh.v
                if fixed_delay is not None:
                    delay = float(fixed_delay)
                else:
                    # 车尾过线：触发时后轴到黄线距离 = d_cam + d_detect
                    v_now = max(veh.v, YELLOW["v_min_for_delay"])
                    delay = (CAR["d_cam"] + YELLOW["d_detect"]) / v_now
                state["delay"] = delay
        if state["yellow_triggered"] and not state["brake"]:
            if t >= state["yellow_t_trig"] + state["delay"]:
                state["brake"] = True
                state["t_brake"] = t
                state["x_rear_at_brake"] = veh.x

        # --- 控制（开局前 t_offset 秒用初始车轮偏移） ---
        if t < SIM["t_offset"]:
            delta_target = math.radians(init_offset_deg) * ACCEL["steer_sign"]
        else:
            w = ctrl.yolo_omega(veh, t)
            delta_target = ctrl.accel_delta_target(w)

        # --- 车辆积分 ---
        veh.step(SIM["dt"], delta_target, state["brake"])
        log.append((t, veh.x, veh.y, veh.psi, veh.v, veh.delta, state["brake"]))
        if record_anim and (i % 3 == 0):
            anim.append((t, veh.x, veh.y, veh.psi, veh.v, veh.delta, state["brake"],
                         state["yellow_triggered"], state["yellow_t_trig"],
                         state["delay"]))
        if state["brake"] and veh.v <= 1e-3:
            state["x_stop"] = veh.x
            state["reason"] = "braked_to_stop"
            break
        if (not yellow_brake) and veh.x >= TRACK["cone_x_end"]:
            state["reason"] = "reached_finish_line"
            break
        if yellow_brake and veh.x >= TRACK["stop_area_x"]:
            state["reason"] = "stop_area_limit"
            break
    if state["x_stop"] is None:
        state["x_stop"] = veh.x
    return np.array(log, dtype=np.float64), state, anim


# =============================================================================
# 指标
# =============================================================================
def metrics(arr, t_control_start=SIM["t_offset"]):
    t, x, y, psi, v, delta, brake = [arr[:, k] for k in range(7)]
    m = t >= t_control_start
    y_c = y[m]
    d_c = delta[m]
    flips = int(np.sum(np.sign(d_c[1:]) != np.sign(d_c[:-1])) * 0 or
                np.sum((d_c[1:] > 0) & (d_c[:-1] < 0)) +
                np.sum((d_c[1:] < 0) & (d_c[:-1] > 0)))
    settle = None
    for k in range(len(y_c)):
        if np.all(np.abs(y_c[k:]) < 0.05):
            settle = float(t[m][k] - t_control_start)
            break
    return {
        "max_abs_y": float(np.max(np.abs(y))),
        "max_abs_y_after_ctrl": float(np.max(np.abs(y_c))),
        "rms_y_after_ctrl": float(np.sqrt(np.mean(y_c ** 2))),
        "y_at_end": float(y[-1]),
        "steer_flips": flips,
        "settle_time_s": settle,
        "v_end": float(v[-1]),
        "x_end": float(x[-1]),
        "brake": bool(brake[-1] > 0.5),
    }


# =============================================================================
# 动画（俯视）
# =============================================================================
def make_animation(anim, left, right, yellow, path, fps=30):
    if cv2 is None or not anim:
        return None
    W, H = 960, 420
    x_min, x_max = -10.0, TRACK["stop_area_x"] + 10.0
    y_min, y_max = -4.0, 4.0

    def wx(x):
        return int((x - x_min) / (x_max - x_min) * (W - 1))

    def wy(y):
        return int(H - 1 - (y - y_min) / (y_max - y_min) * (H - 1))

    writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"mp4v"), fps, (W, H))
    for f in anim:
        t, x, y, psi, v, delta, brake, ytrig, ttrig, delay = f
        img = np.full((H, W, 3), 235, np.uint8)
        # 赛道边线
        cv2.line(img, (wx(0), wy(+TRACK["half_width"])),
                 (wx(TRACK["stop_area_x"]), wy(+TRACK["half_width"])),
                 (150, 150, 150), 1)
        cv2.line(img, (wx(0), wy(-TRACK["half_width"])),
                 (wx(TRACK["stop_area_x"]), wy(-TRACK["half_width"])),
                 (150, 150, 150), 1)
        # 锥桶：左红、右蓝、黄线
        for (cx, cy) in left:
            cv2.circle(img, (wx(cx), wy(cy)), 4, (0, 0, 220), -1)
        for (cx, cy) in right:
            cv2.circle(img, (wx(cx), wy(cy)), 4, (220, 80, 0), -1)
        for (cx, cy) in yellow:
            cv2.circle(img, (wx(cx), wy(cy)), 6, (0, 220, 255), -1)
        # 车（后轴参考点 + 朝向）
        L = CAR["wheelbase"]
        fx = x + L * math.cos(psi)
        fy = y + L * math.sin(psi)
        cv2.line(img, (wx(x), wy(y)), (wx(fx), wy(fy)), (30, 30, 30), 3)
        cv2.circle(img, (wx(x), wy(y)), 6, (0, 140, 0), -1)
        # 文字
        txt = "t=%.2fs  x=%.1fm  y=%.3fm  v=%.1fkm/h  steer=%s%s" % (
            t, x, y, v * 3.6,
            ("L" if delta < 0 else ("R" if delta > 0 else "-")),
            "  BRAKE" if brake else "")
        cv2.putText(img, txt, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 0, 0), 1)
        if ytrig:
            txt2 = "yellow seen at t=%.2fs -> brake at t=%.2fs (delay %.2fs)" % (
                ttrig, ttrig + delay, delay)
            cv2.putText(img, txt2, (8, 38), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 100, 160), 1)
        writer.write(img)
    writer.release()
    return path


# =============================================================================
# 主流程
# =============================================================================
def main():
    if not os.path.isdir(OUT_DIR):
        os.makedirs(OUT_DIR)
    left, right, yellow = build_track()

    # ---- 1) 小角度转向：开局给不同车轮偏移（当前固定 ±2° 策略） ----
    offsets = [0.0, 0.5, 1.0, 1.5, 2.0]
    cases = {}
    summary_lines = ["=== ACCEL SIL (直线加速 软件闭环仿真) ===",
                     "赛道: x=%.1f~%.1fm 锥桶 y=±%.2fm; 黄线 x=%.1fm; 车 L=%.2fm, d_cam=%.2fm" % (
                         TRACK["cone_x_start"], TRACK["cone_x_end"], TRACK["half_width"],
                         TRACK["yellow_x"], CAR["wheelbase"], CAR["d_cam"]),
                     "驱动 a=%.1f m/s², 刹车 a=%.1f m/s², v_cap=%.1f km/h, 前轮角固定 ±%.1f°" % (
                         CAR["a_drive"], CAR["a_brake"], CAR["v_cap"] * 3.6,
                         ACCEL["steer_wheel_deg"]),
                     "初始车轮偏移只作用于开局 %.2fs，然后进入 ACCEL 闭环" % SIM["t_offset"],
                     "",
                     "--- 1) 小角度转向（固定 ±2° 策略，偏移 + = 右）---",
                     "offset_deg  max|y|(m)  max|y|ctrl(m)  rms_y(m)  steer_flips  settle(s)  y_end(m)"]
    for off in offsets:
        arr, st, _ = run_case(init_offset_deg=off, policy="fixed", yellow_brake=False)
        cases["fixed_%+0.1f" % off] = (arr, st)
        m = metrics(arr)
        line = "%+5.1f      %8.3f  %12.3f  %8.3f  %10d  %8s  %8.3f" % (
            off, m["max_abs_y"], m["max_abs_y_after_ctrl"], m["rms_y_after_ctrl"],
            m["steer_flips"],
            ("%.2f" % m["settle_time_s"]) if m["settle_time_s"] is not None else "never",
            m["y_at_end"])
        summary_lines.append(line)
        # CSV
        with open(os.path.join(OUT_DIR, "small_offset_%+0.1f.csv" % off), "w") as f:
            w = csv.writer(f)
            w.writerow(["t", "x", "y", "psi", "v", "delta", "brake"])
            for row in arr:
                w.writerow(["%.5f" % v for v in row])

    # ---- 2) 对照：小角度分级 / 比例策略 ----
    summary_lines += ["", "--- 2) 对照策略（仅用于评估小角度修正，车上默认仍是 fixed ±2°）---",
                      "policy/offset  max|y|ctrl(m)  rms_y(m)  steer_flips  settle(s)"]
    for off in [1.0, 2.0]:
        arr, st, _ = run_case(init_offset_deg=off, policy="step", yellow_brake=False)
        cases["step_%+0.1f" % off] = (arr, st)
        m = metrics(arr)
        summary_lines.append("step %+5.1f      %12.3f  %8.3f  %10d  %8s" % (
            off, m["max_abs_y_after_ctrl"], m["rms_y_after_ctrl"],
            m["steer_flips"],
            ("%.2f" % m["settle_time_s"]) if m["settle_time_s"] is not None else "never"))
        with open(os.path.join(OUT_DIR, "step_offset_%+0.1f.csv" % off), "w") as f:
            w = csv.writer(f)
            w.writerow(["t", "x", "y", "psi", "v", "delta", "brake"])
            for row in arr:
                w.writerow(["%.5f" % v for v in row])

    for kp in [6.0, 10.0, 16.0]:
        for off in [1.0, 2.0]:
            arr, st, _ = run_case(init_offset_deg=off, policy="prop",
                                  kp_deg_per_rad=kp, yellow_brake=False)
            cases["prop_kp%g_%+0.1f" % (kp, off)] = (arr, st)
            m = metrics(arr)
            summary_lines.append("prop kp=%-4.1f %+4.1f  %12.3f  %8.3f  %10d  %8s" % (
                kp, off, m["max_abs_y_after_ctrl"], m["rms_y_after_ctrl"],
                m["steer_flips"],
                ("%.2f" % m["settle_time_s"]) if m["settle_time_s"] is not None else "never"))
            with open(os.path.join(OUT_DIR, "prop_kp%g_offset_%+0.1f.csv" % (kp, off)), "w") as f:
                w = csv.writer(f)
                w.writerow(["t", "x", "y", "psi", "v", "delta", "brake"])
                for row in arr:
                    w.writerow(["%.5f" % v for v in row])

    # ---- 3) 黄色刹车线：识别 -> 车尾过线延时 -> 刹车 ----
    arr_y, st_y, anim = run_case(init_offset_deg=0.5, policy="fixed",
                                 yellow_brake=True, record_anim=True)
    m_y = metrics(arr_y)
    cases["yellow"] = (arr_y, st_y)
    with open(os.path.join(OUT_DIR, "yellow_brake_closedloop.csv"), "w") as f:
        w = csv.writer(f)
        w.writerow(["t", "x", "y", "psi", "v", "delta", "brake"])
        for row in arr_y:
            w.writerow(["%.5f" % v for v in row])
    # 固定 1.5s 对照
    arr_yf, st_yf, _ = run_case(init_offset_deg=0.5, policy="fixed",
                                yellow_brake=True, fixed_delay=YELLOW["delay_fixed"])
    with open(os.path.join(OUT_DIR, "yellow_brake_fixed1p5s.csv"), "w") as f:
        w = csv.writer(f)
        w.writerow(["t", "x", "y", "psi", "v", "delta", "brake"])
        for row in arr_yf:
            w.writerow(["%.5f" % v for v in row])

    def yellow_line(st, tag):
        if st["yellow_t_trig"] is None:
            return "%s: no yellow trigger" % tag
        x_brake = st["x_rear_at_brake"]
        return ("%s: v_trig=%.1fkm/h delay=%.2fs t_brake=%.2fs  "
                "rear_at_brake=%.2fm (line %.2fm, err %+0.2fm)  stop_x=%.2fm "
                "(line+%.2fm, stop_area %.1fm)") % (
            tag, (st["v_at_trig"] or 0.0) * 3.6, st["delay"], st["t_brake"],
            x_brake, TRACK["yellow_x"], x_brake - TRACK["yellow_x"],
            st["x_stop"], st["x_stop"] - TRACK["yellow_x"],
            TRACK["stop_area_x"] - st["x_stop"])

    summary_lines += ["", "--- 3) 黄色刹车线（识别 -> 延时 -> 刹车停住）---",
                      yellow_line(st_y, "闭环(车尾过线)"),
                      yellow_line(st_yf, "对照:固定%.1fs延时" % YELLOW["delay_fixed"]),
                      "  说明: v_trig 为黄线被识别时的车速; rear_at_brake 为刹车时刻后轴位置",
                      "  (闭环目标 rear_at_brake≈黄线位置; stop_x 为完全停住位置)",
                      "", "--- 小角度指标解读 ---",
                      "  max|y|: 全程最大横向偏差; rms_y: 控制阶段横向误差 RMS;",
                      "  steer_flips: 控制阶段左/右来回换向次数（越大越抖）; settle: |y|<5cm 时间",
                      "  （本仿真车辆/轮胎参数是占位值，绝对值仅用于相对比较，场地实测后需校准）"]

    # ---- 图 ----
    fig, axes = plt.subplots(2, 2, figsize=(13, 8.5))
    # (a) 俯视轨迹
    ax = axes[0, 0]
    for (cx, cy) in left:
        ax.plot(cx, cy, "o", color="tab:red", ms=3)
    for (cx, cy) in right:
        ax.plot(cx, cy, "o", color="tab:blue", ms=3)
    for (cx, cy) in yellow:
        ax.plot(cx, cy, "o", color="gold", ms=8, mec="k")
    for tag in ["fixed_%+0.1f" % o for o in offsets]:
        arr = cases[tag][0]
        ax.plot(arr[:, 1], arr[:, 2], label=tag)
    ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")
    ax.set_title("top view: ACCEL centerline, initial wheel offset")
    ax.set_ylim(-3.0, 3.0); ax.grid(True, alpha=0.3); ax.legend(fontsize=7)
    # (b) y(t)
    ax = axes[0, 1]
    for tag in ["fixed_%+0.1f" % o for o in offsets]:
        arr = cases[tag][0]
        ax.plot(arr[:, 0], arr[:, 2], label=tag)
    ax.axhline(0.05, color="k", ls=":", lw=0.8)
    ax.axhline(-0.05, color="k", ls=":", lw=0.8)
    ax.set_xlabel("t [s]"); ax.set_ylabel("lateral y [m]")
    ax.set_title("lateral error vs time (after initial offset)")
    ax.grid(True, alpha=0.3); ax.legend(fontsize=7)
    # (c) 前轮角 δ(t)
    ax = axes[1, 0]
    for tag in ["fixed_%+0.1f" % o for o in offsets]:
        arr = cases[tag][0]
        ax.plot(arr[:, 0], np.degrees(arr[:, 5]), label=tag)
    ax.set_xlabel("t [s]"); ax.set_ylabel("front wheel delta [deg] (+=right)")
    ax.set_title("ACCEL steering: bang-bang ±2 deg (sign of yolo omega)")
    ax.grid(True, alpha=0.3); ax.legend(fontsize=7)
    # (d) 黄线场景：速度 + 刹车
    ax = axes[1, 1]
    ax.plot(arr_y[:, 0], arr_y[:, 4] * 3.6, "b-", label="v [km/h] (closed-loop delay)")
    ax.step(arr_y[:, 0], arr_y[:, 6] * 11.11, "r-", where="post", label="brake cmd (scaled)")
    ax.axvline(st_y["yellow_t_trig"], color="gold", ls="--", lw=1,
               label="yellow seen (t=%.2fs)" % st_y["yellow_t_trig"])
    ax.axvline(st_y["t_brake"], color="r", ls="--", lw=1,
               label="brake (t=%.2fs, delay %.2fs)" % (st_y["t_brake"], st_y["delay"]))
    ax.set_xlabel("t [s]"); ax.set_ylabel("km/h / brake")
    ax.set_title("yellow brake line: speed & brake timing")
    ax.grid(True, alpha=0.3); ax.legend(fontsize=7)
    fig.tight_layout()
    fig_path = os.path.join(OUT_DIR, "sim_summary.png")
    fig.savefig(fig_path, dpi=140)
    plt.close(fig)

    # 动画
    anim_path = os.path.join(OUT_DIR, "sim_yellow_brake.mp4")
    try:
        make_animation(anim, left, right, yellow, anim_path, fps=30)
    except Exception as e:
        summary_lines.append("animation failed: %r" % (e,))
        anim_path = None

    summary_lines += ["", "输出: %s" % OUT_DIR]
    summary = "\n".join(summary_lines)
    with open(os.path.join(OUT_DIR, "summary.txt"), "w") as f:
        f.write(summary + "\n")
    print(summary)
    if anim_path and os.path.isfile(anim_path):
        print("animation:", anim_path)


if __name__ == "__main__":
    main()
