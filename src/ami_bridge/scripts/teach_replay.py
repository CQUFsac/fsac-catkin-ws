#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""teach_replay.py — 把 teach_record.py 录的"人工示教"按【曲率-里程】剖面回放

【回放原理（不依赖位置 / 不依赖全局定位）】
  录制数据 -> 曲率 κ(t)=ω(t)/v(t)、里程 s(t)=∫v dt -> 重采样成 κ(s)、v(s)。
  回放时用【实时轮速积分出的里程 s_live】查表：

      v_cmd = speed_scale × v_rec(s_live)                # 速度剖面（可整体缩放）
      ω_tgt = v_live × κ_rec(s_live)                     # 曲率 × 当前速度 = 目标偏航角速度
      ω_cmd = steer_gain × ω_tgt + k_yaw×err + k_yaw_i×∫err
              （err = ω_tgt - ω_meas，ω_meas 来自 IMU 陀螺）

  ⇒ 走线形状只由 κ_rec(s) 决定：速度环有偏差、时间有滞后，只影响快慢，不影响走线；
  ⇒ 不需要绝对航向/位置，只积分"里程"这个标量（误差只是速度刻度的百分比，不累积）；
  ⇒ 速度可缩放：v 与 ω 同比例缩放时曲率不变（录 1.5 m/s 可以按 0.5 m/s 回放）。

【和 skidpad.py（规则几何兜底）的关系】
  本脚本回放"人实际开出来的走线"（贴合当天锥桶摆放）；skidpad.py 按规则 R=9.125 m 的
  两个圆兜底。两者共用：输入 IMU+轮速、输出 /cmd_vel+/cmd_brake、制动收尾。

【用法】
  # 1) 只看剖面，不动车（必须做！确认录制有效、符号合理）
  python teach_replay.py _in_file:=/home/agilex/teach_skidpad.csv _dry_run:=true
  # 判据：里程≈253 m、累计转角≈1440°（右2圈+左2圈）、净航向≈0°、
  #       |κ| 峰值≈1/9.125≈0.1096 1/m、/cmd_brake 订阅者=1
  # 2) 台架：架起车只验"通道/符号/制动"（轮子悬空不会有转角，跑一段就会因 s 不增长超时）
  python teach_replay.py _in_file:=... _require_as:=false _bench_stop_after:=3
  # 3) 场地：按录制的起点位姿摆车，真跑（AS_State 必须=2）
  python teach_replay.py _in_file:=/home/agilex/teach_skidpad.csv _speed_scale:=0.5

【参数（全部 ROS 私参可覆盖）】
  文件：~in_file / ~v_trim / ~smooth_n / ~start_offset_s / ~end_offset_s
  速度：~speed_scale(1.0) ~v_floor(0.08) ~accel_limit(0.5)
  转向：~steer_model(design) ~steer_linear_gain(2.885) ~steer_zero_deg(-0.4118)
        ~steer_zero_trim_deg(0) ~steer_sign(0=按录制自动) ~k_yaw(1.0) ~k_yaw_i(0.6) ~max_w(1.2)
  驱动换算：同 teach_record（~rpm_scale / ~rpm_signed / ~rpm_sign / ~drive_sign）
  安全：~require_as / ~as_driving / ~timeout / ~stall_time / ~brake_delay / ~brake_hold
  运行：~rate(20) ~bias_time(1.0) ~dry_run / ~bench_stop_after(0)

【2026-11-11 按车端实际代码适配（不改车端）】
  * 车端 vcu_bridge._d2s() 仍把 angular.z 换成 atan(L*ω/v) 写 CAN B2-3，而 CAN B2-3
    被当【方向盘角 θ0】解释（CAN=θ0*100）⇒ 回放时先把期望曲率反解成 θ0，再反算
    angular.z（设计公式见 mem:steering_geometry；`~steer_model` 可切 design/linear）。
  * 车端夹钳 ~max_steer_angle=75（方向盘角）；本脚本默认从
    /vcu_bridge/{wheelbase,max_steer_angle} 读同一组参数，保证与 _d2s 一致。
  * IMU 驱动不在 /opt/start.sh 里：跑之前先 roslaunch serial_imu imu_msg.launch。

py2.7 / py3 兼容；纯 LF。
"""

from __future__ import print_function

import bisect
import math
import os
import sys
import threading

import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32, Int8, String

# 同目录共用执行层（转矩闭环 + 转向机反解 + 新旧接口）
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from drive_core import DriveCore


DEFAULTS = {
    # --- 录制文件 ---
    "in_file": "/tmp/teach_skidpad.csv",
    "v_trim": 0.05,           # m/s 首尾低于它视为静止段（自动裁掉开头）
    "smooth_n": 5,            # 曲率/速度曲线滑动平均窗口（奇数）
    "start_offset_s": 0.0,    # m 手动再裁掉开头
    "end_offset_s": 0.0,      # m 手动再裁掉结尾
    # --- 速度 ---
    "speed_scale": 1.0,       # 回放速度缩放（仅在 use_rec_v=True 时用）
    "speed": 0.5,             # m/s 常量回放速度（推荐：只照抄 κ(s) 走线）
    "use_rec_v": False,       # True=照录制的 v(s) 剖面；False=常量速度（推荐）
    "v_floor": 0.08,          # m/s 运行段速度下限（避免查到 0）
    "accel_limit": 0.5,       # m/s^2 指令速度变化率限制（仅旧接口/统计用）
    # --- 转向（转向机几何，2026-11-11 按车端代码适配）---
    "steer_model": "design",  # design=用设计公式反解方向盘角；linear=θ0=gain*θ1+zero
    "steer_linear_gain": 2.885,   # linear 模式小角度传动比 dθ0/dθ1
    "steer_zero_deg": -0.4118,    # linear 模式：θ1=0 时的方向盘角（≈直行零位）
    "steer_zero_trim_deg": 0.0,   # 现场标定附加零位补偿（加在 θ0 上）
    "wheelbase": 0.0,         # m；0 = 读 /vcu_bridge/wheelbase（与 _d2s 同一个 L）
    "max_can_deg": 0.0,       # 方向盘角夹钳；0 = 读 /vcu_bridge/max_steer_angle
    "k_yaw": 1.0,             # 偏航角速度 P
    "k_yaw_i": 0.6,           # 偏航角速度 I（吸收转向机模型/装配误差）
    "max_w": 1.2,             # rad/s 期望偏航角速度上限
    "steer_sign": 0.0,        # 0=按录制自动推断；否则强制 ±1（实测：θ0 正=右转、负=左转）
    # --- 驱动换算 ---
    "gear_teeth_motor": 11.0,
    "gear_teeth_wheel": 37.0,
    "wheel_diameter": 0.40,
    "rpm_scale": 0.0,
    "rpm_signed": False,
    "rpm_sign": 1.0,
    "drive_sign": 1.0,
    "filt_v": 0.35,
    "filt_w": 0.35,
    # --- 话题 ---
    "imu_topic": "/imu/data",
    "speed_topic": "/vcu_bridge/speed",
    "as_topic": "/vcu_bridge/as_state",
    "cmd_topic": "/cmd_vel",
    "brake_topic": "/cmd_brake",
    # --- 安全 ---
    "require_as": True,
    "as_driving": 2,
    "as_wait": 30.0,
    "input_timeout": 10.0,
    "imu_timeout": 0.5,
    "speed_timeout": 1.5,
    "max_speed_meas": 4.0,
    "overshoot_abort": 8.0,   # m 里程超过剖面这么多就中止
    "stall_time": 6.0,        # s 指令前进但实测不动 -> 中止（查门控/符号）
    "timeout": 0.0,           # s 总超时（0=按录制时长自动估算）
    "brake_delay": 0.5,       # s 进 STOP 后多久请求制动
    "brake_hold": 2.0,        # s 制动保持（停稳后才退出）
    # --- 运行 ---
    "rate": 20.0,
    "bias_time": 1.0,
    "log_period": 1.0,
    "dry_run": False,
    "bench_stop_after": 0.0,  # m 台架用：里程到这就停（架起车时用）
}


def _p(name, default):
    return rospy.get_param("~" + name, default)


def _clip(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


def _norm(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a <= -math.pi:
        a += 2.0 * math.pi
    return a


def _smooth(vals, n):
    n = int(n)
    if n <= 1 or len(vals) < 3:
        return list(vals)
    half = n // 2
    m = len(vals)
    out = []
    for i in range(m):
        a = max(0, i - half)
        b = min(m, i + half + 1)
        out.append(sum(vals[a:b]) / float(b - a))
    return out


# ============================================================================
# 转向机几何（2026-11-11 车端核对后的适配；公式见 mem:steering_geometry）
# 车端 _d2s(v,w) 把 w 换成 atan(L*w/v) 写 CAN B2-3，而 CAN B2-3 被当【方向盘角 θ0】
# 解释（CAN=θ0*100），实际同侧车轮角 θ1=f(θ0)。所以命令链要反着走：
#   期望曲率 κ → θ1=atan(L*κ) → θ0=f⁻¹(θ1) → angular.z=(v_cmd/L)*tan(θ0)
# ============================================================================
def theta1_from_theta0(th0_deg):
    a = 335.0 + 0.3625 * float(th0_deg)
    val = (a * a - 103725.0) / (120.0 * math.sqrt(a * a + 4900.0))
    val = max(-1.0, min(1.0, val))
    return math.degrees(math.atan(a / 70.0) - math.acos(val))


def theta0_from_theta1(th1_deg, lo=-190.51, hi=148.27, iters=60):
    t = float(th1_deg)
    t = max(theta1_from_theta0(lo), min(theta1_from_theta0(hi), t))
    for _ in range(int(iters)):
        mid = 0.5 * (lo + hi)
        if theta1_from_theta0(mid) < t:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


class TeachReplay(object):
    P_SETTLE = "SETTLE"
    P_RUN = "RUN"
    P_STOP = "STOP"

    def __init__(self):
        rospy.init_node("teach_replay", anonymous=False)

        for k, v in DEFAULTS.items():
            val = _p(k, v)
            if isinstance(v, bool) and isinstance(val, ("".__class__, u"".__class__)):
                val = val.strip().lower() in ("1", "true", "yes", "on")
            setattr(self, k, val)

        self.rate_hz = float(self.rate)
        if float(self.rpm_scale) > 0.0:
            self.rpm_scale = float(self.rpm_scale)
        else:
            self.rpm_scale = (math.pi * float(self.wheel_diameter)
                              * float(self.gear_teeth_motor)
                              / (float(self.gear_teeth_wheel) * 60.0))

        # 转向机几何 / 车辆参数：0 = 从 vcu_bridge 全局参数读，保证与 _d2s 用同一个值
        if float(self.wheelbase) <= 0.0:
            self.wheelbase = float(rospy.get_param("/vcu_bridge/wheelbase", 1.55))
        self.wheelbase = max(0.2, float(self.wheelbase))
        if float(self.max_can_deg) <= 0.0:
            self.max_can_deg = float(rospy.get_param("/vcu_bridge/max_steer_angle", 75.0))
        self.max_can_deg = max(5.0, float(self.max_can_deg))
        self.steer_model = str(self.steer_model).strip().lower()

        # 录制 -> 剖面
        self.ss = []          # 里程 m（从 0 起）
        self.vv = []          # 录制车速 m/s
        self.kk = []          # 曲率 1/m
        self.s_total = 0.0
        self.dur_rec = 0.0
        self.steer_sign_auto = 1.0
        self._load_profile()

        # 状态
        self._lock = threading.Lock()
        self._imu_stamp = -1.0
        self._speed_stamp = -1.0
        self._wz_raw = 0.0
        self._v_raw = 0.0
        self._as = -1

        self._phase = ""
        self._phase_t0 = 0.0
        self._v_f = 0.0
        self._wz_f = 0.0
        self._bias = 0.0
        self._bias_sum = 0.0
        self._bias_n = 0
        self._s_live = 0.0
        self._yaw_int = 0.0      # 回放期间积分航向（仅日志）
        self._w_cmd_last = 0.0
        self._ierr = 0.0
        self._v_cmd_prev = 0.0
        self._t_stall = 0.0
        self._last_log = 0.0
        self._filt_init = False

        self._steer_sign = (float(self.steer_sign) if abs(float(self.steer_sign)) > 0.5
                            else self.steer_sign_auto)

        # 收发（执行接口统一走 drive_core）
        self.core = DriveCore("replay")
        self._pub_cmd = self.core._pub_cmd
        self._pub_brake = self.core._pub_brake
        self._pub_status = rospy.Publisher("~status", String, queue_size=1, latch=True)
        rospy.Subscriber(self.imu_topic, Imu, self._imu_cb, queue_size=20)
        rospy.Subscriber(self.speed_topic, Float32, self._speed_cb, queue_size=5)
        rospy.Subscriber(self.as_topic, Int8, self._as_cb, queue_size=5)

        rospy.loginfo("[replay] 剖面 %d 点 | 总里程 %.2f m | 录制时长 %.1f s | "
                      "steer_sign=%+.0f 转向模型=%s L=%.2f m max_can=%.0f°",
                      len(self.ss), self.s_total, self.dur_rec,
                      self._steer_sign, self.steer_model,
                      float(self.wheelbase), float(self.max_can_deg))

    # ------------------------------------------------------------------
    # 录制 -> 曲率/速度剖面
    # ------------------------------------------------------------------
    def _load_profile(self):
        rows = []
        try:
            fh = open(self.in_file, "r")
        except Exception as e:
            rospy.logerr("[replay] 打不开录制文件 %s: %s", self.in_file, e)
            raise SystemExit(2)
        with fh:
            for line in fh:
                line = line.strip()
                if not line or line.startswith("#"):
                    continue
                parts = line.split(",")
                if len(parts) < 6:
                    continue
                try:
                    t = float(parts[0])
                    wz = float(parts[1])
                    v = float(parts[2])
                    steer = float(parts[4])
                except Exception:
                    continue
                rows.append((t, wz, v, steer))
        if len(rows) < 20:
            rospy.logerr("[replay] 录制点太少 (%d)", len(rows))
            raise SystemExit(2)

        # 1) 自动裁掉开头静止段
        v_trim = float(self.v_trim)
        i0 = 0
        for i in range(len(rows)):
            if rows[i][2] > v_trim:
                i0 = i
                break
        pts = rows[i0:]
        if len(pts) < 20:
            rospy.logerr("[replay] 裁掉静止段后点太少")
            raise SystemExit(2)

        # 2) 积分里程 + 曲率
        s = 0.0
        s_list = []
        v_list = []
        k_list = []
        v_eps = 0.05
        k_max = 0.6          # 1/m（半径 >1.7 m 都允许，防噪点）
        for i in range(len(pts)):
            t, wz, v, _steer = pts[i]
            if i > 0:
                dt = t - pts[i - 1][0]
                if dt > 0.0:
                    s += 0.5 * (v + pts[i - 1][2]) * dt
            k = (wz / v) if v > v_eps else 0.0
            s_list.append(s)
            v_list.append(v)
            k_list.append(_clip(k, -k_max, k_max))
        self.dur_rec = pts[-1][0] - pts[0][0]

        # 3) 平滑
        v_list = _smooth(v_list, int(self.smooth_n))
        k_list = _smooth(k_list, int(self.smooth_n))

        # 4) 手动裁前后
        s0 = float(self.start_offset_s)
        s1 = s_list[-1] - float(self.end_offset_s)
        idx = [i for i in range(len(s_list)) if s0 <= s_list[i] <= s1]
        if len(idx) < 20:
            rospy.logerr("[replay] 手动裁剪后点太少")
            raise SystemExit(2)

        base = s_list[idx[0]]
        self.ss = [s_list[i] - base for i in idx]
        self.vv = [v_list[i] for i in idx]
        self.kk = [k_list[i] for i in idx]
        self.s_total = self.ss[-1]

        # 5) 符号推断：录制里 ω 与实测转角同号 => 正转角=正偏航
        dot = 0.0
        for t, wz, v, steer in pts:
            dot += wz * steer
        self.steer_sign_auto = 1.0 if dot >= 0.0 else -1.0

    def _interp(self, s_val):
        ss = self.ss
        if not ss:
            return 0.0, 0.0
        if s_val <= ss[0]:
            return self.vv[0], self.kk[0]
        if s_val >= ss[-1]:
            return self.vv[-1], self.kk[-1]
        i = bisect.bisect_left(ss, s_val)
        if i <= 0:
            return self.vv[0], self.kk[0]
        s0 = ss[i - 1]
        s1 = ss[i]
        if s1 <= s0:
            return self.vv[i], self.kk[i]
        a = (s_val - s0) / (s1 - s0)
        v = self.vv[i - 1] + a * (self.vv[i] - self.vv[i - 1])
        k = self.kk[i - 1] + a * (self.kk[i] - self.kk[i - 1])
        return v, k

    def _w_cmd_from_w_des(self, w_des, v_meas, v_cmd):
        """期望偏航角速度 -> vcu_bridge 要的 angular.z（含转向机反解）。

        车端链路：_d2s(v, ω) 把 ω 换成 atan(L·ω/v) 直接写 CAN B2-3，
                  而 CAN B2-3 被当【方向盘角 θ0】解释（CAN = θ0*100）。
        所以：κ=w_des/v_meas → θ1=atan(L·κ) → θ0=f⁻¹(θ1) → angular.z=(v_cmd/L)·tan(θ0)。
        """
        v_use = max(abs(float(v_meas)), 0.02)
        v_c = max(abs(float(v_cmd)), 0.02)
        kappa = float(w_des) / v_use
        theta1 = math.degrees(math.atan(float(self.wheelbase) * kappa))
        if self.steer_model == "linear":
            theta0 = (float(self.steer_linear_gain) * theta1
                      + float(self.steer_zero_deg))
        else:
            theta0 = theta0_from_theta1(theta1)
        theta0 += float(self.steer_zero_trim_deg)
        theta0 = _clip(theta0, -float(self.max_can_deg), float(self.max_can_deg))
        w_cmd = (v_c / float(self.wheelbase)) * math.tan(math.radians(theta0))
        return _clip(w_cmd, -5.0, 5.0)

    # ------------------------------------------------------------------
    # 回调 / 输出
    # ------------------------------------------------------------------
    def _imu_cb(self, msg):
        with self._lock:
            self._wz_raw = float(msg.angular_velocity.z)
            self._imu_stamp = rospy.get_time()

    def _speed_cb(self, msg):
        rpm = float(msg.data)
        if self.rpm_signed and rpm > 127.0:
            rpm -= 256.0
        v = rpm * float(self.rpm_sign) * self.rpm_scale
        with self._lock:
            self._v_raw = v
            self._speed_stamp = rospy.get_time()

    def _as_cb(self, msg):
        with self._lock:
            self._as = int(msg.data)

    def _publish(self, v, w, brake):
        """v=目标速度 m/s；w=目标偏航角速度 rad/s；brake 仅"任务正常结束"才给 1。"""
        self.core.v_meas = abs(float(self._v_f))
        self.core.steer_sign = float(self._steer_sign)
        self.core.publish(float(v), float(w), brake)
        self._w_cmd_last = float(w)

    def _publish_stop_brake(self, hold_s):
        n = max(1, int(float(hold_s) * self.rate_hz))
        r = rospy.Rate(self.rate_hz)
        for _ in range(n):
            if rospy.is_shutdown():
                break
            self._publish(0.0, 0.0, 1)
            r.sleep()

    def _status(self, text):
        self._pub_status.publish(String(data=str(text)))
        rospy.loginfo("[replay] phase -> %s", text)

    def _goto(self, phase):
        self._phase = phase
        self._phase_t0 = rospy.get_time()
        self._status(phase)

    # ------------------------------------------------------------------
    # 前置检查 / dry_run
    # ------------------------------------------------------------------
    def _wait_inputs(self):
        t0 = rospy.get_time()
        while not rospy.is_shutdown():
            now = rospy.get_time()
            with self._lock:
                imu_ok = self._imu_stamp >= 0 and (now - self._imu_stamp) < 1.0
                spd_ok = self._speed_stamp >= 0 and (now - self._speed_stamp) < 2.0
            if imu_ok and spd_ok:
                return True
            if (now - t0) > float(self.input_timeout):
                rospy.logerr("[replay] 等输入超时：IMU=%s 速度=%s（查 %s / %s）",
                             imu_ok, spd_ok, self.imu_topic, self.speed_topic)
                return False
            rospy.sleep(0.1)
        return False

    def _wait_as(self):
        if not self.require_as:
            rospy.logwarn("[replay] ~require_as=false（台架模式）：不检查 AS_State")
            return True
        t0 = rospy.get_time()
        while not rospy.is_shutdown():
            with self._lock:
                st = self._as
            if st == int(self.as_driving):
                return True
            if (rospy.get_time() - t0) > float(self.as_wait):
                rospy.logerr("[replay] AS_State=%d（!=%d）超时：门控关着，控制帧不会发出去",
                             st, int(self.as_driving))
                return False
            rospy.sleep(0.1)
        return False

    def _log_plan(self):
        v_min = min(self.vv) if self.vv else 0.0
        v_max = max(self.vv) if self.vv else 0.0
        k_max = max(abs(k) for k in self.kk) if self.kk else 0.0
        r_min = (1.0 / k_max) if k_max > 1e-6 else 0.0
        scale = max(1e-3, float(self.speed_scale))
        # 累计转角（录制段）
        yaw = 0.0
        for i in range(1, len(self.ss)):
            ds = self.ss[i] - self.ss[i - 1]
            yaw += 0.5 * (self.kk[i] + self.kk[i - 1]) * ds
        rospy.loginfo("[replay] ===== 剖面（dry_run）=====")
        rospy.loginfo("[replay] 文件 %s", self.in_file)
        if bool(self.use_rec_v):
            v_cmd = scale * max(v_max, 1e-3)
        else:
            v_cmd = float(self.speed)
        rospy.loginfo("[replay] 总里程 %.2f m | 录制时长 %.1f s | 回放速度 %.2f m/s"
                      "（use_rec_v=%s scale=%.2f）| 预计 %.0f s",
                      self.s_total, self.dur_rec, max(1e-3, v_cmd),
                      bool(self.use_rec_v), scale,
                      self.s_total / max(1e-3, v_cmd))
        rospy.loginfo("[replay] 录制车速 %.2f..%.2f m/s | 回放车速 %.2f..%.2f m/s",
                      v_min, v_max, v_min * scale, v_max * scale)
        rospy.loginfo("[replay] |κ|max=%.4f 1/m（最小半径 %.2f m；规则八字约 0.1096 / 9.13 m）",
                      k_max, r_min)
        rospy.loginfo("[replay] 录制段累计转角 %.0f°（规则八字应约 1440°） 净航向 %.0f°",
                      math.degrees(yaw), math.degrees(0.0))
        rospy.loginfo("[replay] 符号：steer_sign=%+.0f（录制推断；0 参=自动） "
                      "drive_sign=%+.0f rpm_sign=%+.0f rpm_scale=%.6f",
                      self._steer_sign, float(self.drive_sign),
                      float(self.rpm_sign), self.rpm_scale)
        # 转向机几何自检：录制曲率峰值对应的轮角/方向盘角
        if k_max > 1e-6:
            th1 = math.degrees(math.atan(float(self.wheelbase) * k_max))
            if self.steer_model == "linear":
                th0 = float(self.steer_linear_gain) * th1 + float(self.steer_zero_deg)
            else:
                th0 = theta0_from_theta1(th1)
            th0 += float(self.steer_zero_trim_deg)
            rospy.loginfo("[replay] 转向模型=%s：|κ|max 对应轮角 θ1=%.2f° -> "
                          "方向盘角 θ0=%.2f°（CAN≈%d）；直行零位 θ0=%.2f°（CAN≈%d）",
                          self.steer_model, th1, th0, int(round(th0 * 100.0)),
                          (theta0_from_theta1(0.0) if self.steer_model != "linear"
                           else float(self.steer_zero_deg)) + float(self.steer_zero_trim_deg),
                          int(round(((theta0_from_theta1(0.0)
                                      if self.steer_model != "linear"
                                      else float(self.steer_zero_deg))
                                     + float(self.steer_zero_trim_deg)) * 100.0)))
        rospy.sleep(1.0)
        with self._lock:
            as_st = self._as
            imu_age = (rospy.get_time() - self._imu_stamp) if self._imu_stamp >= 0 else -1.0
            spd_age = (rospy.get_time() - self._speed_stamp) if self._speed_stamp >= 0 else -1.0
        rospy.loginfo("[replay] 输入：IMU 最近 %.2f s；速度 %.2f s；AS_State=%d",
                      imu_age, spd_age, as_st)
        rospy.loginfo("[replay] 订阅者：/cmd_vel=%d /cmd_torque=%d /cmd_steer=%d /cmd_brake=%d",
                      self._pub_cmd.get_num_connections(),
                      self.core._pub_torque.get_num_connections(),
                      self.core._pub_steer.get_num_connections(),
                      self._pub_brake.get_num_connections())
        if self._pub_brake.get_num_connections() <= 0:
            rospy.logwarn("[replay] /cmd_brake 无订阅者：制动请求不会生效")
        if bool(self.core.use_new_iface) and self.core._pub_torque.get_num_connections() <= 0:
            rospy.logwarn("[replay] /cmd_torque 无订阅者：车上 vcu_bridge 还不是带"
                          " /cmd_torque+/cmd_steer 的补丁版")
        rospy.loginfo("[replay] 执行接口=%s；转矩 kick=%.0f max=%.0f ff=%.0f+%.1f·v",
                      "torque+steer" if bool(self.core.use_new_iface) else "legacy /cmd_vel",
                      float(self.core.torque_kick), float(self.core.torque_max_cmd),
                      float(self.core.ff_bias), float(self.core.ff_slope))
        if self.require_as and as_st != int(self.as_driving):
            rospy.logwarn("[replay] 当前 AS_State=%d != %d：真跑会被门控挡住", as_st,
                          int(self.as_driving))

    # ------------------------------------------------------------------
    # 主流程
    # ------------------------------------------------------------------
    def run(self):
        if not self._wait_inputs():
            return 1
        if self.dry_run:
            self._log_plan()
            return 0
        if not self._wait_as():
            return 1

        if float(self.bench_stop_after) > 0.0:
            rospy.logwarn("[replay] 台架模式：里程到 %.1f m 就停", float(self.bench_stop_after))

        tmo = float(self.timeout)
        if tmo <= 0.0:
            tmo = float(self.dur_rec) / max(1e-3, float(self.speed_scale)) * 2.0 + 300.0
        self._timeout = tmo

        self._goto(self.P_SETTLE)
        t_start = rospy.get_time()
        last = t_start
        rate = rospy.Rate(self.rate_hz)

        while not rospy.is_shutdown():
            now = rospy.get_time()
            dt = _clip(now - last, 0.005, 0.2)
            last = now
            rc = self._step(now, dt, t_start)
            if rc is not None:
                return rc
            rate.sleep()

        rospy.logwarn("[replay] 收到 shutdown，断油门（不刹车）后退出（rc=1）")
        self.core.stop_no_brake()
        return 1

    def _step(self, now, dt, t_start):
        with self._lock:
            wz_raw = self._wz_raw
            v_raw = self._v_raw
            imu_age = (now - self._imu_stamp) if self._imu_stamp >= 0 else 1e9
            spd_age = (now - self._speed_stamp) if self._speed_stamp >= 0 else 1e9
            as_st = self._as

        if imu_age > float(self.imu_timeout):
            return self._abort("IMU 断流 %.2f s" % imu_age)
        if spd_age > float(self.speed_timeout):
            return self._abort("速度话题断流 %.2f s" % spd_age)
        if self.require_as and as_st != int(self.as_driving):
            return self._abort("AS_State=%d != %d" % (as_st, int(self.as_driving)))
        if (now - t_start) > self._timeout:
            return self._abort("总时长超时 %.0f s" % self._timeout)

        if not self._filt_init:
            self._wz_f = wz_raw
            self._v_f = v_raw
            self._filt_init = True
        else:
            self._wz_f += float(self.filt_w) * (wz_raw - self._wz_f)
            self._v_f += float(self.filt_v) * (v_raw - self._v_f)

        if abs(self._v_f) > float(self.max_speed_meas):
            return self._abort("实测速度 %.2f m/s 超上限" % self._v_f)

        self._yaw_int += (self._wz_f - self._bias) * dt
        self._s_live += max(0.0, self._v_f) * dt
        self._log_status(now)

        ph = self._phase
        if ph == self.P_SETTLE:
            return self._step_settle(now, wz_raw)
        if ph == self.P_RUN:
            return self._step_run(now, dt)
        if ph == self.P_STOP:
            return self._step_stop(now, dt)
        return self._abort("未知阶段 %s" % ph)

    # ------------------------------------------------------------------
    def _step_settle(self, now, wz_raw):
        self._publish(0.0, 0.0, 0)
        self._bias_sum += wz_raw
        self._bias_n += 1
        if (now - self._phase_t0) >= float(self.bias_time):
            if self._bias_n > 0:
                self._bias = self._bias_sum / float(self._bias_n)
            self._s_live = 0.0
            self._yaw_int = 0.0
            self._ierr = 0.0
            self._v_cmd_prev = 0.0
            rospy.loginfo("[replay] 陀螺零偏 %+.5f rad/s（%d 样本）",
                          self._bias, self._bias_n)
            self._goto(self.P_RUN)
        return None

    def _step_run(self, now, dt):
        s = self._s_live
        # 台架：只走一小段就停
        if float(self.bench_stop_after) > 0.0 and s >= float(self.bench_stop_after):
            rospy.loginfo("[replay] 台架里程 %.2f m 到达，进 STOP", s)
            self._goto(self.P_STOP)
            return None
        if s >= self.s_total:
            rospy.loginfo("[replay] 里程 %.2f m 走完剖面，进 STOP", s)
            self._goto(self.P_STOP)
            return None
        if s > (self.s_total + float(self.overshoot_abort)):
            return self._abort("里程 %.2f m 超过剖面 %.2f m" % (s, self.s_total))

        v_rec, k_rec = self._interp(s)
        if bool(self.use_rec_v):
            v_tgt = float(self.speed_scale) * v_rec
        else:
            v_tgt = float(self.speed)      # 推荐：常量速度，只照抄 κ(s) 走线
        if v_tgt < float(self.v_floor):
            v_tgt = float(self.v_floor)
        w_tgt = max(0.0, self._v_f) * k_rec          # 期望偏航角速度 = v × κ(s)

        # 偏航角速度：前馈 + P + I（转矩环/转向反解都在 drive_core 里）
        err = w_tgt - (self._wz_f - self._bias)
        self._ierr += float(self.k_yaw_i) * err * dt
        self._ierr = _clip(self._ierr, -0.3, 0.3)
        w_des = w_tgt + float(self.k_yaw) * err + self._ierr
        self._publish(v_tgt, w_des, 0)

        # 卡死检测：目标速度 > 阈值但实测不动（查门控/接口是否生效/转矩符号）
        if v_tgt > 0.15 and abs(self._v_f) < 0.02:
            if self._t_stall <= 0.0:
                self._t_stall = now
            elif (now - self._t_stall) > float(self.stall_time):
                return self._abort("目标 v=%.2f 但实测不动 %.1f s（查门控/接口/符号）"
                                   % (v_tgt, float(self.stall_time)))
        else:
            self._t_stall = 0.0
        return None

    def _step_stop(self, now, dt):
        el = now - self._phase_t0
        # 不能主动减速：目标速度直接给 0（转矩环断油门滑行），按刹车时序收尾
        brake = 1 if el >= float(self.brake_delay) else 0
        self._publish(0.0, 0.0, brake)
        if brake and el >= (float(self.brake_delay) + float(self.brake_hold)):
            rospy.loginfo("[replay] 停车完成（制动 %.1f s），退出码 0", float(self.brake_hold))
            self._publish(0.0, 0.0, 1)
            return 0
        return None

    def _log_status(self, now):
        if (now - self._last_log) < float(self.log_period):
            return
        self._last_log = now
        v_rec, k_rec = self._interp(self._s_live)
        if abs(k_rec) > 1e-6:
            r_txt = "%.1f m" % (1.0 / abs(k_rec))
        else:
            r_txt = "inf"
        rospy.loginfo("[replay] %-6s | s=%.2f/%.1f m | v=%.2f | T=%.0f θ0=%+.1f° | "
                      "κ=%+.4f /1m R=%s | w_cmd=%+.3f w_meas=%+.3f | yaw=%+.0f°",
                      self._phase, self._s_live, self.s_total, self._v_f,
                      float(self.core.torque_last), float(self.core.theta0_last),
                      k_rec, r_txt, self._w_cmd_last, self._wz_f - self._bias,
                      math.degrees(self._yaw_int))

    def _abort(self, why):
        rospy.logerr("[replay] ABORT: %s —— 只断油门（失败不刹车，按设计规则），rc=1", why)
        self.core.stop_no_brake()
        return 1


def main():
    try:
        node = TeachReplay()
    except rospy.ROSInterruptException:
        return 1
    except SystemExit as e:
        return int(e.code) if e.code else 1
    rc = node.run()
    rospy.loginfo("[replay] exit rc=%d", rc)
    return rc


if __name__ == "__main__":
    sys.exit(main())
