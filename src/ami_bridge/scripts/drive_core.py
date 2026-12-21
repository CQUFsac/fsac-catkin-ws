#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""drive_core.py — 八字任务脚本共用的"执行接口层"（2026-11-11）

车端实测语义（本文件按此实现，不再假设 /cmd_vel 是 m/s）：
  * `0x1800105` **B0-1 = 转矩**：任务侧 `linear.x` 的数值就是转矩值
      - 台架（轮子悬空）约 30 才转；地面约 150 才动；任务侧上限 327.67
        （现行 `/cmd_vel` 编码是 linear.x × 100 再进 S16，S16 上限 32767）。
  * `0x1800105` **B2-3 = 方向盘角 θ0（度）**，CAN = θ0 × 100；
    实际同侧车轮角 θ1 = f(θ0)（设计公式，见 mem:steering_geometry）。
  * **不能主动减速**：只能 T=0 滑行（阻力较大）；刹车只用于"任务正常结束"。

提供两套输出接口（`use_new_iface`）：
  * True ：`/cmd_torque`(Float32, linear.x 语义转矩) + `/cmd_steer`(Float32, θ0 度)
           + `/cmd_brake`(Int8)      —— 需要车端 vcu_bridge 补丁（透传这两个话题）
  * False：旧的 `/cmd_vel`（速度 m/s + 偏航角速度，经 vcu_bridge._d2s 换算）

统一控制律（新接口）：
  v_tgt<=0                        -> T = 0（滑行）
  未起步(v<v_move) 且 v_tgt>0.05    -> T = torque_kick（先把车踹动）
  v > v_tgt + v_overspeed         -> T = 0（只能滑行等它掉速）
  否则                            -> T = ff_bias + ff_slope*v_tgt
                                        + kp*(v_tgt-v) + ∫(ki*(v_tgt-v))
                                   夹在 [0, torque_max_cmd]，积分限幅/防饱和

参数全部走 ROS 私参（`_xxx:=value`），标定后只改参数不改代码。

py2.7 / py3 兼容；纯 LF。
"""

from __future__ import print_function

import math

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32, Int8


# ---- 转向机设计公式（与 mem:steering_geometry 一致）----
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


def _clip(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


DEFAULTS = {
    # --- 接口选择 ---
    "use_new_iface": True,      # True=/cmd_torque+/cmd_steer；False=旧 /cmd_vel
    "cmd_topic": "/cmd_vel",
    "torque_topic": "/skidpad/cmd_torque",   # 带命名空间，避免与其他任务话题撞车
    "steer_cmd_topic": "/skidpad/cmd_steer",
    "brake_topic": "/cmd_brake",
    "drive_sign": 1.0,          # 旧接口：线性正 = 前进？（本车不用转矩符号）
    # ★ 2026-11-12 实测：θ0 正 = 右转、负 = 左转（ROS yaw 正=左）⇒ 默认 -1 翻转
    "steer_sign": -1.0,
    # --- 转矩闭环（新接口；单位=linear.x 转矩值）---
    "torque_kick": 180.0,       # 起步转矩（地面实测 ~150 才动）
    "torque_max_cmd": 300.0,    # 任务侧上限（< 327.67，留编码余量）
    "ff_bias": 180.0,           # 前馈截距（占位；标定后改）
    "ff_slope": 0.0,            # 前馈斜率 转矩/(m/s)（占位；标定后改）
    "kp_torque": 200.0,         # 速度误差 -> 转矩
    "ki_torque": 60.0,          # 积分
    "v_move": 0.03,             # m/s 判"已起步"（超过它就交给 PI）
    "v_overspeed": 0.25,        # m/s 超目标这么多就断油门滑行
    # --- 转向（转向机几何）---
    "steer_model": "design",    # design=f⁻¹(θ1)；linear=θ0=gain*θ1+zero
    "steer_linear_gain": 2.885,
    "steer_zero_deg": -0.4118,
    "steer_zero_trim_deg": 0.0,
    "wheelbase": 0.0,           # 0=读 /vcu_bridge/wheelbase
    "max_can_deg": 0.0,         # 0=读 /vcu_bridge/max_steer_angle
    # --- 转向符号探测（新接口）---
    "probe_theta0_deg": 12.0,   # 探测时直接发的方向盘角（+12° -> 轮角约 5°）
    # --- 旧接口速度环（仅 use_new_iface=False 用）---
    "k_speed": 0.8,
    # --- 安全 ---
    "cmd_timeout": 0.5,
}


class DriveCore(object):
    def __init__(self, prefix="drive"):
        self.prefix = prefix
        for k, v in DEFAULTS.items():
            val = rospy.get_param("~" + k, v)
            if isinstance(v, bool) and isinstance(val, ("".__class__, u"".__class__)):
                val = val.strip().lower() in ("1", "true", "yes", "on")
            setattr(self, k, val)

        # 车辆参数：0 = 从 vcu_bridge 全局参数读，保证与它夹钳一致
        if float(self.wheelbase) <= 0.0:
            self.wheelbase = float(rospy.get_param("/vcu_bridge/wheelbase", 1.55))
        self.wheelbase = max(0.2, float(self.wheelbase))
        if float(self.max_can_deg) <= 0.0:
            self.max_can_deg = float(rospy.get_param("/vcu_bridge/max_steer_angle", 75.0))
        self.max_can_deg = max(5.0, float(self.max_can_deg))
        self.steer_model = str(self.steer_model).strip().lower()

        # 运行状态
        self.v_meas = 0.0       # 脚本每拍写入（m/s）
        self._t_int = 0.0
        self._moving = False
        self._last_t = 0.0
        self.torque_last = 0.0
        self.theta0_last = 0.0
        self.steer_sign = float(self.steer_sign)

        # 发布者
        self._pub_cmd = rospy.Publisher(self.cmd_topic, Twist, queue_size=1)
        self._pub_torque = rospy.Publisher(self.torque_topic, Float32, queue_size=1)
        self._pub_steer = rospy.Publisher(self.steer_cmd_topic, Float32, queue_size=1)
        self._pub_brake = rospy.Publisher(self.brake_topic, Int8, queue_size=2)

        rospy.loginfo("[%s] 接口=%s | 转矩 kick=%.0f max=%.0f ff=%.0f+%.1f*v "
                      "kp=%.0f ki=%.0f | 转向模型=%s L=%.2f m max_can=%.0f°",
                      self.prefix,
                      "torque+steer" if bool(self.use_new_iface) else "legacy /cmd_vel",
                      float(self.torque_kick), float(self.torque_max_cmd),
                      float(self.ff_bias), float(self.ff_slope),
                      float(self.kp_torque), float(self.ki_torque),
                      self.steer_model, float(self.wheelbase), float(self.max_can_deg))

    # ------------------------------------------------------------------
    # 转向：期望偏航角速度 -> 方向盘角 θ0（度）
    # ------------------------------------------------------------------
    def theta0_from_w(self, w_des, v_use=None):
        v = max(abs(float(self.v_meas if v_use is None else v_use)), 0.02)
        if v < 0.05:
            # 停车/极低速时不打方向（vcu_bridge._d2s 也有同样的死区；否则
            # κ=w/0.02 会被放大，停着不动也会把方向盘打出去）
            return 0.0
        kappa = float(w_des) / v
        th1 = math.degrees(math.atan(float(self.wheelbase) * kappa))
        if self.steer_model == "linear":
            th0 = float(self.steer_linear_gain) * th1 + float(self.steer_zero_deg)
        else:
            th0 = theta0_from_theta1(th1)
        th0 += float(self.steer_zero_trim_deg)
        return _clip(th0, -float(self.max_can_deg), float(self.max_can_deg))

    # ------------------------------------------------------------------
    # 转矩闭环：目标速度 -> 转矩命令（linear.x 语义）
    # ------------------------------------------------------------------
    def torque_cmd(self, v_tgt, dt):
        v_tgt = float(v_tgt)
        v = abs(float(self.v_meas))
        dt = _clip(float(dt), 0.005, 0.2)
        if v_tgt <= 1e-3:
            self._moving = False
            self.torque_last = 0.0
            return 0.0

        # ① 起步：还没动 -> 先给 kick 把车踹动（地面 ~150 才动）
        if (not self._moving) and v < float(self.v_move):
            self._moving = True
            self._t_int = max(self._t_int, float(self.torque_kick) * 0.5)
            self.torque_last = _clip(float(self.torque_kick), 0.0,
                                     float(self.torque_max_cmd))
            return self.torque_last

        # ② 超速：车不能主动减速，只能断油门滑行
        if v > v_tgt + float(self.v_overspeed):
            self._t_int = max(0.0, self._t_int - 300.0 * dt)
            self.torque_last = 0.0
            return 0.0

        # ③ 巡航：前馈 + PI
        err = v_tgt - v
        ff = float(self.ff_bias) + float(self.ff_slope) * max(0.0, v_tgt)
        self._t_int += float(self.ki_torque) * err * dt
        self._t_int = _clip(self._t_int, -100.0, 250.0)
        tq = ff + float(self.kp_torque) * err + self._t_int
        tq = _clip(tq, 0.0, float(self.torque_max_cmd))
        # 防积分饱和：顶到上限且还在加速，就把积分收回来
        if tq >= float(self.torque_max_cmd) and err > 0.0:
            self._t_int = max(-100.0, self._t_int - 50.0 * dt)
        self.torque_last = tq
        return tq

    # ------------------------------------------------------------------
    # 旧接口速度环（仅 use_new_iface=False）
    # ------------------------------------------------------------------
    def _legacy_speed(self, v_tgt):
        if v_tgt <= 1e-6:
            return 0.0
        err = float(v_tgt) - abs(float(self.v_meas))
        v = float(v_tgt) + float(self.k_speed) * err
        hi = max(float(v_tgt) * 1.5, float(v_tgt) + 0.05)
        return _clip(v, 0.0, hi)

    # ------------------------------------------------------------------
    # 对外发布
    # ------------------------------------------------------------------
    def _dt(self):
        now = rospy.get_time()
        dt = _clip(now - self._last_t, 0.005, 0.2) if self._last_t > 0.0 else 0.05
        self._last_t = now
        return dt

    def _publish_brake(self, brake):
        if brake is not None:
            self._pub_brake.publish(Int8(data=int(brake)))

    def publish(self, v_tgt, w_des, brake=0):
        """正常控制：v_tgt=目标速度(m/s)，w_des=目标偏航角速度(rad/s)。"""
        v_tgt = float(v_tgt)
        w_des = float(w_des)
        if bool(self.use_new_iface):
            dt = self._dt()
            tq = self.torque_cmd(v_tgt, dt)
            th0 = float(self.steer_sign) * self.theta0_from_w(w_des)
            self.theta0_last = th0
            self._pub_torque.publish(Float32(data=float(tq)))
            self._pub_steer.publish(Float32(data=float(th0)))
            self._publish_brake(brake)
            return tq, th0

        vc = self._legacy_speed(v_tgt)
        wc = self._legacy_w(w_des, vc)
        self._publish_twist(vc, wc, brake)
        return vc, wc

    def _legacy_w(self, w_des, v_cmd):
        """期望偏航角速度 -> 旧接口 angular.z（含转向机反解，让 _d2s 输出 θ0）。"""
        v_use = max(abs(float(self.v_meas)), 0.02)
        v_c = max(abs(float(v_cmd)), 0.02)
        th0 = self.theta0_from_w(w_des, v_use) * float(self.steer_sign)
        w = (v_c / float(self.wheelbase)) * math.tan(math.radians(th0))
        return _clip(w, -5.0, 5.0)

    def _publish_twist(self, v_cmd, w_cmd, brake):
        tw = Twist()
        tw.linear.x = float(self.drive_sign) * float(v_cmd)
        tw.angular.z = float(w_cmd)
        self._pub_cmd.publish(tw)
        self._publish_brake(brake)

    def publish_probe(self, v_tgt, theta0_deg=None):
        """转向符号探测（新接口）：固定发 +probe_theta0_deg 的 θ0（不乘 steer_sign）。"""
        if theta0_deg is None:
            theta0_deg = float(self.probe_theta0_deg)
        dt = self._dt()
        tq = self.torque_cmd(float(v_tgt), dt)
        th0 = _clip(float(theta0_deg), -float(self.max_can_deg), float(self.max_can_deg))
        self.theta0_last = th0
        self._pub_torque.publish(Float32(data=float(tq)))
        self._pub_steer.publish(Float32(data=float(th0)))
        self._publish_brake(0)
        return tq, th0

    def publish_legacy_raw(self, v_tgt, w_cmd):
        """转向符号探测（旧接口）：直接发 raw angular.z（不乘 steer_sign）。"""
        vc = self._legacy_speed(float(v_tgt))
        self._publish_twist(vc, float(w_cmd), 0)
        return vc, float(w_cmd)

    def stop_no_brake(self):
        """失败/被杀：按设计规则不刹车，只把转矩/转角清零。"""
        if bool(self.use_new_iface):
            self.torque_cmd(0.0, 0.05)
            self.theta0_last = 0.0
            self._pub_torque.publish(Float32(data=0.0))
            self._pub_steer.publish(Float32(data=0.0))
        else:
            self._publish_twist(0.0, 0.0, 0)
