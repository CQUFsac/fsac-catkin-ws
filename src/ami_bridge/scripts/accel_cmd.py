#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""accel_cmd.py — 直线加速（任务 1）的"直发执行层"（2026-11-11）

车端实测语义（本文件按此实现）：
  * 0x1800105 **B0-1 = 转矩**：任务侧代码值 T × 100 进 S16；
    台架约 30 才转、地面约 150 才动；任务侧上限 327.67（CAN 32767）。
  * 0x1800105 **B2-3 = 方向盘角 θ0（度）**：CAN = θ0 × 100；
    实际同侧车轮角 θ1 = f(θ0)（转向机设计公式，见 mem:steering_geometry）。
  * 0x1800105 **B4-5 = 常规制动请求**（非 EBS）：只由 task_manager 收尾流程发。

本节点只在任务 1 由 task_manager 启动，行为：
  * active_task == 1 且 /cmd_vel 新鲜：
      - 转矩：恒定 ~torque（默认 327，不闭环、不 ramp）；
      - 转向：按 /cmd_vel.angular.z 的符号给【固定车轮角 ±~steer_wheel_deg】
        （默认 2°），经转向机公式反解成 θ0；|ω| < ~deadband_rad 视为直行（θ0=0）。
  * 订阅 /cmd_brake：刹车请求期间发 T=0 / θ0=0（不与刹车抢转矩）。
  * active_task != 1 或 /cmd_vel 超时：只发 T=0 / θ0=0（**不刹车**；刹车由
    task_manager 收尾流程发）。

参数全部私有（rosparam 或命令行 `_xxx:=value`）。py2.7 / py3 兼容；纯 LF。
"""

import math

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32, Int8, String


# ---- 转向机设计公式（与 mem:steering_geometry 一致）----
def theta1_from_theta0(th0_deg):
    """方向盘角 θ0(度) -> 同侧车轮角 θ1(度)。"""
    a = 335.0 + 0.3625 * float(th0_deg)
    val = (a * a - 103725.0) / (120.0 * math.sqrt(a * a + 4900.0))
    val = max(-1.0, min(1.0, val))
    return math.degrees(math.atan(a / 70.0) - math.acos(val))


def theta0_from_theta1(th1_deg, lo=-190.51, hi=148.27, iters=60):
    """车轮角 θ1(度) -> 方向盘角 θ0(度)，二分反解（严格单调）。"""
    t = max(theta1_from_theta0(lo), min(theta1_from_theta0(hi), float(th1_deg)))
    for _ in range(int(iters)):
        mid = 0.5 * (lo + hi)
        if theta1_from_theta0(mid) < t:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def _bool_param(name, default):
    """rosparam 可能是字符串 "false"，bool("false") 会变 True —— 显式解。"""
    v = rospy.get_param(name, default)
    if isinstance(v, ("".__class__, u"".__class__)):
        return v.strip().lower() not in ("0", "false", "no", "off", "")
    return bool(v)


class AccelCmd(object):
    def __init__(self):
        rospy.init_node("accel_cmd", log_level=rospy.INFO)

        # ---- 输出（全部可调）----
        # 默认 327（地面用）；台架调试可由 task_manager 传 _torque:=50 覆盖
        self.torque = float(rospy.get_param("~torque", 327.0))
        self.torque = max(0.0, min(327.67, self.torque))
        self.steer_wheel_deg = abs(float(rospy.get_param("~steer_wheel_deg", 2.0)))
        self.steer_wheel_deg = min(30.0, self.steer_wheel_deg)
        self.steer_sign = float(rospy.get_param("~steer_sign", 1.0))
        self.deadband_rad = abs(float(rospy.get_param("~deadband_rad", 0.005)))
        self.hyst_ratio = max(0.0, float(rospy.get_param("~hysteresis_ratio", 0.5)))
        self.yolo_timeout = float(rospy.get_param("~yolo_timeout", 0.3))
        self.publish_rate = max(1.0, float(rospy.get_param("~publish_rate", 50.0)))

        # ---- 防 orphan 自保（2026-11-11）----
        # vcu_bridge 的 /skidpad/cmd_* 是"新鲜就接管"（0.5 s 超时、不区分发布者）。
        # 如果 task_manager 被 kill（或它没能清掉子进程），本节点会变成 orphan 继续
        # 发命令。这里用 task_manager 的 1 Hz ~status 心跳判活：超时 → 发一次 0 后
        # 自己退出，把干扰限制在 ~2.5 s 内。0 = 关闭该保护（纯手动调试时用）。
        self.tm_status_topic = rospy.get_param(
            "~tm_status_topic", "/task_manager/status")
        self.tm_hb_timeout = float(rospy.get_param("~tm_heartbeat_timeout", 2.5))
        self._tm_seen = False
        self._tm_stamp = 0.0

        # ---- 话题 ----
        self.active_task_topic = rospy.get_param(
            "~active_task_topic", "/task_manager/active_task")
        self.cmd_vel_topic = rospy.get_param("~cmd_vel_topic", "/cmd_vel")
        self.torque_topic = rospy.get_param(
            "~torque_topic", "/skidpad/cmd_torque")
        self.steer_topic = rospy.get_param(
            "~steer_topic", "/skidpad/cmd_steer")
        self.brake_topic = rospy.get_param("~brake_topic", "/cmd_brake")

        # ---- 转向模型 ----
        # 2026-11-12 台架实测（使用者）：CAN 转角 B2-3 正值 = 方向盘向右，负值 = 向左。
        # 即：右转 → θ0 > 0；左转 → θ0 < 0。
        # yolo 的 /cmd_vel.angular.z 按 REP-103：ω > 0 = 左，ω < 0 = 右。
        # 故映射：ω>0 → th0_left（负值）；ω<0 → th0_right（正值）。
        self.steer_model = str(
            rospy.get_param("~steer_model", "design")).strip().lower()
        self.steer_linear_gain = float(
            rospy.get_param("~steer_linear_gain", 2.885))
        self.steer_zero_deg = float(
            rospy.get_param("~steer_zero_deg", -0.4118))
        self.max_can_deg = float(rospy.get_param("~max_can_deg", 0.0))
        if self.max_can_deg <= 0.0:
            self.max_can_deg = float(
                rospy.get_param("/vcu_bridge/max_steer_angle", 75.0))
        self.max_can_deg = max(5.0, self.max_can_deg)

        th1 = abs(float(self.steer_wheel_deg))
        if self.steer_model == "linear":
            th0_right = self.steer_linear_gain * th1 + self.steer_zero_deg
            th0_left = -self.steer_linear_gain * th1 + self.steer_zero_deg
        else:
            th0_right = theta0_from_theta1(th1)     # θ1>0 = 右
            th0_left = theta0_from_theta1(-th1)     # θ1<0 = 左
        # 安全夹钳（vcu_bridge 那边还会再夹一次 ±max_steer_angle）
        self.th0_right = max(-self.max_can_deg, min(self.max_can_deg, th0_right))
        self.th0_left = max(-self.max_can_deg, min(self.max_can_deg, th0_left))

        # ---- 运行状态 ----
        self._task = 0                 # 当前任务号（1 = 直线加速）
        self._cmd = None               # 最新 /cmd_vel
        self._cmd_stamp = 0.0          # 秒
        self._brake = 0                # 1 = 收尾刹车进行中
        self._steer_state = 0          # -1 右 / 0 直行 / +1 左（带滞回）
        self._last_mode = None         # 仅用于日志去重

        # ---- 发布/订阅 ----
        self._pub_torque = rospy.Publisher(
            self.torque_topic, Float32, queue_size=1)
        self._pub_steer = rospy.Publisher(
            self.steer_topic, Float32, queue_size=1)
        rospy.Subscriber(self.active_task_topic, Int8,
                         self._on_task, queue_size=2)
        rospy.Subscriber(self.cmd_vel_topic, Twist,
                         self._on_cmd, queue_size=1)
        rospy.Subscriber(self.brake_topic, Int8,
                         self._on_brake, queue_size=2)
        # task_manager 1 Hz 心跳（防 orphan 自保，见文件头）
        rospy.Subscriber(self.tm_status_topic, String,
                         self._on_tm_status, queue_size=2)
        rospy.on_shutdown(self._shutdown)

        self._timer = rospy.Timer(
            rospy.Duration(1.0 / self.publish_rate), self._tick)

        rospy.loginfo(
            "[accel] T=%.1f (CAN=%d) | 车轮角±%.2f° -> θ0 右%+.3f°/左%+.3f° "
            "| deadband=%.4f hyst=%.2f | yolo_timeout=%.2fs | %.0fHz",
            float(self.torque), int(round(self.torque * 100.0)),
            float(self.steer_wheel_deg), float(self.th0_right),
            float(self.th0_left), float(self.deadband_rad),
            float(self.hyst_ratio), float(self.yolo_timeout),
            float(self.publish_rate))

    # ------------------------------------------------------------------
    # 回调
    # ------------------------------------------------------------------
    def _on_task(self, msg):
        try:
            self._task = int(msg.data)
        except Exception:
            self._task = 0

    def _on_cmd(self, msg):
        self._cmd = msg
        self._cmd_stamp = rospy.Time.now().to_sec()

    def _on_brake(self, msg):
        try:
            self._brake = 1 if int(msg.data) else 0
        except Exception:
            self._brake = 0

    def _on_tm_status(self, _msg):
        self._tm_seen = True
        self._tm_stamp = rospy.Time.now().to_sec()

    def _shutdown(self):
        # 退出前归零，避免残留转矩/转角（vcu 0.5 s 后也会回退归零）
        try:
            self._pub_torque.publish(Float32(data=0.0))
            self._pub_steer.publish(Float32(data=0.0))
        except Exception:
            pass

    # ------------------------------------------------------------------
    # 主循环（50 Hz）
    # ------------------------------------------------------------------
    def _tick(self, _event=None):
        now = rospy.Time.now().to_sec()
        # ---- 防 orphan：task_manager 心跳丢失 → 归零并退出 ----
        if self._tm_seen and self.tm_hb_timeout > 0.0:
            if (now - self._tm_stamp) > self.tm_hb_timeout:
                self._pub_torque.publish(Float32(data=0.0))
                self._pub_steer.publish(Float32(data=0.0))
                rospy.logerr(
                    "[accel] task_manager 心跳丢失 >%.1fs —— 归零并退出（防 orphan 接管）",
                    self.tm_hb_timeout)
                rospy.signal_shutdown("task_manager heartbeat lost")
                return
        fresh = (self._cmd is not None and self.yolo_timeout > 0.0 and
                 (now - self._cmd_stamp) <= self.yolo_timeout)
        active = (self._task == 1)

        if (not active) or (not fresh) or self._brake:
            # 非任务 1 / yolo 断流 / 收尾刹车中：只归零，不刹车
            tq = 0.0
            th0 = 0.0
            self._steer_state = 0
            mode = "idle" if not active else ("brake" if self._brake else "yolo_lost")
        else:
            tq = float(self.torque)
            w = 0.0
            if self._cmd is not None:
                w = float(self._cmd.angular.z)
            d_on = float(self.deadband_rad)
            d_off = d_on * (float(self.hyst_ratio) if self.hyst_ratio > 0.0 else 1.0)
            # 死区 + 滞回：
            #   |ω| >= d_on        -> 直接跟随方向（含反向，不做滞回，否则永远转不回来）
            #   d_off <= |ω| < d_on -> 保持上一次状态（滞回，防在门槛附近抖）
            #   |ω| < d_off        -> 回直行
            if abs(w) >= d_on:
                self._steer_state = 1 if w > 0.0 else -1
            elif self._steer_state != 0 and abs(w) < d_off:
                self._steer_state = 0
            if self._steer_state > 0:            # ω>0 = 左 → θ0 应为负
                th0 = float(self.th0_left) * float(self.steer_sign)
            elif self._steer_state < 0:          # ω<0 = 右 → θ0 应为正
                th0 = float(self.th0_right) * float(self.steer_sign)
            else:
                th0 = 0.0
            mode = "drive"

        self._pub_torque.publish(Float32(data=float(tq)))
        self._pub_steer.publish(Float32(data=float(th0)))

        if mode != self._last_mode:
            self._last_mode = mode
            if mode == "drive":
                rospy.loginfo("[accel] drive: T=%.1f steer=%s θ0=%.2f°",
                              tq, self._steer_state, th0)
            else:
                rospy.logwarn("[accel] %s: T=0 θ0=0", mode)


if __name__ == "__main__":
    try:
        AccelCmd()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
