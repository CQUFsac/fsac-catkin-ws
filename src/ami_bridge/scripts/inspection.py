#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""inspection.py — 车检：慢速旋转 + 正弦转向（默认 25 s 自动结束）。

★ 2026-11-21 改：车端 `0x1800105` 的 **B0-1 已是【转矩】语义**（2026-11-11 定稿，
  见 mem:skidpad），旧的 `/cmd_vel`（m/s 语义）在转矩语义下表达不出"慢速旋转"；
  而车端 vcu_bridge 已有直发接口（新鲜接管、超时回退 /cmd_vel）：
      /skidpad/cmd_torque  Float32  转矩（CAN 时 ×~cmd_torque_scale，默认 100）
      /skidpad/cmd_steer   Float32  **方向盘角 θ0（度）**（CAN=θ0×100，夹 ±max_steer_angle）
  ⇒ 默认走直发：转矩恒定 + 方向盘角做正弦。
  注意：CAN B2-3 本来就是【方向盘角】，所以正弦直接给 θ0，**不需要** _d2s 反解；
  旧版的 ω=(v/L)·tanδ 反解只适用于"B2-3 被当运动学轮角"的旧语义。

参数（每次任务重新 spawn ⇒ 改参数下一轮生效）：
  ~mode          direct | vel   （默认 direct；vel = 回退旧 /cmd_vel 台架凑合）
  ~duration      25.0 s
  ~sine_period   10.0 s         方向盘角正弦周期
  ~steer_deg     75.0           θ0 正弦振幅（度）≤ vcu_bridge ~max_steer_angle
  ~torque        40.0           直发转矩（台架抬车 ~30 起转；地面另标定）
  ~speed         50.0           仅 ~mode:=vel 用（旧语义的 linear.x）
  ~rate          50.0 Hz
"""
import math

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32, Int8


def main():
    rospy.init_node("inspection")

    mode = str(rospy.get_param("~mode", "direct")).lower()
    duration = float(rospy.get_param("~duration", 25.0))
    period = float(rospy.get_param("~sine_period", 10.0))
    steer_deg = float(rospy.get_param("~steer_deg", 75.0))
    torque = float(rospy.get_param("~torque", 40.0))
    rate = float(rospy.get_param("~rate", 50.0))

    if period <= 0.0:
        rospy.logerr("[insp] ~sine_period 必须 > 0")
        return 1
    if rate <= 0.0:
        rospy.logerr("[insp] ~rate 必须 > 0")
        return 1

    max_deg = float(rospy.get_param("/vcu_bridge/max_steer_angle", 75.0))
    if steer_deg > max_deg + 1e-6:
        rospy.logwarn("[insp] ~steer_deg=%.1f > vcu_bridge 上限 %.1f，线上会被夹顶",
                      steer_deg, max_deg)

    # ---------- 发布者 ----------
    pub_tq = rospy.Publisher("/skidpad/cmd_torque", Float32, queue_size=1)
    pub_st = rospy.Publisher("/skidpad/cmd_steer", Float32, queue_size=1)
    pub_vel = rospy.Publisher("/cmd_vel", Twist, queue_size=1)

    # vel 回退模式才需要的东西
    speed = float(rospy.get_param("~speed", 50.0))
    wheelbase = float(rospy.get_param("~wheelbase",
                                      rospy.get_param("/vcu_bridge/wheelbase", 1.55)))

    tw = Twist()
    tw.linear.x = speed

    def _zero():
        """退出前发一次零，避免"最后一帧还带着转矩/转角"。"""
        try:
            if mode == "vel":
                pub_vel.publish(Twist())
            else:
                pub_tq.publish(Float32(0.0))
                pub_st.publish(Float32(0.0))
        except Exception:
            pass

    rospy.on_shutdown(_zero)

    if mode == "vel":
        rospy.loginfo("[insp] start(mode=vel): v=%.2f steer=+-%.1fdeg wb=%.2fm "
                      "period=%.1fs duration=%.0fs (旧 /cmd_vel 语义)",
                      speed, steer_deg, wheelbase, period, duration)
    else:
        rospy.loginfo("[insp] start(mode=direct): torque=%.1f steer=+-%.1fdeg "
                      "period=%.1fs duration=%.0fs rate=%.0fHz (θ0 直发)",
                      torque, steer_deg, period, duration, rate)

    r = rospy.Rate(rate)
    t0 = rospy.Time.now()
    rc = 0
    while not rospy.is_shutdown():
        elapsed = (rospy.Time.now() - t0).to_sec()
        if elapsed >= duration:
            rospy.loginfo("[insp] done")
            break
        theta0 = steer_deg * math.sin(2.0 * math.pi * elapsed / period)
        if mode == "vel":
            # 旧路径：把 θ0 当成"运动学轮角"反解成 ω（仅台架凑合用）
            tw.angular.z = (speed / wheelbase) * math.tan(math.radians(theta0))
            pub_vel.publish(tw)
        else:
            pub_tq.publish(Float32(torque))
            pub_st.publish(Float32(theta0))
        r.sleep()

    _zero()
    return rc


if __name__ == "__main__":
    try:
        rc = main()
    except rospy.ROSInterruptException:
        rc = 0
    raise SystemExit(rc)
