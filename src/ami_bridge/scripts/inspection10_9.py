#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""inspection10_9.py —— 2026-10-09 自检：写死「直行 + 掉头」的开环定时脚本。

【它干什么】
  按时间开环执行三段：去程直行 -> 掉头(固定方向盘转角保持一段时间) -> (可选)回程直行 -> 发零停住。
  **不看定位、不看里程**，所以"掉头转多少度"完全由 TURN_TIME 标定 —— 这是今晚主要要调的量。

【⚠️ 关于"角度"的前提（使用者 2026-10-09 说明）】
  CAN 0x1800105 B2-3 的 Steer_Angle_Request 在本项目里按 **方向盘转角** 理解；
  方向盘与前轮之间有减速机（角传动比 = STEERING_RATIO，**未实测**）
  ⇒ 前轮实际转角 ≈ 方向盘转角 / STEERING_RATIO，本脚本把它参数化，量完直接改【定义量】。

【⚠️ /cmd_vel 是怎么变成 CAN 上的转角的（决定 STEER_DEG 怎么送出去）】
  vcu_bridge 用  δ = atan(wb_node · ω / v)  反算，然后夹在 ±max_steer_angle。
  本脚本反过来解：  ω = (v / wb_node) · tan(STEER_DEG)
  ⇒ 只要没被夹钳，CAN 上出现的转角就等于 STEER_DEG（度）。
  wb_node 从 /vcu_bridge/wheelbase 读，保证与节点用的那个 L 一致。
  ⇒ 想真送 90°：① STEER_DEG ≤ 88（89° 起 tan 发散，送不出去）；
                ② vcu_bridge 的 ~max_steer_angle 必须 ≥ 90（车上 launch 现为 75，会在 75 处夹住）。

【用法】
    python inspection10_9.py                     # 用文件顶部【定义量】
    python inspection10_9.py _dry_run:=true       # 只打印计划，完全不发 /cmd_vel
    python inspection10_9.py _speed:=0.3 _turn_time:=6.0
    rosrun ami_bridge inspection10_9.py _dry_run:=true

【⚠️ 跑之前务必确认（否则车不动、或乱动）】
  1) task_manager 的 idle 守护在 _task==0 时会 50 Hz 往 /cmd_vel 灌零 —— 两个发布者会打架，
     车会一顿一顿甚至不动。判据：`rostopic info /cmd_vel` 里只应有本脚本（或正在跑的任务节点）。
  2) 门控：vcu_bridge 只在 VCU 报 AS_State=2 时才发控制帧。AS Ready / Go 没到位 ⇒ 脚本发了 ω 车也不动。
  3) 首次务必**把车架起来**或小场地低速，手边留 RES（EBS 按钮在 RES 上）。
  4) 左右方向**未经实车验证**（左正右负 vs 左负右正仍待拍板）⇒ 第一次先低速看车头往哪边转。

【标定 TURN_TIME 的流程】
  1) 先 `_dry_run:=true` 看计划，确认 ω / 期望转角 / 估算半径合理；
  2) 架起来或小场地低速跑一次，量出车头实际转过的角度 A（地面标线 / 手机罗盘 / 车头朝向）；
  3) 修正：TURN_TIME_new = TURN_TIME_old × 180 / A；重复到 A ≈ 180°；
  4) 把最终 TURN_TIME 填回【定义量】；或者把量到的 WHEELBASE / STEERING_RATIO 填进去，
     改 USE_GEOM_TIME=True 让脚本自己算。

py2.7 / py3 兼容；纯 LF。
"""

import math
import threading

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32, Int8

# ============================================================================
# 【定义量】—— 标定时只改这一段
# ============================================================================

# --- 1. 时序（秒）---
STRAIGHT_TIME = 10.0    # 去程直行时间；行驶距离 = SPEED × STRAIGHT_TIME
TURN_TIME     = 4.0     # 掉头保持时间 ← 今晚主要标定这个（USE_GEOM_TIME=False 时生效）
RETURN_TIME   = 0.0     # 回程直行时间；0 = 掉头后直接停（不回程）。>0 就是完整 U 型

# --- 2. 速度与转角 ---
SPEED         = 0.5     # m/s 全程速度（A11 无人车段没有最低速度要求，慢一点更安全）
STEER_DEG     = 60.0    # 度 掉头时要求的【方向盘】转角
STEER_MAX_DEG = 90.0    # 度 机械允许的最大方向盘转角（超过它本脚本拒绝执行）
TURN_DIR      = 1       # +1 左掉头 / -1 右掉头（符号约定待实车拍板）

# --- 3. 车辆几何（全部【未实测】，量完直接改这里）---
WHEELBASE      = 1.55   # m 前后轮中心距（轴距）
TRACK_WIDTH    = 1.20   # m 前轮左右中心距（轮距）
STEERING_RATIO = 12.0   # 方向盘 : 前轮 角传动比（减速机）
                        # 前轮转角 ≈ STEER_DEG / STEERING_RATIO

# --- 4. 运行方式 ---
RATE          = 25.0    # Hz /cmd_vel 发布频率
USE_GEOM_TIME = False   # True = TURN_TIME 用几何估算覆盖；False = 用手填的 TURN_TIME
STOP_HOLD     = 0.3     # s 结束时发零速压住的时间（vcu_bridge 会缓存上一条指令继续发）
DRY_RUN       = False   # True = 只打印计划与自检，完全不发 /cmd_vel
LOG_FEEDBACK  = True    # True = 每秒打印一次 VCU 回传的真实车速/转角/AS 状态

# ============================================================================
# 以下为代码，一般不用改
# ============================================================================


def _p(name, default):
    """取 ROS 私参，缺省就用上面的定义量（可用 _name:=value 临时覆盖，不必改文件）。"""
    return rospy.get_param("~" + name, default)


def _plan_and_guard():
    """读参数 + 解算 + 打印计划 + 参数自检。返回一个 dict。"""
    speed       = float(_p("speed", SPEED))
    straight_t  = float(_p("straight_time", STRAIGHT_TIME))
    turn_t      = float(_p("turn_time", TURN_TIME))
    return_t    = float(_p("return_time", RETURN_TIME))
    steer_deg   = float(_p("steer_deg", STEER_DEG))
    steer_max   = float(_p("steer_max_deg", STEER_MAX_DEG))
    turn_dir    = int(_p("turn_dir", TURN_DIR))
    wheelbase   = float(_p("wheelbase", WHEELBASE))
    track_width = float(_p("track_width", TRACK_WIDTH))
    ratio       = float(_p("steering_ratio", STEERING_RATIO))
    rate_hz     = float(_p("rate", RATE))
    use_geom    = bool(_p("use_geom_time", USE_GEOM_TIME))
    stop_hold   = float(_p("stop_hold", STOP_HOLD))
    dry_run     = bool(_p("dry_run", DRY_RUN))
    log_fb      = bool(_p("log_feedback", LOG_FEEDBACK))

    # vcu_bridge 自己的轴距：只用来决定"发多少 ω 才能让 CAN 上出现 steer_deg"
    wb_node = float(rospy.get_param("/vcu_bridge/wheelbase", 1.55))
    # vcu_bridge 的夹钳上限：超过它的要求会被削顶
    max_deg = float(rospy.get_param("/vcu_bridge/max_steer_angle", 30.0))

    # ---------------- 参数自检 ----------------
    fatal = False
    if speed <= 0.0:
        rospy.logerr("[t] SPEED 必须 > 0（当前 %.3f）", speed)
        fatal = True
    if ratio <= 0.0:
        rospy.logerr("[t] STEERING_RATIO 必须 > 0（当前 %.3f）", ratio)
        fatal = True
    if wheelbase <= 0.0:
        rospy.logerr("[t] WHEELBASE 必须 > 0（当前 %.3f）", wheelbase)
        fatal = True

    steer_deg = abs(steer_deg)          # 方向由 TURN_DIR 决定
    if steer_deg >= 89.0:
        rospy.logerr("[t] steer_deg=%.1f ≥ 89：ω=(v/L)·tan(δ) 在 90° 处发散，送不出去。请给 ≤ 88。",
                     steer_deg)
        fatal = True
    if steer_deg > steer_max:
        rospy.logerr("[t] steer_deg=%.1f 超过机械上限 steer_max_deg=%.1f，拒绝执行。",
                     steer_deg, steer_max)
        fatal = True
    if straight_t < 0.0 or turn_t < 0.0 or return_t < 0.0:
        rospy.logerr("[t] 各段时间不能为负")
        fatal = True
    if turn_dir == 0:
        turn_dir = 1

    if fatal:
        # 参数不合法：立刻返回，后面不再做几何解算（避免除零 / 输出无意义的数字）
        return {"fatal": True}

    # 会被 vcu_bridge 夹到多少（CAN 上真正出现的值）
    steer_eff = min(steer_deg, max_deg)
    if steer_deg > max_deg:
        rospy.logwarn("[t] steer_deg=%.1f > vcu_bridge 的 max_steer_angle=%.1f ⇒ CAN 上只会出现 %.1f。"
                      "想真送 %.1f，需把 vcu_bridge.launch 的 max_steer_angle 提到 ≥ %.1f 并重启它"
                      "（它只在启动时读一次）。",
                      steer_deg, max_deg, max_deg, steer_deg, steer_deg)

    # ---------------- 转向解算（全参数化） ----------------
    # 方向盘转角 -> 前轮转角（减速机角传动比，未实测）
    delta_wheel_deg = steer_deg / ratio
    delta_wheel_rad = math.radians(delta_wheel_deg)
    if delta_wheel_deg >= 85.0:
        rospy.logwarn("[t] 换算出的前轮转角 %.2f° 已接近 90°，几何估算无意义 —— 请检查 STEERING_RATIO。",
                      delta_wheel_deg)

    # 低速 Ackermann：后轴中心处的转弯半径 R = L / tan(δ_前轮)
    if delta_wheel_deg <= 0.0 or speed <= 0.0:
        # speed<=0 或转角为 0 时没有有意义的几何解（否则 π/(v/R) 会除零）
        r_turn = float("inf")
        yaw_rate_geo = 0.0
        turn_t_geo = float("inf")
    else:
        r_turn = wheelbase / math.tan(delta_wheel_rad)
        yaw_rate_geo = speed / r_turn
        turn_t_geo = math.pi / yaw_rate_geo      # 掉头 180° = π rad

    if use_geom:
        if turn_t_geo == float("inf") or turn_t_geo != turn_t_geo:   # inf / nan
            rospy.logerr("[t] USE_GEOM_TIME=True 但几何估算无效（前轮转角≈0），改用手填 TURN_TIME")
            turn_time = turn_t
        else:
            turn_time = turn_t_geo
    else:
        turn_time = turn_t

    # 反解 ω：让 vcu_bridge 反算出的转角正好是 steer_deg
    omega_turn = (speed / wb_node) * math.tan(math.radians(steer_deg)) * float(turn_dir)

    # 参考信息：Ackermann 内外轮转角差  cot(δ外) - cot(δ内) = 轮距 / 轴距
    delta_outer_deg = float("nan")
    try:
        cot_in = 1.0 / math.tan(delta_wheel_rad)
        cot_out = cot_in + (track_width / wheelbase)
        delta_outer_deg = math.degrees(math.atan(1.0 / cot_out))
    except ZeroDivisionError:
        pass

    t1 = straight_t                    # 去程结束
    t2 = t1 + turn_time                # 掉头结束
    t_total = t2 + return_t            # 全部结束

    # ---------------- 计划打印 ----------------
    rospy.loginfo("[t] ===== 计划（dry_run=%s, USE_GEOM_TIME=%s）=====", dry_run, use_geom)
    rospy.loginfo("[t] 去程直行 %.1fs（%.2f m）-> 掉头 %.1fs -> 回程直行 %.1fs（%.2f m）；总 %.1fs",
                  t1, speed * t1, turn_time, return_t, speed * return_t, t_total)
    rospy.loginfo("[t] 转角：方向盘 %.1f° / 传动比 %.2f => 前轮≈%.2f°（估算）；"
                  "外轮≈%.2f°（Ackermann 参考，轮距=%.2fm 轴距=%.2fm，均未实测）",
                  steer_deg, ratio, delta_wheel_deg, delta_outer_deg, track_width, wheelbase)
    rospy.loginfo("[t] 几何估算：R≈%.2f m，偏航角速度≈%.3f rad/s => 掉头理论耗时≈%.1f s",
                  r_turn, yaw_rate_geo, turn_t_geo)
    rospy.loginfo("[t] CAN 期望：Steer_Angle_Request=%.1f°（夹钳上限 %.1f 度）；"
                  "为此发 ω=%.3f rad/s（wb_node=%.3f m，v=%.2f m/s）",
                  steer_eff, max_deg, omega_turn, wb_node, speed)
    if not use_geom:
        rospy.loginfo("[t] 本次用【手填】TURN_TIME=%.1f s（几何估算值 %.1f s 仅作参考；"
                      "两者差得远说明几何量还没量准）", turn_time, turn_t_geo)

    return {
        "speed": speed, "turn_time": turn_time, "return_t": return_t,
        "omega_turn": omega_turn, "rate_hz": rate_hz, "stop_hold": stop_hold,
        "dry_run": dry_run, "log_fb": log_fb, "t1": t1, "t2": t2, "t_total": t_total,
        "fatal": fatal, "steer_eff": steer_eff, "max_deg": max_deg,
    }


def _preflight():
    """跑之前的两个现场检查：AS 门控 + /cmd_vel 上的其它发布者。"""
    # 1) 门控
    try:
        st = rospy.wait_for_message("/vcu_bridge/as_state", Int8, timeout=2.0)
        if st.data != 2:
            rospy.logwarn("[t] /vcu_bridge/as_state=%d（≠2）：vcu_bridge 门控是关的，"
                          "控制帧不会发出去，车不会动。要等 VCU 报 AS_State=2。", st.data)
        else:
            rospy.loginfo("[t] 门控 OK：AS_State=2，控制帧会被发出去")
    except Exception as e:
        rospy.logwarn("[t] 读不到 /vcu_bridge/as_state（vcu_bridge 没起？）: %s", e)

    # 2) /cmd_vel 上的其它发布者（task_manager 的 idle 守护是最常见的）
    try:
        import rosgraph
        state = rosgraph.Master("/inspection10_9").getSystemState()
        for topic, nodes in state[0]:
            if topic == "/cmd_vel":
                others = [n for n in nodes if n != "/inspection10_9"]
                if others:
                    rospy.logwarn("[t] ⚠️ /cmd_vel 还有其它发布者 %s —— 会与本脚本打架"
                                  "（task_manager 在 _task==0 时会 50Hz 灌零）。"
                                  "请先确认：rostopic info /cmd_vel", others)
                else:
                    rospy.loginfo("[t] /cmd_vel 发布者只有本节点")
                break
    except Exception as e:
        rospy.logwarn("[t] 查 /cmd_vel 发布者失败（不影响运行）: %s", e)


if __name__ == "__main__":
    rospy.init_node("inspection10_9")

    P = _plan_and_guard()
    if P["fatal"]:
        raise SystemExit(1)

    _preflight()

    if P["dry_run"]:
        rospy.loginfo("[t] dry_run=True：自检与计划已打印，未创建 /cmd_vel 发布者，不会动车。")
        raise SystemExit(0)

    # ---------------- VCU 回传（只用于打印，不影响控制） ----------------
    fb = {"speed": float("nan"), "steer": float("nan"), "as": -1}
    fb_lock = threading.Lock()

    def _mk_cb(key):
        def _cb(msg):
            with fb_lock:
                fb[key] = msg.data
        return _cb

    if P["log_fb"]:
        rospy.Subscriber("/vcu_bridge/speed", Float32, _mk_cb("speed"), queue_size=2)
        rospy.Subscriber("/vcu_bridge/steer_angle", Float32, _mk_cb("steer"), queue_size=2)
        rospy.Subscriber("/vcu_bridge/as_state", Int8, _mk_cb("as"), queue_size=2)

    pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
    rate = rospy.Rate(P["rate_hz"])
    tw = Twist()

    def _on_shutdown():
        # 兜底：被打断也要尽量把零速发出去
        tw.linear.x = 0.0
        tw.angular.z = 0.0
        try:
            pub.publish(tw)
        except Exception:
            pass

    rospy.on_shutdown(_on_shutdown)

    t_start = rospy.Time.now()
    last_phase = ""
    rospy.loginfo("[t] start: v=%.2f turn_w=%.3f (±%.1f° request) 总时长 %.1fs",
                  P["speed"], P["omega_turn"], P["steer_eff"], P["t_total"])

    while not rospy.is_shutdown():
        elapsed = (rospy.Time.now() - t_start).to_sec()
        if elapsed >= P["t_total"]:
            break

        if elapsed < P["t1"]:
            phase, vx, wz = "去程直行", P["speed"], 0.0
        elif elapsed < P["t2"]:
            phase, vx, wz = "掉头", P["speed"], P["omega_turn"]
        else:
            phase, vx, wz = "回程直行", P["speed"], 0.0

        if phase != last_phase:
            rospy.loginfo("[t] -> %s  (t=%.1fs, v=%.2f m/s, w=%.3f rad/s)", phase, elapsed, vx, wz)
            last_phase = phase

        tw.linear.x = vx
        tw.angular.z = wz
        pub.publish(tw)

        rospy.loginfo_throttle(1.0,
                               "[t] fb | 真实车速=%.2f 真实转角=%.2f AS=%d  (%.1fs / %.1fs)",
                               fb["speed"], fb["steer"], fb["as"], elapsed, P["t_total"])
        rate.sleep()

    # ---------------- 收尾：发零并压住一会儿 ----------------
    # vcu_bridge 会缓存上一条指令继续按 50Hz 发；不压住的话车会冲过去，等它 0.5s 断流才停。
    tw.linear.x = 0.0
    tw.angular.z = 0.0
    n_hold = int(P["rate_hz"] * P["stop_hold"])
    for _ in range(max(1, n_hold)):
        if rospy.is_shutdown():
            break
        pub.publish(tw)
        rate.sleep()

    rospy.loginfo("[t] done（已发 %.1fs 零速压住）", P["stop_hold"])
