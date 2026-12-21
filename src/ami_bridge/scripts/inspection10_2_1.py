#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""inspection10_2_1.py —— 自检任务：写死「直线跑 + (可选)掉头」。

【它干什么】
  按时间开环执行，阶段顺序：
      起步缓加速 → 匀速直行 → 【掉头】 → 【回程直行】 → 收车缓减速 → 发零停住
  其中【】两段是可选的：TURN_TIME=0（默认）时它们自动消失，行为就是**纯直线跑**。
  运行中每秒打印 VCU 回传的 **真实车速 / 真实转角 / AS 状态**（走 CAN，不需要 IMU）。

【⚠️ 默认不改变行为】
  TURN_TIME = 0.0（默认）⇒ 阶段自动退化成"缓加速→匀速→缓减速"，与本脚本 2026-10-12
  **实测通过**的那一版行为**逐位一致**。要跑 U 型就把它设成 4.0，或临时给参数：
      python inspection10_2_1.py _turn_time:=4.0 _steer_deg:=60
  想改回来只需 _turn_time:=0。

【⚠️ 不依赖 odom / IMU】
  默认完全不碰 /odom（`USE_ODOM = False`），模块级也不 import nav_msgs。
  装了 IMU / 惯导后再把 USE_ODOM 改 True，会多打印：行驶距离、横向跑偏、航向漂移。

【⚠️ 关于"角度"的前提（使用者说明）】
  CAN 0x1800105 B2-3 的 Steer_Angle_Request 在本项目里按 **方向盘转角** 理解；
  方向盘与前轮之间有减速机（角传动比 STEERING_RATIO，**未实测**）
  ⇒ 前轮实际转角 ≈ 方向盘转角 / STEERING_RATIO。整条解算已参数化，量完直接改【定义量】。

【⚠️ /cmd_vel 是怎么变成 CAN 上的转角的】
  vcu_bridge 用  δ = atan(wb_node · ω / v)  反算，再夹在 ±max_steer_angle。
  本脚本反过来解：  ω = (v / wb_node) · tan(目标转角)
  ⇒ 只要没被夹钳，CAN 上出现的转角就等于目标转角（度）。wb_node 从 /vcu_bridge/wheelbase 读。
  ω 一律**按当前速度现算** ⇒ 速度降到 0 时 ω 自动为 0，不会在停车时还别着方向盘。

【用法】
    python inspection10_2_1.py                       # 纯直线跑（= 已验证过的行为）
    python inspection10_2_1.py _dry_run:=true          # 只打印计划与自检，不发 /cmd_vel
    python inspection10_2_1.py _turn_time:=4.0 _steer_deg:=60   # 直行 + 掉头（U 型）
    python inspection10_2_1.py _turn_time:=4.0 _return_time:=10 # 完整 U 型（含回程）
    python inspection10_2_1.py _speed:=0.3 _run_time:=15
    rosrun ami_bridge inspection10_2_1.py _dry_run:=true

【⚠️ 跑之前务必确认（否则车不动、或乱动）】
  1) task_manager 的 idle 守护在 _task==0 时会 50 Hz 往 /cmd_vel 灌零 —— 两个发布者会打架，
     车会一顿一顿甚至不动。判据：`rostopic info /cmd_vel` 里只应有本脚本（或正在跑的任务节点）。
  2) 门控：vcu_bridge 只在 VCU 报 AS_State=2 时才发控制帧。AS Ready / Go 没到位 ⇒ 脚本发了也不动。
  3) 首次低速、场地留够长度；手边留 RES（EBS 按钮在 RES 上）。
  4) can0 必须已 up（`ip -details link show can0` 要 UP + 500000）。
  5) ⚠️ 工控机时钟校过没（屏录烧的时间戳、candump 行首都取自它）。

【判据】
  * `[st] fb | 真实车速=.. 真实转角=.. AS=..` —— 真实车速与期望对得上 ⇒ 换算与门控都对；
  * 掉头段：真实转角应朝 STEER_DEG 的方向走（若被 vcu_bridge 夹钳会打 WARN）；
  * 跑得直不直：看地面参照/锥桶，跑完用卷尺量终点横向偏移。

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
RAMP_TIME  = 1.0     # 起步缓加速时间（0 = 直接给 SPEED，起步会顿一下）
RUN_TIME   = 10.0    # 匀速直行时间 ← 想跑固定距离就填 距离/SPEED
TURN_TIME  = 0.0     # 掉头保持时间。**0 = 不掉头（纯直线跑 = 已验证过的行为）**；跑 U 型设 4.0
RETURN_TIME = 0.0    # 掉头后的回程直行时间。0 = 掉完就收车（不回程）
DECEL_TIME = 1.5     # 收车缓减速时间（0 = 直接发零，靠 vcu_bridge 的 ~cmdvel_timeout 归零）

# --- 2. 速度与转角 ---
SPEED          = 0.5    # m/s 巡航速度
STEER_TRIM_DEG = 0.0    # 度 直线修正角（方向盘）。车往左偏就试负、往右偏就试正；0 = 纯直行
STEER_DEG      = 60.0   # 度 掉头时的目标【方向盘】转角（TURN_TIME>0 时才用）
STEER_MAX_DEG  = 90.0   # 度 机械允许的最大方向盘转角（超过它拒绝执行）
TURN_DIR       = 1      # +1 左掉头 / -1 右掉头（符号约定待实车拍板）

# --- 3. 车辆几何（全部【未实测】，量完直接改这里）---
WHEELBASE      = 1.55   # m 前后轮中心距（轴距）
TRACK_WIDTH    = 1.20   # m 前轮左右中心距（轮距）—— 只作参考打印，不参与控制
STEERING_RATIO = 12.0   # 方向盘 : 前轮 角传动比（减速机）

# --- 4. 运行方式 ---
RATE         = 25.0     # Hz /cmd_vel 发布频率
STOP_HOLD    = 0.3      # s 结束时发零速压住的时间（vcu_bridge 会缓存上一条指令继续发）
DRY_RUN      = False    # True = 只打印计划与自检，完全不发 /cmd_vel
LOG_FEEDBACK = True     # True = 每秒打印 VCU 真实车速/转角/AS
USE_ODOM     = False    # True = 额外读 /odom 打印 行进/横偏/航向漂移（**IMU 没装时保持 False**）

# ============================================================================
# 以下为代码，一般不用改
# ============================================================================


def _p(name, default):
    """取 ROS 私参，缺省用上面的定义量（可 _name:=value 临时覆盖，不必改文件）。"""
    return rospy.get_param("~" + name, default)


def _yaw_from_quat(q):
    """从四元数取偏航角（仅在 USE_ODOM=True 时用到）。"""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _normalize_yaw(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a <= -math.pi:
        a += 2.0 * math.pi
    return a


def _phase_speed_wz(t, P):
    """按时间给出 (阶段名, 目标速度, 目标偏航角速度 ω)。

    阶段顺序：起步缓加速 → 匀速直行 → [掉头] → [回程直行] → 收车缓减速 → 收车。
    TURN_TIME=0 且 RETURN_TIME=0 时，中间两段自动消失 ⇒ 与"纯直线跑"完全一致。
    ω 按当前速度现算（掉头段用 tan_turn，其余用 tan_trim）⇒ 速度到 0 时 ω 自动到 0。
    """
    if P["ramp"] > 0.0 and t < P["ramp"]:
        phase = "起步缓加速"
        v = P["speed"] * (t / P["ramp"])
    elif t < P["t_cruise_end"]:
        phase = "匀速直行"
        v = P["speed"]
    elif t < P["t_turn_end"]:
        phase = "掉头"
        v = P["speed"]
    elif t < P["t_return_end"]:
        phase = "回程直行"
        v = P["speed"]
    elif t < P["t_total"]:
        phase = "收车缓减速"
        v = P["speed"] * (1.0 - (t - P["t_return_end"]) / P["decel"])
        if v < 0.0:
            v = 0.0
    else:
        return "收车", 0.0, 0.0

    if phase == "掉头":
        wz = (v / P["wb_node"]) * P["tan_turn"]
    else:
        wz = (v / P["wb_node"]) * P["tan_trim"]
    return phase, v, wz


def _project(dx, dy, yaw0):
    """把 odom 位移 (dx,dy) 投影到"初始航向"坐标系，返回 (沿航向距离 s, 横向偏差 lat)。

    lat > 0 = 偏向初始航向的左侧（ROS REP-103：+y 在 0 航向的左侧），lat < 0 = 偏右。
    仅在 USE_ODOM=True 时用到。
    """
    s = dx * math.cos(yaw0) + dy * math.sin(yaw0)
    lat = -dx * math.sin(yaw0) + dy * math.cos(yaw0)
    return s, lat


def _plan_and_guard():
    """读参数 + 解算 + 打印计划 + 参数自检。返回 dict。"""
    speed      = float(_p("speed", SPEED))
    ramp_t     = float(_p("ramp_time", RAMP_TIME))
    run_t      = float(_p("run_time", RUN_TIME))
    turn_t     = float(_p("turn_time", TURN_TIME))
    return_t   = float(_p("return_time", RETURN_TIME))
    decel_t    = float(_p("decel_time", DECEL_TIME))
    trim_deg   = float(_p("steer_trim_deg", STEER_TRIM_DEG))
    steer_deg  = float(_p("steer_deg", STEER_DEG))
    steer_max  = float(_p("steer_max_deg", STEER_MAX_DEG))
    turn_dir   = int(_p("turn_dir", TURN_DIR))
    wheelbase  = float(_p("wheelbase", WHEELBASE))
    track_w    = float(_p("track_width", TRACK_WIDTH))
    ratio      = float(_p("steering_ratio", STEERING_RATIO))
    rate_hz    = float(_p("rate", RATE))
    stop_hold  = float(_p("stop_hold", STOP_HOLD))
    dry_run    = bool(_p("dry_run", DRY_RUN))
    log_fb     = bool(_p("log_feedback", LOG_FEEDBACK))
    use_odom   = bool(_p("use_odom", USE_ODOM))

    # vcu_bridge 自己的轴距：只用来决定"发多少 ω 才能让 CAN 上出现目标转角"
    wb_node = float(rospy.get_param("/vcu_bridge/wheelbase", 1.55))
    # vcu_bridge 的夹钳上限：超过它的要求会被削顶
    max_deg = float(rospy.get_param("/vcu_bridge/max_steer_angle", 30.0))

    # ---------------- 参数自检 ----------------
    fatal = False
    if speed <= 0.0:
        rospy.logerr("[st] SPEED 必须 > 0（当前 %.3f）", speed)
        fatal = True
    if run_t <= 0.0:
        rospy.logerr("[st] RUN_TIME 必须 > 0（当前 %.3f）", run_t)
        fatal = True
    if ramp_t < 0.0 or decel_t < 0.0 or turn_t < 0.0 or return_t < 0.0:
        rospy.logerr("[st] RAMP/DECEL/TURN/RETURN 时间都不能为负")
        fatal = True
    if ratio <= 0.0:
        rospy.logerr("[st] STEERING_RATIO 必须 > 0（当前 %.3f）", ratio)
        fatal = True
    if wheelbase <= 0.0:
        rospy.logerr("[st] WHEELBASE 必须 > 0（当前 %.3f）", wheelbase)
        fatal = True
    if abs(trim_deg) >= 89.0:
        rospy.logerr("[st] |steer_trim_deg|=%.1f ≥ 89：ω=(v/L)·tan(δ) 在 90° 处发散，送不出去。"
                     "请给 ≤ 88。", abs(trim_deg))
        fatal = True
    if abs(trim_deg) > steer_max:
        rospy.logerr("[st] |steer_trim_deg|=%.1f 超过机械上限 steer_max_deg=%.1f，拒绝执行。",
                     abs(trim_deg), steer_max)
        fatal = True

    # 掉头段的转角只在 TURN_TIME>0 时才校验（否则纯直线跑不该被它拦住）
    if turn_t > 0.0:
        steer_deg = abs(steer_deg)          # 方向由 TURN_DIR 决定
        if turn_dir == 0:
            turn_dir = 1
        if steer_deg >= 89.0:
            rospy.logerr("[st] |steer_deg|=%.1f ≥ 89：ω=(v/L)·tan(δ) 在 90° 处发散，送不出去。"
                         "请给 ≤ 88。", steer_deg)
            fatal = True
        if steer_deg > steer_max:
            rospy.logerr("[st] |steer_deg|=%.1f 超过机械上限 steer_max_deg=%.1f，拒绝执行。",
                         steer_deg, steer_max)
            fatal = True

    if fatal:
        # 参数不合法：立刻返回，后面不再做解算（避免除零 / 打印无意义的数字）
        return {"fatal": True}

    if turn_dir == 0:
        turn_dir = 1

    # 会被 vcu_bridge 夹到多少（CAN 上真正出现的值；右掉头为**负**）
    trim_eff = max(-max_deg, min(max_deg, trim_deg))
    steer_can = steer_deg * float(turn_dir) if turn_t > 0.0 else 0.0
    steer_eff = max(-max_deg, min(max_deg, steer_can))
    if abs(trim_deg) > max_deg:
        rospy.logwarn("[st] |steer_trim_deg|=%.1f > vcu_bridge 的 max_steer_angle=%.1f "
                      "⇒ CAN 上只会出现 %.1f。", abs(trim_deg), max_deg, trim_eff)
    if turn_t > 0.0 and steer_deg > max_deg:
        rospy.logwarn("[st] steer_deg=%.1f > vcu_bridge 的 max_steer_angle=%.1f "
                      "⇒ CAN 上只会出现 %.1f（掉头会不够）。要真送 %.1f 需把 vcu_bridge.launch 的 "
                      "max_steer_angle 提到 ≥ %.1f 并重启它。",
                      steer_deg, max_deg, steer_eff, steer_can, steer_deg)

    # ---------------- 解算 ----------------
    # 直线修正角 / 掉头转角 → tan 值；ω 按当前速度现算
    tan_trim = math.tan(math.radians(trim_deg))
    tan_turn = math.tan(math.radians(steer_deg)) * float(turn_dir) if turn_t > 0.0 else 0.0

    # 参考信息（不参与控制）：前轮转角 / 转弯半径
    delta_wheel_deg = steer_deg / ratio if turn_t > 0.0 else 0.0
    if abs(delta_wheel_deg) > 1e-9:
        r_turn = wheelbase / math.tan(math.radians(delta_wheel_deg))
    else:
        r_turn = float("inf")

    t_cruise_end = ramp_t + run_t
    t_turn_end   = t_cruise_end + turn_t        # turn_t=0 时 == t_cruise_end
    t_return_end = t_turn_end + return_t
    t_total      = t_return_end + decel_t

    # ---------------- 计划打印 ----------------
    rospy.loginfo("[st] ===== 计划（dry_run=%s, USE_ODOM=%s）=====", dry_run, use_odom)
    rospy.loginfo("[st] 起步 %.1fs 缓加速 -> 直行 %.1fs -> 掉头 %.1fs -> 回程 %.1fs -> 收车 %.1fs；"
                  "总 %.1fs", ramp_t, run_t, turn_t, return_t, decel_t, t_total)
    rospy.loginfo("[st] 速度 %.2f m/s；直线修正角 %.1f°%s", speed, trim_deg,
                  ("；掉头转角 %.1f°（方向盘，%s）" % (steer_deg, "左" if turn_dir > 0 else "右"))
                  if turn_t > 0.0 else "（本次不掉头 = 纯直线跑）")
    if turn_t > 0.0:
        rospy.loginfo("[st] 掉头换算：前轮≈%.3f°（÷传动比%.2f）=> 曲率半径≈%.2f m；"
                      "巡航时 ω=%.4f rad/s", delta_wheel_deg, ratio, r_turn,
                      (speed / wb_node) * tan_turn)
        rospy.loginfo("[st] CAN 期望：掉头段 Steer_Angle_Request=%.1f°（夹钳上限 %.1f 度）",
                      steer_eff, max_deg)
    if abs(trim_deg) < 1e-9 and turn_t <= 0.0:
        rospy.loginfo("[st] 修正角 0 ⇒ 纯直行（angular.z 恒 0）；"
                      "轮距 %.2fm 只作参考（不参与控制）", track_w)
    rospy.loginfo("[st] CAN 期望：直线段 Steer_Angle_Request=%.1f°（夹钳上限 %.1f 度）",
                  trim_eff, max_deg)
    if not use_odom:
        rospy.loginfo("[st] 不读 odom（IMU 未装）⇒ 直不直请看地面参照/锥桶，跑完用卷尺量横偏")

    return {
        "fatal": False, "speed": speed, "ramp": ramp_t, "run": run_t, "decel": decel_t,
        "turn": turn_t, "return": return_t,
        "t_cruise_end": t_cruise_end, "t_turn_end": t_turn_end,
        "t_return_end": t_return_end, "t_total": t_total,
        "tan_trim": tan_trim, "tan_turn": tan_turn,
        "wb_node": wb_node, "rate_hz": rate_hz, "stop_hold": stop_hold,
        "dry_run": dry_run, "log_fb": log_fb, "use_odom": use_odom,
        "trim_deg": trim_deg, "trim_eff": trim_eff,
        "steer_deg": steer_deg, "steer_eff": steer_eff, "turn_dir": turn_dir,
    }


def _preflight():
    """跑之前两个现场检查：AS 门控 + /cmd_vel 上的其它发布者。"""
    try:
        st = rospy.wait_for_message("/vcu_bridge/as_state", Int8, timeout=2.0)
        if st.data != 2:
            rospy.logwarn("[st] /vcu_bridge/as_state=%d（≠2）：vcu_bridge 门控是关的，"
                          "控制帧不会发出去，车不会动。要等 VCU 报 AS_State=2。", st.data)
        else:
            rospy.loginfo("[st] 门控 OK：AS_State=2，控制帧会被发出去")
    except Exception as e:
        rospy.logwarn("[st] 读不到 /vcu_bridge/as_state（vcu_bridge 没起？）: %s", e)

    try:
        import rosgraph
        state = rosgraph.Master("/inspection10_2_1").getSystemState()
        for topic, nodes in state[0]:
            if topic == "/cmd_vel":
                others = [n for n in nodes if n != "/inspection10_2_1"]
                if others:
                    rospy.logwarn("[st] ⚠️ /cmd_vel 还有其它发布者 %s —— 会与本脚本打架"
                                  "（task_manager 在 _task==0 时会 50Hz 灌零）。"
                                  "请先确认：rostopic info /cmd_vel", others)
                else:
                    rospy.loginfo("[st] /cmd_vel 发布者只有本节点")
                break
    except Exception as e:
        rospy.logwarn("[st] 查 /cmd_vel 发布者失败（不影响运行）: %s", e)


if __name__ == "__main__":
    rospy.init_node("inspection10_2_1")

    P = _plan_and_guard()
    if P["fatal"]:
        raise SystemExit(1)

    _preflight()

    if P["dry_run"]:
        rospy.loginfo("[st] dry_run=True：自检与计划已打印，未创建 /cmd_vel 发布者，不会动车。")
        raise SystemExit(0)

    # ---------------- VCU 回传（只看 CAN，不依赖 IMU） ----------------
    fb = {"speed": float("nan"), "steer": float("nan"), "as": -1}
    od = {"x": None, "y": None, "yaw": None}
    lock = threading.Lock()

    def _mk_cb(key):
        def _cb(msg):
            with lock:
                fb[key] = msg.data
        return _cb

    if P["log_fb"]:
        rospy.Subscriber("/vcu_bridge/speed", Float32, _mk_cb("speed"), queue_size=2)
        rospy.Subscriber("/vcu_bridge/steer_angle", Float32, _mk_cb("steer"), queue_size=2)
        rospy.Subscriber("/vcu_bridge/as_state", Int8, _mk_cb("as"), queue_size=2)

    # ---------------- 可选：odom 统计（USE_ODOM=True 才启用） ----------------
    o0 = None
    if P["use_odom"]:
        # 懒加载：USE_ODOM=False 时模块级完全不 import nav_msgs
        from nav_msgs.msg import Odometry

        def _odom_cb(msg):
            p = msg.pose.pose
            with lock:
                od["x"] = p.position.x
                od["y"] = p.position.y
                od["yaw"] = _yaw_from_quat(p.orientation)

        rospy.Subscriber("/odom", Odometry, _odom_cb, queue_size=10)

        t_wait = rospy.Time.now()
        while not rospy.is_shutdown() and (rospy.Time.now() - t_wait).to_sec() < 1.0:
            with lock:
                if od["x"] is not None:
                    break
            rospy.sleep(0.05)
        with lock:
            if od["x"] is not None:
                o0 = (od["x"], od["y"], od["yaw"])
        if o0 is None:
            rospy.logwarn("[st] 开了 USE_ODOM 但 1 秒内没收到 /odom ⇒ 本次无里程/横偏统计")
        else:
            rospy.loginfo("[st] odom 起点 = (%.3f, %.3f, %.1f°)",
                          o0[0], o0[1], math.degrees(o0[2]))

    pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
    rate = rospy.Rate(P["rate_hz"])
    tw = Twist()

    def _on_shutdown():
        tw.linear.x = 0.0
        tw.angular.z = 0.0
        try:
            pub.publish(tw)
        except Exception:
            pass

    rospy.on_shutdown(_on_shutdown)

    t_start = rospy.Time.now()
    last_phase = ""
    max_abs_lat = 0.0
    last = {"s": float("nan"), "lat": float("nan"), "dyaw": float("nan")}
    rospy.loginfo("[st] start: v=%.2f m/s 总时长 %.1fs，修正角 %.1f°%s",
                  P["speed"], P["t_total"], P["trim_deg"],
                  ("，掉头 %.1f°×%.1fs" % (P["steer_deg"], P["turn"])) if P["turn"] > 0.0 else "")

    while not rospy.is_shutdown():
        elapsed = (rospy.Time.now() - t_start).to_sec()
        if elapsed >= P["t_total"]:
            break

        # --- 当前阶段 / 目标速度 / 目标 ω ---
        phase, v_now, wz = _phase_speed_wz(elapsed, P)

        if phase != last_phase:
            rospy.loginfo("[st] -> %s  (t=%.1fs, v=%.2f m/s, w=%.3f rad/s)",
                          phase, elapsed, v_now, wz)
            last_phase = phase

        tw.linear.x = v_now
        tw.angular.z = wz
        pub.publish(tw)

        # --- 可选统计（纯显示）---
        if o0 is not None:
            with lock:
                x, y, yaw = od["x"], od["y"], od["yaw"]
            if x is not None:
                s, lat = _project(x - o0[0], y - o0[1], o0[2])
                dyaw = _normalize_yaw(yaw - o0[2])
                last = {"s": s, "lat": lat, "dyaw": dyaw}
                if abs(lat) > max_abs_lat:
                    max_abs_lat = abs(lat)

        if P["log_fb"]:
            if o0 is not None:
                rospy.loginfo_throttle(1.0,
                                       "[st] fb | 真实车速=%.2f 真实转角=%.2f AS=%d | "
                                       "odom 行进=%.2fm 横偏=%.3fm 航向漂=%.1f°  (%.1fs/%.1fs)",
                                       fb["speed"], fb["steer"], fb["as"],
                                       last["s"], last["lat"], math.degrees(last["dyaw"]),
                                       elapsed, P["t_total"])
            else:
                rospy.loginfo_throttle(1.0,
                                       "[st] fb | 真实车速=%.2f 真实转角=%.2f AS=%d  (%.1fs/%.1fs)",
                                       fb["speed"], fb["steer"], fb["as"],
                                       elapsed, P["t_total"])
        rate.sleep()

    # ---------------- 收尾：发零并压住一会儿 ----------------
    tw.linear.x = 0.0
    tw.angular.z = 0.0
    n_hold = int(P["rate_hz"] * P["stop_hold"])
    for _ in range(max(1, n_hold)):
        if rospy.is_shutdown():
            break
        pub.publish(tw)
        rate.sleep()

    # ---------------- 汇总 ----------------
    rospy.loginfo("[st] ===== 汇总 =====")
    rospy.loginfo("[st] 指令：v=%.2f m/s，直线修正角 %.1f°（CAN 期望 %.1f°）",
                  P["speed"], P["trim_deg"], P["trim_eff"])
    if P["turn"] > 0.0:
        rospy.loginfo("[st] 掉头：%.1f°（方向盘，%s）持续 %.1fs，回程 %.1fs；CAN 期望 %.1f°",
                      P["steer_deg"], "左" if P["turn_dir"] > 0 else "右",
                      P["turn"], P["return"], P["steer_eff"])
    rospy.loginfo("[st] VCU 回传：末次真实车速=%.2f 真实转角=%.2f AS=%d",
                  fb["speed"], fb["steer"], fb["as"])
    if o0 is not None:
        rospy.loginfo("[st] odom：行进=%.2f m，末横偏=%.3f m，最大|横偏|=%.3f m，航向漂移=%.1f°",
                      last["s"], last["lat"], max_abs_lat, math.degrees(last["dyaw"]))
        if abs(last["s"]) > 0.5:
            rospy.loginfo("[st] 直线度：每 10 m 横偏 ≈ %.3f m",
                          10.0 * last["lat"] / last["s"])
    else:
        rospy.loginfo("[st] 未用 odom ⇒ 横偏请以地面参照/卷尺实测为准")
    rospy.loginfo("[st] done（已发 %.1fs 零速压住）", P["stop_hold"])
