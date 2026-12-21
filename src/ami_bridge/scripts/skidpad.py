#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""skidpad.py — 八字绕环（无人车）几何执行器：不依赖位置 / 里程计

【为什么不做航位推算】
  车上可用的反馈只有 IMU（9 轴，实际主要用陀螺角速度）和电机转速（-> 轮速）。
  八字全程 253 m / 约 5~9 分钟，任何"IMU 积分位置"都会横向漂出赛道
  （赛道 3 m 宽、半宽 1.5 m；陀螺零偏 0.002°/s 在 8 分钟里就积出 1 m 以上）。
  但八字是两个**已知半径的圆**（规则 D 6.4.1：圆心距 18.25 m、内径 15.25 m、
  外径 21.25 m => 中线半径 R = 9.125 m），所以只需要：
    * 速度闭环：电机 rpm -> 轮速（电机 11T -> 车轮 37T，轮径 0.40 m）
    * 偏航角速度闭环：IMU 陀螺 -> 把 ω 稳定在 v/R
    * 用**积分航向**计圈（每个圆 2 圈 = 720°），全程不积分位置
  误差有界：速度刻度差 2% => 半径差 0.18 m，一个圆上最大横向偏差
  约 2x0.18 = 0.37 m，4 圈不累积。这是本方案与"路径回放"的本质区别。

【执行顺序（对应规则 D 6.6.1 / D 6.6.7）】
  静止标定（估陀螺零偏）-> 直行 16 m（2 m 处自动探测一次转向符号）
  -> 右圆 2 圈（ω = -v/R）-> 左圆 2 圈（ω = +v/R）
  -> 直行 7.8 m -> 请求制动停稳 -> 退出码 0
  进程由 task_manager 在 Go（AS_State == 2）之后拉起；退出码 0 = 任务完成，
  非 0 = 失败（task_manager 按退出码上报 ~task_done，AMI 显示 FINISHED / FAIL）。

【输入】
  /imu/data            sensor_msgs/Imu    只用 angular_velocity.z（rad/s；IMU z 轴向上时即偏航角速度）
  /vcu_bridge/speed    std_msgs/Float32   VCU 0x1800203 B0 原始字节 = 电机 rpm（默认按 U8 解释）
  /vcu_bridge/as_state std_msgs/Int8      AS 状态（==2 才允许动）

【输出】
  /cmd_vel             geometry_msgs/Twist   线速度 m/s + 偏航角速度 rad/s（vcu_bridge 换算成前轮转角）
  /cmd_brake           std_msgs/Int8         1 = 请求制动（vcu_bridge 拼进 0x1800105 B4-B5）
  注意：/cmd_brake 需要新版 vcu_bridge 才有订阅者；没有时脚本会打 WARN，制动不会生效。

【用法】
  python skidpad.py _dry_run:=true                 # 只打印计划 + 自检，不动车、不发 /cmd_vel
  python skidpad.py _speed:=0.5                    # 正常跑（要求 AS_State==2）
  python skidpad.py _require_as:=false             # 台架：不等 AS 状态
  python skidpad.py _auto_steer_sign:=false _steer_sign:=-1   # 已人工确认转向符号时
  python skidpad.py _require_as:=false _auto_steer_sign:=false _bench_stop_after:=3
                                                   # 架起车：只跑 3 m 直道 -> 制动 -> 退出码 0

【摆车要求（规则 D 6.6.6 / D 6.4.4）】
  车头停在起跑线前 15 m，车身垂直于两圆心连线（即沿"切入方向"），
  本脚本从当前车位开始：直行 straight_in(默认 16 m) 后开始右转。
  入口直道按"车头 15 m + 车头到本脚本起点约 1 m"取 16 m，现场可卷尺量后
  用 _straight_in:=xx 微调。

【判据（台架/场地逐项核对）】
  * 日志 "[skid] 陀螺零偏估计 ..." —— 车静止时数值应在 ±0.01 rad/s 以内
  * 日志 "[skid] 转向符号探测 ..." —— 探测段实测角速度符号决定 steer_sign
  * 直线段：psi 应保持在 ±2° 内
  * 圆段：w_meas 应稳定在 ±v/R（0.5 m/s 时 0.0548 rad/s），yawacc 单调增/减
  * 结束时 yawacc ≈ ∓720°，/cmd_brake=1 后 2 s 内实测速度应到 0

【2026-11-11 按车端实际代码适配（不改车端）】
  * 车端 vcu_bridge._d2s() 仍把 angular.z 直接换成 atan(L*ω/v) 写进 CAN B2-3，
    而 CAN B2-3 被当【方向盘角 θ0】解释（CAN = θ0*100）⇒ 本脚本先把期望曲率
    反解成 θ0 再反算 angular.z（设计公式见 mem:steering_geometry；
    `~steer_model` 可切 design/linear）。
  * 车端 _d2s 的夹钳是 ~max_steer_angle=75（方向盘角）；本脚本默认从
    /vcu_bridge/{wheelbase,max_steer_angle} 读同一组参数，保证换算一致。
  * IMU 驱动不在 /opt/start.sh 里：跑之前先 roslaunch serial_imu imu_msg.launch。

py2.7 / py3 兼容；纯 LF。
"""

from __future__ import print_function

import math
import os
import sys
import threading
import time

import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32, Int8, String

# 同目录共用执行层（转矩闭环 + 转向机反解 + 新旧接口）
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from drive_core import DriveCore


# ============================================================================
# 默认参数 —— 全部可用 ROS 私参（_name:=value）覆盖，改文件不是必须的
# ============================================================================
DEFAULTS = {
    # --- 赛道几何（规则 D 6.4.1）---
    "radius": 9.125,          # m 中线半径 =(15.25+21.25)/2/2
    "straight_in": 16.0,      # m 入口直道（车头距起跑线 15 m + 车头到起点约 1 m）
    "straight_out": 7.8,      # m 出口直道（规则：计时线后 25 m 内必须停住）
    # --- 速度 ---
    "speed": 0.5,             # m/s 巡航速度（0.5 时 4 圈约 8.7 min；0.8 约 5.5 min）
    "accel": 0.4,             # m/s^2 起步加速
    "decel": 0.6,             # m/s^2 停阶段减速
    # max_w 在下面"闭环增益"组统一给（1.2 rad/s），此处不再重复定义
    # --- 驱动换算（电机 11T -> 车轮 37T，轮径 0.40 m）---
    "gear_teeth_motor": 11.0,
    "gear_teeth_wheel": 37.0,
    "wheel_diameter": 0.40,
    "rpm_scale": 0.0,         # >0 时直接覆盖换算系数（m/s 每 rpm）
    "rpm_signed": False,      # True: 按 S8 解释（>127 视为负数）
    "rpm_sign": 1.0,          # 电机 rpm 正方向 = 车前进？不对就 -1
    "drive_sign": 1.0,        # /cmd_vel 线速度正 = 车前进？不对就 -1
    # --- 转向符号 ---
    # ★ 2026-11-12 实测：θ0(CAN B2-3) 正 = 右转、负 = 左转（与 ROS yaw 正=左 相反）
    #   ⇒ 期望左转(正 yaw) 要发负 θ0，故默认 -1；auto_steer_sign=True 时由入口探测覆盖。
    "steer_sign": -1.0,
    "auto_steer_sign": True,  # 入口直道自动探测一次（0.8 s 小转角，偏离 <0.2 m）
    "probe_after_dist": 2.0,  # m 入口直道走到这里开始探测
    "probe_w": 0.08,          # rad/s 探测用的【期望偏航角速度】
    "probe_time": 0.8,        # s 探测时长
    "probe_min_w": 0.02,      # rad/s 探测判据：实测均值低于它认为无效、回退到 ~steer_sign
    # --- 转向机几何 / 车辆参数（2026-11-11 按车端代码适配）---
    # 车端 _d2s() 把 angular.z 直接换算成 atan(L*w/v) 写 CAN B2-3，而 CAN 被当
    # 【方向盘角 θ0】解释（CAN=θ0*100）⇒ 命令链要先反解转向机：
    #   目标曲率 κ → θ1=atan(L*κ) → θ0=f⁻¹(θ1) → angular.z=(v_cmd/L)*tan(θ0)
    "steer_model": "design",  # design=用设计公式反解；linear=θ0=gain*θ1+zero
    "steer_linear_gain": 2.885,   # linear 模式小角度传动比 dθ0/dθ1
    "steer_zero_deg": -0.4118,    # linear 模式：θ1=0 时的方向盘角（≈直行零位）
    "steer_zero_trim_deg": 0.0,   # 现场标定附加零位补偿（加在 θ0 上）
    "wheelbase": 0.0,         # m；0 = 读 /vcu_bridge/wheelbase（与 _d2s 同一个 L）
    "max_can_deg": 0.0,       # 方向盘角夹钳；0 = 读 /vcu_bridge/max_steer_angle
    # --- 闭环增益 ---
    "k_speed": 0.8,           # 速度环 P
    "k_yaw": 1.0,             # 圆上：期望 ω += k_yaw*(ω_tgt - ω_meas)
    "k_yaw_i": 0.6,           # 圆上：ω 误差积分（吸收转向机模型/装配误差）
    "k_psi": 1.0,             # 直道：期望 ω = k_psi*(0 - psi)
    "max_w": 1.2,             # rad/s 期望偏航角速度上限（再换算成 angular.z）
    "filt_w": 0.35,           # IMU 角速度 EMA 系数
    "filt_v": 0.35,           # 速度 EMA 系数
    # --- 话题 ---
    "imu_topic": "/imu/data",
    "speed_topic": "/vcu_bridge/speed",
    "as_topic": "/vcu_bridge/as_state",
    "cmd_topic": "/cmd_vel",
    "brake_topic": "/cmd_brake",
    # --- 安全 ---
    "require_as": True,       # 要求 AS_State==as_driving 才动（台架用 false）
    "as_driving": 2,
    "as_wait": 30.0,          # s 启动时等 AS_State 的上限
    "input_timeout": 10.0,    # s 等 IMU/速度话题的上限
    "imu_timeout": 0.5,       # s IMU 断流判定
    "speed_timeout": 1.5,     # s 速度话题断流判定（VCU 帧 10 Hz）
    "max_speed_meas": 3.0,    # m/s 实测速度硬上限，超了立即制动退出
    "timeout": 1200.0,        # s 总时长上限（4 圈 0.5 m/s 约 520 s，留足余量）
    "brake_delay": 0.5,       # s 进 STOP 后多久开始请求制动
    "brake_hold": 2.0,        # s 制动保持时间（停稳后才退出，保证"车速=0"与完成重叠）
    "bench_stop_after": 0.0,  # m：台架专用，>0 时入口直道走到这么远就跳到 STOP（架起车时用）
    # --- 运行 ---
    "rate": 20.0,             # Hz 控制频率
    "bias_time": 1.0,         # s 启动静止段时长（用于估计陀螺零偏）
    "log_period": 1.0,        # s 状态日志间隔
    "dry_run": False,
}


def _p(name, default):
    """读 ROS 私参 ~name，缺省用 DEFAULTS[name]."""
    return rospy.get_param("~" + name, default)


def _norm(a):
    """把角度归一化到 (-pi, pi]。"""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a <= -math.pi:
        a += 2.0 * math.pi
    return a


def _clip(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


# ============================================================================
# 转向机几何（2026-11-11 车端核对后的适配；公式见 mem:steering_geometry）
#
# 车端 vcu_bridge._d2s(v, w) 把 w 换算成  atan(L*w/v)  直接写进 CAN 0x1800105 B2-3；
# 而本项目把该字段按【方向盘角 θ0（度），CAN = θ0*100】解释，实际同侧车轮角
#   θ1 = f(θ0)（设计公式，定义域 θ0∈[-190.51,148.27]，值域 θ1∈[-104.75,79.69]）
# 所以命令链必须反着走：
#   目标曲率 κ → θ1 = atan(L*κ) → θ0 = f⁻¹(θ1) → w_cmd = (v_cmd/L)*tan(θ0)
# 这样 _d2s 输出的 θ0 才等于我们要的方向盘角。
# ============================================================================
def theta1_from_theta0(th0_deg):
    """设计公式：方向盘角 θ0(度) -> 同侧车轮角 θ1(度)。"""
    a = 335.0 + 0.3625 * float(th0_deg)
    val = (a * a - 103725.0) / (120.0 * math.sqrt(a * a + 4900.0))
    val = max(-1.0, min(1.0, val))
    return math.degrees(math.atan(a / 70.0) - math.acos(val))


def theta0_from_theta1(th1_deg, lo=-190.51, hi=148.27, iters=60):
    """反解：车轮角 θ1(度) -> 方向盘角 θ0(度)；f 在定义域内严格单调递增，二分。"""
    t = float(th1_deg)
    # 先夹到可达区间，避免二分落在端点外的无意义解
    t = max(theta1_from_theta0(lo), min(theta1_from_theta0(hi), t))
    for _ in range(int(iters)):
        mid = 0.5 * (lo + hi)
        if theta1_from_theta0(mid) < t:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


class SkidpadRunner(object):
    # 阶段（字符串便于日志阅读）
    P_SETTLE       = "SETTLE"        # 静止：估陀螺零偏
    P_STRAIGHT_IN  = "STRAIGHT_IN"   # 入口直道（含转向符号探测）
    P_CIRCLE_R     = "CIRCLE_R"      # 右圆 2 圈（顺时针）
    P_CIRCLE_L     = "CIRCLE_L"      # 左圆 2 圈（逆时针）
    P_STRAIGHT_OUT = "STRAIGHT_OUT"  # 出口直道
    P_STOP         = "STOP"          # 制动停车
    P_DONE         = "DONE"

    def __init__(self):
        rospy.init_node("skidpad", anonymous=False)

        # ---------- 参数 ----------
        for k, v in DEFAULTS.items():
            val = _p(k, v)
            # rosparam 从 yaml/字符串传入时 "false" 会被 bool() 判成 True，显式解析
            # （py2 下 str/unicode 都算字符串，用 ("" 的类, u"" 的类) 兜住）
            if isinstance(v, bool) and isinstance(val, ("".__class__, u"".__class__)):
                val = val.strip().lower() in ("1", "true", "yes", "on")
            setattr(self, k, val)

        self.radius = float(self.radius)
        self.speed = float(self.speed)
        self.rate_hz = float(self.rate)

        # 换算系数（m/s 每 rpm）：v = rpm * pi*D*(齿数电机/齿数车轮)/60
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

        # ---------- 状态（回调线程 <-> 主循环共享）----------
        self._lock = threading.Lock()
        self._imu_stamp = 0.0
        self._speed_stamp = 0.0
        self._wz_raw = 0.0
        self._v_raw = 0.0
        self._as_state = -1

        self._phase = ""
        self._phase_t0 = 0.0
        self._phase_dist = 0.0
        self._v_target = 0.0
        self._wz_f = 0.0
        self._v_f = 0.0
        self._filt_init = False
        self._psi = 0.0          # 归一化航向（rad，相对启动时刻）
        self._yaw_accum = 0.0    # 计圈用：不清零的航向累加（rad）
        self._bias = 0.0         # 陀螺 zero-rate 零偏（rad/s）
        self._bias_sum = 0.0
        self._bias_n = 0
        self._dist = 0.0         # 总里程（m）
        self._ierr_yaw = 0.0     # 圆段偏航角速度误差积分
        self._w_cmd_last = 0.0
        self._last_log = 0.0

        # 转向符号探测状态
        self._probe_done = (not bool(self.auto_steer_sign))
        self._probe_t0 = 0.0
        self._probe_sum = 0.0
        self._probe_n = 0

        # ---------- 收发（执行接口统一走 drive_core）----------
        self.core = DriveCore("skid")
        self._pub_cmd = self.core._pub_cmd
        self._pub_brake = self.core._pub_brake
        self._pub_status = rospy.Publisher("~status", String, queue_size=1, latch=True)
        rospy.Subscriber(self.imu_topic, Imu, self._imu_cb, queue_size=20)
        rospy.Subscriber(self.speed_topic, Float32, self._speed_cb, queue_size=5)
        rospy.Subscriber(self.as_topic, Int8, self._as_cb, queue_size=5)

        rospy.loginfo("[skid] 启动：R=%.3f m 直道 %.1f/%.1f m 速度 %.2f m/s "
                      "换算 %.6f m/s每rpm 自动探测转向符号=%s",
                      self.radius, float(self.straight_in),
                      float(self.straight_out), self.speed, self.rpm_scale,
                      bool(self.auto_steer_sign))

    # ------------------------------------------------------------------
    # 回调
    # ------------------------------------------------------------------
    def _imu_cb(self, msg):
        with self._lock:
            self._wz_raw = float(msg.angular_velocity.z)
            self._imu_stamp = time.time()

    def _speed_cb(self, msg):
        v = self._rpm_to_mps(msg.data)
        with self._lock:
            self._v_raw = v
            self._speed_stamp = time.time()

    def _as_cb(self, msg):
        with self._lock:
            self._as_state = int(msg.data)

    # ------------------------------------------------------------------
    # 换算 / 输出
    # ------------------------------------------------------------------
    def _rpm_to_mps(self, raw):
        """VCU 原始字节（电机 rpm）-> 车速 m/s."""
        rpm = float(raw)
        if self.rpm_signed and rpm > 127.0:
            rpm -= 256.0
        rpm *= float(self.rpm_sign)
        return rpm * self.rpm_scale

    def _publish(self, v, w, brake, ang_is_raw=False):
        """统一执行接口。

        v      : 目标速度 m/s（新接口内部转成转矩闭环；旧接口直接下发速度）
        w      : 目标偏航角速度 rad/s（新接口转成方向盘角 θ0；旧接口经转向机反解）
        brake  : 0/1/None（仅"任务正常结束"才给 1）
        ang_is_raw=True：转向符号探测（新接口发 +probe_theta0_deg；旧接口发 raw angular）
        """
        self.core.v_meas = abs(float(self._v_f))
        self.core.steer_sign = float(self.steer_sign)
        if ang_is_raw:
            if bool(self.core.use_new_iface):
                self.core.publish_probe(float(v))
            else:
                self.core.publish_legacy_raw(float(v), float(w))
        else:
            self.core.publish(float(v), float(w), brake)
        self._w_cmd_last = float(w)

    def _publish_stop_brake(self, hold_s):
        """任务正常结束用：发零 + 请求制动，并压住 hold_s 秒。"""
        n = max(1, int(float(hold_s) * self.rate_hz))
        r = rospy.Rate(self.rate_hz)
        for _ in range(n):
            if rospy.is_shutdown():
                break
            self._publish(0.0, 0.0, 1)
            r.sleep()

    def _status(self, text):
        self._pub_status.publish(String(data=str(text)))
        rospy.loginfo("[skid] phase -> %s", text)

    def _goto(self, phase):
        self._phase = phase
        self._phase_t0 = time.time()
        self._phase_dist = 0.0
        if phase in (self.P_CIRCLE_R, self.P_CIRCLE_L):
            self._yaw_accum = 0.0
        self._status(phase)

    # ------------------------------------------------------------------
    # 启动前置检查
    # ------------------------------------------------------------------
    def _wait_inputs(self):
        t0 = time.time()
        while not rospy.is_shutdown():
            now = time.time()
            with self._lock:
                imu_ok = (self._imu_stamp > 0 and (now - self._imu_stamp) < 1.0)
                spd_ok = (self._speed_stamp > 0 and (now - self._speed_stamp) < 2.0)
            if imu_ok and spd_ok:
                return True
            if (now - t0) > float(self.input_timeout):
                rospy.logerr("[skid] 等输入超时：IMU=%s 速度=%s"
                             "（检查 %s / %s 是否有数据）",
                             imu_ok, spd_ok, self.imu_topic, self.speed_topic)
                rospy.logerr("[skid] 提示：IMU 驱动不在开机自启动里，先手动 "
                             "roslaunch serial_imu imu_msg.launch；"
                             "台架还要注入假 VCU 帧（0x1800202/203/204）")
                return False
            rospy.sleep(0.1)
        return False

    def _wait_as(self):
        if not self.require_as:
            rospy.logwarn("[skid] ~require_as=false（台架模式）：不检查 AS_State")
            return True
        t0 = time.time()
        while not rospy.is_shutdown():
            with self._lock:
                st = self._as_state
            if st == int(self.as_driving):
                return True
            if (time.time() - t0) > float(self.as_wait):
                rospy.logerr("[skid] AS_State=%d（!=%d）超时：vcu_bridge 门控是关的，"
                             "控制帧不会发出去", st, int(self.as_driving))
                return False
            rospy.sleep(0.1)
        return False

    def _warn_brake_availability(self, wait_s=0.8):
        rospy.sleep(wait_s)
        n_sub = self._pub_brake.get_num_connections()
        if n_sub <= 0:
            rospy.logwarn("[skid] /cmd_brake 没有订阅者：车上 vcu_bridge 可能还是旧版，"
                          "制动请求不会生效（停车改由零速请求 + VCU 自己刹）")
        else:
            rospy.loginfo("[skid] /cmd_brake 订阅者=%d（制动可用）", n_sub)

    def _log_plan(self):
        """dry_run：只打印计划与自检结果，不创建控制输出。"""
        scale = self.rpm_scale
        spd = self.speed
        t_straight = float(self.straight_in) / max(spd, 1e-3)
        t_circle = 2.0 * (2.0 * math.pi * self.radius) / max(spd, 1e-3)
        t_total = (float(self.bias_time) + t_straight + 2.0 * t_circle
                   + float(self.straight_out) / max(spd, 1e-3)
                   + float(self.brake_delay) + float(self.brake_hold))
        rospy.loginfo("[skid] ===== 计划（dry_run）=====")
        rospy.loginfo("[skid] 速度 %.2f m/s（rpm≈%.0f）| 换算 %.6f m/s 每 rpm "
                      "（电机 %dT -> 车轮 %dT，轮径 %.2f m）",
                      spd, spd / scale if scale > 0 else 0.0, scale,
                      int(self.gear_teeth_motor), int(self.gear_teeth_wheel),
                      float(self.wheel_diameter))
        rospy.loginfo("[skid] 入口直行 %.1f m (≈%.0f s) -> 右圆 2 圈 (≈%.0f s) "
                      "-> 左圆 2 圈 (≈%.0f s) -> 出口直行 %.1f m (≈%.0f s) "
                      "-> 制动 %.1f+%.1f s；总计 ≈%.0f s (%.1f min)",
                      float(self.straight_in), t_straight, t_circle, t_circle,
                      float(self.straight_out),
                      float(self.straight_out) / max(spd, 1e-3),
                      float(self.brake_delay), float(self.brake_hold),
                      t_total, t_total / 60.0)
        rospy.loginfo("[skid] 符号：rpm_sign=%.0f drive_sign=%.0f steer_sign=%.0f "
                      "auto_steer_sign=%s rpm_signed=%s",
                      float(self.rpm_sign), float(self.drive_sign),
                      float(self.steer_sign), bool(self.auto_steer_sign),
                      bool(self.rpm_signed))
        # 转向机几何自检：R 需要多少轮角/方向盘角；直行零位是多少
        k_c = 1.0 / float(self.radius)
        th1_c = math.degrees(math.atan(float(self.wheelbase) * k_c))
        if self.steer_model == "linear":
            th0_c = float(self.steer_linear_gain) * th1_c + float(self.steer_zero_deg)
            th0_zero = float(self.steer_zero_deg)
        else:
            th0_c = theta0_from_theta1(th1_c)
            th0_zero = theta0_from_theta1(0.0)
        th0_c += float(self.steer_zero_trim_deg)
        th0_zero += float(self.steer_zero_trim_deg)
        rospy.loginfo("[skid] 转向模型=%s：L=%.3f m，R=%.3f m 需轮角 θ1=%.2f° -> "
                      "方向盘角 θ0=%.2f°（CAN≈%d）；直行零位 θ0=%.2f°（CAN≈%d）",
                      self.steer_model, float(self.wheelbase), float(self.radius),
                      th1_c, th0_c, int(round(th0_c * 100.0)),
                      th0_zero, int(round(th0_zero * 100.0)))
        rospy.loginfo("[skid] 执行接口=%s（torque=%s steer=%s brake=%s）；"
                      "转矩 kick=%.0f max=%.0f ff=%.0f+%.1f·v kp=%.0f ki=%.0f",
                      "torque+steer" if bool(self.core.use_new_iface) else "legacy /cmd_vel",
                      self.core.torque_topic, self.core.steer_cmd_topic,
                      self.core.brake_topic, float(self.core.torque_kick),
                      float(self.core.torque_max_cmd), float(self.core.ff_bias),
                      float(self.core.ff_slope), float(self.core.kp_torque),
                      float(self.core.ki_torque))
        rospy.sleep(1.0)
        with self._lock:
            as_st = self._as_state
            imu_age = (time.time() - self._imu_stamp) if self._imu_stamp > 0 else -1.0
            spd_age = (time.time() - self._speed_stamp) if self._speed_stamp > 0 else -1.0
        rospy.loginfo("[skid] 输入：IMU 最近 %.2f s 前；速度 %.2f s 前；AS_State=%d",
                      imu_age, spd_age, as_st)
        rospy.loginfo("[skid] 订阅者：/cmd_vel=%d /cmd_torque=%d /cmd_steer=%d /cmd_brake=%d",
                      self._pub_cmd.get_num_connections(),
                      self.core._pub_torque.get_num_connections(),
                      self.core._pub_steer.get_num_connections(),
                      self._pub_brake.get_num_connections())
        if self._pub_brake.get_num_connections() <= 0:
            rospy.logwarn("[skid] /cmd_brake 无订阅者：制动请求不会生效")
        if bool(self.core.use_new_iface) and self.core._pub_torque.get_num_connections() <= 0:
            rospy.logwarn("[skid] /cmd_torque 无订阅者：车上 vcu_bridge 还不是带"
                          " /cmd_torque+/cmd_steer 的补丁版（本机仿真无妨）")
        if self.require_as and as_st != int(self.as_driving):
            rospy.logwarn("[skid] 当前 AS_State=%d != %d：真跑时会被门控挡住"
                          "（台架可 _require_as:=false）", as_st, int(self.as_driving))
        rospy.loginfo("[skid] dry_run 结束：未发任何 /cmd_vel。")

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
        self._warn_brake_availability()

        self._goto(self.P_SETTLE)
        self._v_target = 0.0
        self._last_log = 0.0
        t_start = time.time()
        last = t_start
        rate = rospy.Rate(self.rate_hz)

        while not rospy.is_shutdown():
            now = time.time()
            dt = _clip(now - last, 0.005, 0.2)
            last = now
            rc = self._step(now, dt, t_start)
            if rc is not None:
                return rc
            rate.sleep()

        # 被外部中断：按设计规则"失败/被杀不刹车"，只断油门
        rospy.logwarn("[skid] 收到 shutdown，断油门（不刹车）后退出（rc=1）")
        self.core.stop_no_brake()
        return 1

    def _step(self, now, dt, t_start):
        # ---------- 取样本 + 安全检查 ----------
        with self._lock:
            wz_raw = self._wz_raw
            v_raw = self._v_raw
            imu_age = (now - self._imu_stamp) if self._imu_stamp > 0 else 1e9
            spd_age = (now - self._speed_stamp) if self._speed_stamp > 0 else 1e9
            as_state = self._as_state

        if imu_age > float(self.imu_timeout):
            return self._abort("IMU 断流 %.2f s" % imu_age)
        if spd_age > float(self.speed_timeout):
            return self._abort("速度话题断流 %.2f s" % spd_age)
        if self.require_as and as_state != int(self.as_driving):
            return self._abort("AS_State=%d != %d" % (as_state, int(self.as_driving)))
        if float(self.timeout) > 0.0 and (now - t_start) > float(self.timeout):
            return self._abort("总时长超时 %.0f s" % float(self.timeout))

        # ---------- 滤波 + 航向/里程积分 ----------
        if not self._filt_init:
            self._wz_f = wz_raw
            self._v_f = v_raw
            self._filt_init = True
        else:
            self._wz_f += float(self.filt_w) * (wz_raw - self._wz_f)
            self._v_f += float(self.filt_v) * (v_raw - self._v_f)

        if abs(self._v_f) > float(self.max_speed_meas):
            return self._abort("实测速度 %.2f m/s 超上限 %.1f"
                               % (self._v_f, float(self.max_speed_meas)))

        # psi：归一化航向（直道保持用）；yaw_accum：不清零的累计（计圈用）
        self._psi = _norm(self._psi + (self._wz_f - self._bias) * dt)
        self._yaw_accum += (self._wz_f - self._bias) * dt
        self._dist += self._v_f * dt
        self._phase_dist += self._v_f * dt

        self._log_status(now)

        # ---------- 分阶段 ----------
        ph = self._phase
        if ph == self.P_SETTLE:
            return self._step_settle(now, wz_raw)
        if ph == self.P_STRAIGHT_IN:
            return self._step_straight_in(now, dt)
        if ph == self.P_CIRCLE_R:
            return self._step_circle(now, dt, -1.0)
        if ph == self.P_CIRCLE_L:
            return self._step_circle(now, dt, +1.0)
        if ph == self.P_STRAIGHT_OUT:
            return self._step_straight_out(now, dt)
        if ph == self.P_STOP:
            return self._step_stop(now, dt)
        return self._abort("未知阶段 %s" % ph)

    # ------------------------------------------------------------------
    # 各阶段
    # ------------------------------------------------------------------
    def _step_settle(self, now, wz_raw):
        """静止段：发零、累加陀螺样本用于估计 zero-rate 零偏。"""
        self._publish(0.0, 0.0, 0)
        self._bias_sum += wz_raw
        self._bias_n += 1
        if (now - self._phase_t0) >= float(self.bias_time):
            if self._bias_n > 0:
                self._bias = self._bias_sum / float(self._bias_n)
            # 零偏修正从这一刻才生效，航向积分从 0 重新开始
            self._psi = 0.0
            self._yaw_accum = 0.0
            self._ierr_yaw = 0.0
            rospy.loginfo("[skid] 陀螺零偏估计 %+.5f rad/s（%d 样本，%.1f s）",
                          self._bias, self._bias_n, float(self.bias_time))
            if abs(self._bias) > 0.02:
                rospy.logwarn("[skid] 零偏 |%.4f| > 0.02 rad/s：启动时车可能不静止，"
                              "或 IMU 高动态/振动 —— 计圈可能偏", self._bias)
            self._goto(self.P_STRAIGHT_IN)
        return None

    def _step_straight_in(self, now, dt):
        v_tgt = self._ramp_up(dt)
        # 转向符号探测（只做一次，在入口直道 probe_after_dist 处）
        if not self._probe_done:
            if self._phase_dist >= float(self.probe_after_dist):
                if self._probe_t0 <= 0.0:
                    self._probe_t0 = now
                    self._probe_sum = 0.0
                    self._probe_n = 0
                    rospy.loginfo("[skid] 开始转向符号探测：新接口 θ0=%+.1f° / "
                                  "旧接口 w=%+.2f rad/s，持续 %.1f s",
                                  float(self.core.probe_theta0_deg),
                                  float(self.probe_w), float(self.probe_time))
                el = now - self._probe_t0
                if el < float(self.probe_time):
                    # 探测（都不乘 steer_sign）：新接口直接发 +probe_theta0_deg；
                    # 旧接口把 probe_w 当 raw angular 发。用陀螺实测符号定 steer_sign。
                    self._publish(v_tgt, float(self.probe_w), 0, ang_is_raw=True)
                    self._probe_sum += self._wz_f
                    self._probe_n += 1
                    return None
                mean_w = self._probe_sum / float(max(1, self._probe_n))
                if abs(mean_w) < float(self.probe_min_w):
                    rospy.logwarn("[skid] 转向符号探测无效（|w|=%.4f < %.3f rad/s）："
                                  "沿用 ~steer_sign=%.0f", abs(mean_w),
                                  float(self.probe_min_w), float(self.steer_sign))
                else:
                    self.steer_sign = 1.0 if mean_w > 0.0 else -1.0
                    rospy.loginfo("[skid] 转向符号探测：指令 w=%+.2f -> 实测 w=%+.4f "
                                  "=> steer_sign=%+.0f", float(self.probe_w), mean_w,
                                  self.steer_sign)
                self._probe_done = True
                self._probe_t0 = 0.0

        w_des = self._heading_hold()
        self._publish(v_tgt, w_des, 0)
        # 台架专用：架起车时陀螺没有偏航角速度（测不了转弯），只验"直行 -> 制动 -> 退出"
        if float(self.bench_stop_after) > 0.0 and self._phase_dist >= float(self.bench_stop_after):
            rospy.loginfo("[skid] 台架 bench_stop_after=%.1f m 到达，直接进 STOP",
                          float(self.bench_stop_after))
            self._goto(self.P_STOP)
            return None
        if self._phase_dist >= float(self.straight_in):
            rospy.loginfo("[skid] 入口直道 %.2f m 完成，开始右圆 2 圈",
                          self._phase_dist)
            self._goto(self.P_CIRCLE_R)
        return None

    def _step_circle(self, now, dt, sign):
        """sign = -1 顺时针（右圆）, +1 逆时针（左圆）。"""
        self._ramp_up(dt)
        v_use = abs(self._v_f) if abs(self._v_f) > 1e-3 else float(self._v_target)
        w_tgt = float(sign) * (v_use / self.radius)          # 目标偏航角速度 ω = v/R
        w_meas = self._wz_f - self._bias
        err = w_tgt - w_meas
        self._ierr_yaw = _clip(self._ierr_yaw + float(self.k_yaw_i) * err * dt,
                               -0.5, 0.5)
        w_des = w_tgt + float(self.k_yaw) * err + self._ierr_yaw
        self._publish(float(self._v_target), w_des, 0)

        # 计圈：累计航向达到 -720°（右）/ +720°（左）
        target = 2.0 * 2.0 * math.pi
        if sign < 0.0 and self._yaw_accum <= -target:
            rospy.loginfo("[skid] 右圆 2 圈完成：yawacc=%.1f°",
                          math.degrees(self._yaw_accum))
            self._goto(self.P_CIRCLE_L)
        elif sign > 0.0 and self._yaw_accum >= target:
            rospy.loginfo("[skid] 左圆 2 圈完成：yawacc=%.1f°",
                          math.degrees(self._yaw_accum))
            self._goto(self.P_STRAIGHT_OUT)
        return None

    def _step_straight_out(self, now, dt):
        self._ramp_up(dt)
        w_des = self._heading_hold()
        self._publish(float(self._v_target), w_des, 0)
        if self._phase_dist >= float(self.straight_out):
            rospy.loginfo("[skid] 出口直道 %.2f m 完成，开始制动",
                          self._phase_dist)
            self._goto(self.P_STOP)
        return None

    def _step_stop(self, now, dt):
        el = now - self._phase_t0
        # 先把目标速度按 decel 收到 0（无主动减速，靠 T=0 滑行 + 刹车收尾）
        self._v_target = max(0.0, float(self._v_target) - float(self.decel) * dt)
        w_des = self._heading_hold()
        brake = 1 if el >= float(self.brake_delay) else 0
        self._publish(float(self._v_target), w_des, brake)
        if brake and el >= (float(self.brake_delay) + float(self.brake_hold)):
            rospy.loginfo("[skid] 停车完成（制动保持 %.1f s），退出码 0",
                          float(self.brake_hold))
            self._publish(0.0, 0.0, 1)
            return 0
        return None

    # ------------------------------------------------------------------
    # 辅助控制
    # ------------------------------------------------------------------
    def _ramp_up(self, dt):
        if float(self._v_target) < self.speed:
            self._v_target = min(self.speed,
                                 float(self._v_target) + float(self.accel) * dt)
        return float(self._v_target)

    def _speed_loop(self, v_tgt):
        """速度环：指令 = 前馈 + P 修正（实测 = 电机 rpm 换算的车速）。"""
        if v_tgt <= 1e-6:
            return 0.0
        err = float(v_tgt) - float(self._v_f)
        v_cmd = float(v_tgt) + float(self.k_speed) * err
        hi = max(float(v_tgt) * 1.5, float(v_tgt) + 0.05)
        return _clip(v_cmd, 0.0, hi)

    def _heading_hold(self):
        """直道：把归一化航向拉回 0；返回【期望偏航角速度】rad/s（还要换 angular.z）。"""
        err = _norm(0.0 - self._psi)
        w_des = float(self.k_psi) * err
        return _clip(w_des, -float(self.max_w), float(self.max_w))

    def _w_cmd_from_w_des(self, w_des, v_meas, v_cmd):
        """期望偏航角速度 -> vcu_bridge 要的 angular.z（含转向机反解）。

        车端链路：_d2s(v, ω) 把 ω 换成 atan(L·ω/v) 直接写 CAN B2-3，
                  而 CAN B2-3 被当【方向盘角 θ0】解释（CAN = θ0*100）。
        所以：
          κ  = w_des / v_meas                 # 期望曲率
          θ1 = atan(L·κ)                      # 期望的同侧车轮角
          θ0 = f⁻¹(θ1)                        # 设计公式反解出的方向盘角
          angular.z = (v_cmd/L)·tan(θ0)       # 让 _d2s 正好输出 θ0
        参数 steer_model=linear 时用线性近似 θ0 = gain*θ1 + zero（小角度等效）。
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

    def _log_status(self, now):
        if (now - self._last_log) < float(self.log_period):
            return
        self._last_log = now
        rpm = 0.0
        if self.rpm_scale > 0.0:
            rpm = self._v_f / self.rpm_scale
        rospy.loginfo("[skid] %-11s | v=%.2f (tgt %.2f, rpm≈%.0f) | T=%.0f θ0=%+.1f° | "
                      "psi=%+.1f° yawacc=%+.1f° | w_cmd=%+.3f w_meas=%+.3f | dist=%.1f/%.1f m",
                      self._phase, self._v_f, float(self._v_target), rpm,
                      float(self.core.torque_last), float(self.core.theta0_last),
                      math.degrees(self._psi), math.degrees(self._yaw_accum),
                      self._w_cmd_last, self._wz_f - self._bias,
                      self._phase_dist, self._dist)

    def _abort(self, why):
        rospy.logerr("[skid] ABORT: %s —— 只断油门（失败不刹车，按设计规则），rc=1", why)
        self.core.stop_no_brake()
        return 1


def main():
    try:
        runner = SkidpadRunner()
    except rospy.ROSInterruptException:
        return 1
    rc = runner.run()
    rospy.loginfo("[skid] exit rc=%d", rc)
    return rc


if __name__ == "__main__":
    sys.exit(main())
