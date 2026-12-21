#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""track_cmd.py — 高速循迹（任务 3）执行层：BEV 中线 -> 转矩 + 方向盘角

为什么要这个文件（车端实测语义，见 mem:skidpad / mem:steering_geometry）：
  * 0x1800105 B0-1 由 VCU 当【转矩】解释：任务侧 linear.x 数值就是转矩值
    （×100 进 S16；台架约 30 才转、地面约 150 才动、任务侧上限 327.67）。
    ⇒ yolo_trt_cone_follower 原来发的 linear.x=0.3~1.5（m/s 语义）在转矩
      语义下等于几乎不出力，不能再用它直接驱动任务 3。
  * 0x1800105 B2-3 = 【方向盘角 θ0(度)】（CAN = θ0×100），不是前轮角；
    同侧车轮角 θ1 = f(θ0)（转向机设计公式），因此这里做 θ1->θ0 反解。
  * 不能主动减速：只能 T=0 滑行；刹车只用于"任务正常结束"（由 task_manager 发
    /cmd_brake，本节点只在刹车期间把转矩/转角归零）。

与本任务 1 的 accel_cmd.py 对称（同一套车端接口）：
  感知 = high_speed_tracking 包（逆透视 BEV，输出米制中线）
  执行 = 本节点：/skidpad/cmd_torque (Float32) + /skidpad/cmd_steer (Float32, θ0°)

输入：
  /high_speed_tracking/centerline  (geometry_msgs/PolygonStamped)
      point.x = 车辆前方距离(m)，point.y = 左侧为正(m)，z=0；
      原点 = 标定近排左右点中点（high_speed_tracking/config/homography.yaml）。
输出：
  /skidpad/cmd_torque  Float32  转矩（任务侧 linear.x 语义）
  /skidpad/cmd_steer   Float32  方向盘角 θ0（度）
  /yolo_trt_cone_follower/run_finished  Bool(latch)  完成信号
      —— 沿用 task_manager 对任务 1/3 的完成判据（它订阅的就是这个话题），
         所以 task_manager 的完成判据不需要改。

控制律：
  横向：在 BEV 中线上按前视距离 lookahead_m 取三个点 -> 三点曲率 κ（带符号）
        -> 同侧车轮角 θ1 = atan(L·κ) -> θ0 = f⁻¹(θ1)（design|linear 两种模型）
  纵向：初版恒定转矩 ~torque（`~use_speed_loop` 预留：等 /vcu_bridge/speed 有数
        再做 kick/滑行/PI 闭环；现在无高压时轮速恒 0，闭环没有意义）
  安全：任务号≠3 / 中线超时 / 刹车请求 -> T=0、θ0=0（不刹车）
  完成：此前正常循迹过 + 连续丢线 >= ~run_finished_lost_ticks -> 发一次完成信号

py2.7 / py3 兼容；纯 LF。
"""

from __future__ import print_function

import math

import rospy
from geometry_msgs.msg import PolygonStamped
from std_msgs.msg import Bool, Float32, Int8, String


# ---------------------------------------------------------------------------
# 转向机设计公式（与 mem:steering_geometry 保持一致）
# ---------------------------------------------------------------------------
def theta1_from_theta0(th0_deg):
    """方向盘角 θ0(度) -> 同侧车轮角 θ1(度)。"""
    a = 335.0 + 0.3625 * float(th0_deg)
    val = (a * a - 103725.0) / (120.0 * math.sqrt(a * a + 4900.0))
    val = max(-1.0, min(1.0, val))
    return math.degrees(math.atan(a / 70.0) - math.acos(val))


def theta0_from_theta1(th1_deg, lo=-190.51, hi=148.27, iters=60):
    """车轮角 θ1(度) -> 方向盘角 θ0(度)，二分反解（该区间内严格单调）。"""
    t = max(theta1_from_theta0(lo), min(theta1_from_theta0(hi), float(th1_deg)))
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


def _num_param(name, default, cast=float):
    """rosparam 可能是字符串；bool 型见 _bool_param。"""
    v = rospy.get_param(name, default)
    try:
        return cast(v)
    except (TypeError, ValueError):
        return cast(default)


def _bool_param(name, default):
    """字符串 "false" 不能直接 bool()（bool("false") == True）。"""
    v = rospy.get_param(name, default)
    if isinstance(v, ("".__class__, u"".__class__)):
        return v.strip().lower() not in ("0", "false", "no", "off", "")
    return bool(v)


# ---------------------------------------------------------------------------
# 纯几何（可离线单测）
# ---------------------------------------------------------------------------
def sort_points(points):
    """按前方距离 x 升序；返回 [(x, y), ...]。"""
    pts = [(float(p[0]), float(p[1])) for p in points]
    pts.sort(key=lambda p: p[0])
    return pts


def interp_y_at(points, x):
    """在按 x 升序的点列上线性插值取 y；x 越界返回 None。"""
    if not points or x < points[0][0] - 1e-9 or x > points[-1][0] + 1e-9:
        return None
    for i in range(1, len(points)):
        x0, y0 = points[i - 1]
        x1, y1 = points[i]
        if x <= x1:
            if abs(x1 - x0) < 1e-9:
                return y1
            r = (x - x0) / (x1 - x0)
            return y0 + (y1 - y0) * r
    return points[-1][1]


def curvature_from_three(p1, p2, p3):
    """三点（x 前方, y 左正）带符号曲率；左转为正（与 ROS 偏航率同号）。

    公式：κ = 2·cross / (a·b·c)，cross = (p2-p1)×(p3-p1) 的 z 分量。
    """
    x1, y1 = p1
    x2, y2 = p2
    x3, y3 = p3
    cross = (x2 - x1) * (y3 - y1) - (y2 - y1) * (x3 - x1)
    a = math.hypot(x2 - x1, y2 - y1)
    b = math.hypot(x3 - x2, y3 - y2)
    c = math.hypot(x1 - x3, y1 - y3)
    if a < 1e-6 or b < 1e-6 or c < 1e-6:
        return 0.0
    return 2.0 * cross / (a * b * c)


def theta0_for_curvature(kappa, wheelbase, steer_model="design",
                         gain=2.885, zero_deg=-0.4118,
                         trim_deg=0.0, max_can_deg=75.0):
    """期望曲率 κ -> 方向盘角 θ0（度，已夹 ±max_can_deg）。"""
    th1 = math.degrees(math.atan(float(wheelbase) * float(kappa)))
    if str(steer_model).strip().lower() == "linear":
        th0 = float(gain) * th1 + float(zero_deg)
    else:
        th0 = theta0_from_theta1(th1)
    th0 += float(trim_deg)
    return _clip(th0, -float(max_can_deg), float(max_can_deg))


# ---------------------------------------------------------------------------
class TrackCmd(object):
    def __init__(self):
        rospy.init_node("track_cmd", log_level=rospy.INFO)

        # ---- 纵向（转矩）----
        self.torque = _num_param("~torque", 150.0)
        self.torque_max = _num_param("~torque_max", 327.0)
        self.use_speed_loop = _bool_param("~use_speed_loop", False)
        self.v_target = _num_param("~v_target", 0.5)
        self.v_move = _num_param("~v_move", 0.03)
        self.rpm_to_mps = _num_param("~rpm_to_mps", 0.00622658)
        self.speed_topic = rospy.get_param("~speed_topic", "/vcu_bridge/speed")
        # 速度闭环预留参数（use_speed_loop=True 才用）
        self.torque_kick = _num_param("~torque_kick", 180.0)
        self.ff_bias = _num_param("~ff_bias", 180.0)
        self.kp_torque = _num_param("~kp_torque", 200.0)
        self.ki_torque = _num_param("~ki_torque", 60.0)

        # ---- 横向（BEV 中线）----
        self.lookahead_m = max(_num_param("~lookahead_m", 1.5), 0.3)
        self.min_lookahead_m = max(_num_param("~min_lookahead_m", 0.6), 0.1)
        self.origin_offset_x = _num_param("~origin_offset_x", 0.0)
        self.steer_sign = _num_param("~steer_sign", 1.0)
        self.steer_model = str(rospy.get_param("~steer_model", "design")).strip().lower()
        self.steer_linear_gain = _num_param("~steer_linear_gain", 2.885)
        self.steer_zero_deg = _num_param("~steer_zero_deg", -0.4118)
        self.steer_zero_trim_deg = _num_param("~steer_zero_trim_deg", 0.0)

        # 车辆参数：0 = 从 vcu_bridge 全局参数读（保证与它的夹钳一致）
        self.wheelbase = _num_param("~wheelbase", 0.0)
        if self.wheelbase <= 0.0:
            self.wheelbase = float(rospy.get_param("/vcu_bridge/wheelbase", 1.55))
        self.wheelbase = max(0.2, self.wheelbase)
        self.max_can_deg = _num_param("~max_can_deg", 0.0)
        if self.max_can_deg <= 0.0:
            self.max_can_deg = float(
                rospy.get_param("/vcu_bridge/max_steer_angle", 75.0))
        self.max_can_deg = max(5.0, self.max_can_deg)

        # ---- 安全 / 完成判据 ----
        self.centerline_timeout = _num_param("~centerline_timeout", 0.3)
        self.run_finished_enable = _bool_param("~run_finished_enable", True)
        self.dry_run = _bool_param("~dry_run", False)
        self.publish_rate = max(1.0, _num_param("~publish_rate", 20.0))
        # 丢线保护：连续丢线达到该时长（秒）且此前正常循迹过 -> 判"冲线完成"，
        # 发 run_finished，task_manager 按 COMPLETE 处理并走"刹车 -> 停稳 -> TaskFinish"
        # 收尾（与直线加速任务 1 的语义一致，见 task_manager._finish）。
        self.run_finished_lost_s = _num_param("~run_finished_lost_s", 5.0)
        self.run_finished_lost_ticks = int(_num_param(
            "~run_finished_lost_ticks", 0, int))
        if self.run_finished_lost_ticks <= 0:
            self.run_finished_lost_ticks = max(
                1, int(round(float(self.publish_rate) *
                             max(0.0, float(self.run_finished_lost_s)))))

        # ---- 防 orphan 自保（2026-11-11）----
        # vcu_bridge 的 /skidpad/cmd_* 是"新鲜就接管"（0.5 s、不区分发布者）。
        # task_manager 被 kill 而本节点没被清掉时，本节点会继续发转矩/转角。
        # 用 task_manager 的 1 Hz ~status 心跳判活：超时 → 发一次 0 后退出。
        self.tm_status_topic = rospy.get_param(
            "~tm_status_topic", "/task_manager/status")
        self.tm_hb_timeout = _num_param("~tm_heartbeat_timeout", 2.5)
        self._tm_seen = False
        self._tm_stamp = 0.0

        # ---- 话题 ----
        self.active_task_topic = rospy.get_param(
            "~active_task_topic", "/task_manager/active_task")
        self.centerline_topic = rospy.get_param(
            "~centerline_topic", "/high_speed_tracking/centerline")
        self.brake_topic = rospy.get_param("~brake_topic", "/cmd_brake")
        self.torque_topic = rospy.get_param(
            "~torque_topic", "/skidpad/cmd_torque")
        self.steer_topic = rospy.get_param(
            "~steer_topic", "/skidpad/cmd_steer")
        self.run_finished_topic = rospy.get_param(
            "~run_finished_topic", "/yolo_trt_cone_follower/run_finished")

        # ---- 运行状态 ----
        self._task = 0
        self._brake = 0
        self._points = []          # 最近一帧 BEV 中线 [(x, y)]
        self._cent_stamp = 0.0
        self._has_tracked = False
        self._lost_ticks = 0
        self._run_finished = False
        self._v_meas = 0.0
        self._t_int = 0.0
        self._moving = False
        self._last_t = 0.0
        self._last_mode = None

        # ---- 发布 / 订阅 ----
        self._pub_torque = rospy.Publisher(self.torque_topic, Float32, queue_size=1)
        self._pub_steer = rospy.Publisher(self.steer_topic, Float32, queue_size=1)
        self._pub_fin = rospy.Publisher(
            self.run_finished_topic, Bool, queue_size=1, latch=True)
        rospy.Subscriber(self.active_task_topic, Int8, self._on_task, queue_size=2)
        rospy.Subscriber(self.centerline_topic, PolygonStamped,
                         self._on_centerline, queue_size=1)
        rospy.Subscriber(self.brake_topic, Int8, self._on_brake, queue_size=2)
        rospy.Subscriber(self.speed_topic, Float32, self._on_speed, queue_size=2)
        # task_manager 1 Hz 心跳（防 orphan 自保，见文件头）
        rospy.Subscriber(self.tm_status_topic, String,
                         self._on_tm_status, queue_size=2)
        rospy.on_shutdown(self._shutdown)
        self._timer = rospy.Timer(
            rospy.Duration(1.0 / self.publish_rate), self._tick)

        rospy.loginfo(
            "[track] T=%.1f (CAN=%d) loop=%s | lookahead=%.2fm offset=%.2fm "
            "| 转向模型=%s L=%.2fm max_can=%.0f° sign=%+.1f | cent_to=%.2fs "
            "lost=%.1fs(%d ticks) | %.0fHz",
            float(self.torque), int(round(self.torque * 100.0)),
            "speed" if self.use_speed_loop else "const",
            float(self.lookahead_m), float(self.origin_offset_x),
            self.steer_model, float(self.wheelbase), float(self.max_can_deg),
            float(self.steer_sign), float(self.centerline_timeout),
            float(self.run_finished_lost_s),
            int(self.run_finished_lost_ticks), float(self.publish_rate))

    # ------------------------------------------------------------------
    # 回调
    # ------------------------------------------------------------------
    def _on_task(self, msg):
        try:
            tid = int(msg.data)
        except Exception:
            tid = 0
        if tid != self._task:
            rospy.loginfo("[track] task 0x%02X -> 0x%02X", self._task, tid)
            self._task = tid
            if tid != 3:
                # 换任务：清掉本轮的循迹/完成状态（下一轮任务 3 才能重新报完成）
                self._has_tracked = False
                self._lost_ticks = 0
                self._run_finished = False

    def _on_centerline(self, msg):
        points = []
        for p in msg.polygon.points:
            points.append((float(p.x), float(p.y)))
        if points:
            self._points = sort_points(points)
            self._cent_stamp = rospy.Time.now().to_sec()

    def _on_brake(self, msg):
        try:
            self._brake = 1 if int(msg.data) else 0
        except Exception:
            self._brake = 0

    def _on_speed(self, msg):
        # /vcu_bridge/speed = 0x1800203 B0 原始字节（电机 rpm，U8）
        try:
            self._v_meas = abs(float(msg.data)) * self.rpm_to_mps
        except Exception:
            self._v_meas = 0.0

    def _on_tm_status(self, _msg):
        self._tm_seen = True
        self._tm_stamp = rospy.Time.now().to_sec()

    def _shutdown(self):
        """退出前归零（vcu_bridge 0.5s 后也会回退到 /cmd_vel，双保险）。"""
        try:
            self._pub_torque.publish(Float32(data=0.0))
            self._pub_steer.publish(Float32(data=0.0))
        except Exception:
            pass

    # ------------------------------------------------------------------
    # 控制
    # ------------------------------------------------------------------
    def _steering_theta0(self):
        """BEV 中线 -> θ0。返回 (θ0, 调试文本)；无可用中线返回 (None, 原因)。"""
        pts = self._points
        if len(pts) < 2:
            return None, "no_points"
        # 原点在标定近排中点，车控点可能在其后方：x_rel = x + offset
        pts = [(x + self.origin_offset_x, y) for x, y in pts]
        x_max = pts[-1][0]
        if x_max < self.min_lookahead_m:
            return None, "too_close(%.2f<%.2f)" % (x_max, self.min_lookahead_m)
        la = min(self.lookahead_m, x_max)
        x1 = max(0.1, la * 0.35)
        x2 = max(0.2, la * 0.65)
        x3 = la
        if x1 >= x2 or x2 >= x3:
            return None, "bad_geometry"
        y1 = interp_y_at(pts, x1)
        y2 = interp_y_at(pts, x2)
        y3 = interp_y_at(pts, x3)
        if y1 is None or y2 is None or y3 is None:
            return None, "interp_fail"
        kappa = curvature_from_three((x1, y1), (x2, y2), (x3, y3))
        th0 = theta0_for_curvature(
            kappa, self.wheelbase, self.steer_model,
            self.steer_linear_gain, self.steer_zero_deg,
            self.steer_zero_trim_deg, self.max_can_deg)
        th0 *= float(self.steer_sign)
        dbg = "la=%.2f y=%.3f k=%.4f" % (la, y3, kappa)
        return th0, dbg

    def _torque_cmd(self, dt):
        """目标速度 -> 转矩。初版恒定；use_speed_loop 时做 kick/滑行/PI。"""
        if not self.use_speed_loop:
            return _clip(float(self.torque), 0.0, float(self.torque_max))
        v_tgt = float(self.v_target)
        v = float(self._v_meas)
        if v_tgt <= 1e-3:
            self._moving = False
            self._t_int = 0.0
            return 0.0
        if (not self._moving) and v < float(self.v_move):
            self._moving = True
            return _clip(float(self.torque_kick), 0.0, float(self.torque_max))
        if v > v_tgt + 0.25:
            # 不能主动减速，只能断油门滑行
            self._t_int = max(0.0, self._t_int - 300.0 * dt)
            return 0.0
        err = v_tgt - v
        self._t_int += float(self.ki_torque) * err * dt
        self._t_int = _clip(self._t_int, -100.0, 250.0)
        tq = float(self.ff_bias) + float(self.kp_torque) * err + self._t_int
        tq = _clip(tq, 0.0, float(self.torque_max))
        if tq >= float(self.torque_max) and err > 0.0:
            self._t_int = max(0.0, self._t_int - 50.0 * dt)
        return tq

    def _dt(self):
        now = rospy.get_time()
        dt = _clip(now - self._last_t, 0.005, 0.2) if self._last_t > 0.0 else 0.05
        self._last_t = now
        return dt

    # ------------------------------------------------------------------
    # 主循环
    # ------------------------------------------------------------------
    def _tick(self, _event=None):
        now = rospy.Time.now().to_sec()
        # ---- 防 orphan：task_manager 心跳丢失 → 归零并退出 ----
        if self._tm_seen and self.tm_hb_timeout > 0.0:
            if (now - self._tm_stamp) > self.tm_hb_timeout:
                if not self.dry_run:
                    self._pub_torque.publish(Float32(data=0.0))
                    self._pub_steer.publish(Float32(data=0.0))
                rospy.logerr(
                    "[track] task_manager 心跳丢失 >%.1fs —— 归零并退出（防 orphan 接管）",
                    self.tm_hb_timeout)
                rospy.signal_shutdown("task_manager heartbeat lost")
                return
        age = now - self._cent_stamp
        fresh = (self._cent_stamp > 0.0 and
                 self.centerline_timeout > 0.0 and
                 age <= self.centerline_timeout)
        active = (self._task == 3)

        tq = 0.0
        th0 = 0.0
        mode = "idle"
        dbg = ""

        if not active:
            mode = "idle"
        elif self._brake:
            mode = "brake"
        elif not fresh:
            mode = "lost"
        else:
            th0_or_none, dbg = self._steering_theta0()
            if th0_or_none is None:
                mode = "noline(" + str(dbg) + ")"
            else:
                th0 = th0_or_none
                tq = self._torque_cmd(self._dt())
                mode = "drive"

        # 完成判据：任务 3 运行中，此前循迹过，连续丢线超过阈值 -> 发一次完成
        if active and mode != "drive":
            self._lost_ticks += 1
            if (self.run_finished_enable and (not self._run_finished)
                    and self._has_tracked
                    and self._lost_ticks >= self.run_finished_lost_ticks):
                self._run_finished = True
                self._pub_fin.publish(Bool(data=True))
                rospy.loginfo(
                    "[track] run finished: 中线丢失 %d 拍（约 %.1fs，此前已循迹）",
                    self._lost_ticks,
                    self._lost_ticks / max(1.0, self.publish_rate))
        else:
            self._lost_ticks = 0
            if mode == "drive":
                self._has_tracked = True

        if not self.dry_run:
            self._pub_torque.publish(Float32(data=float(tq)))
            self._pub_steer.publish(Float32(data=float(th0)))

        if mode != self._last_mode:
            self._last_mode = mode
            if mode == "drive":
                rospy.loginfo("[track] drive: T=%.1f θ0=%+.2f° (%s)", tq, th0, dbg)
            else:
                rospy.logwarn("[track] %s: T=0 θ0=0", mode)


def main():
    try:
        TrackCmd()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass


if __name__ == "__main__":
    main()
