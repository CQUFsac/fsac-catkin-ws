#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""teach_record.py — 八字绕环"人工示教"录制：IMU 角速度 + 电机转速 + 实测转角

【这条链路是什么】
  1) 人用【手动模式】按规则把车开一遍（入口 15 m -> 右圆 2 圈 -> 左圆 2 圈 -> 出口停住）；
  2) 本脚本按固定频率把运动学量写进 CSV；
  3) teach_replay.py 读这份 CSV，按"曲率-里程"剖面把车再开一遍。

【为什么只记这些就够】
  由 (wz, v) 可以反解出路径形状，不需要位置/全局定位：
     曲率  kappa(t) = wz(t) / v(t)        # 走线形状，与速度无关
     里程  s(t)     = ∫ v(t) dt           # 标量积分，无航向漂移问题
  回放时按 kappa(s) 查表走线即可（见 teach_replay.py 的说明）。

【记录内容（CSV，一行一次采样）】
  t           ROS 时间（秒；回放只用相对时间）
  wz          IMU angular_velocity.z（rad/s；IMU z 轴向上时 = 偏航角速度）
  v_mps       电机转速换算的车速（m/s）
  rpm_raw     VCU 0x1800203 B0 原始字节（留着事后改换算系数重算）
  steer_deg   VCU 0x1800204 B2 Steer_Angle_Real（×0.1°，用于符号/诊断，不参与回放）
  as_state    /vcu_bridge/as_state（仅记录；示教时通常是手动模式 6 或 0）

【用法】
  python teach_record.py _out_file:=/home/agilex/teach_skidpad.csv
  # 然后开始人工驾驶；开完把车停稳，Ctrl-C。
  # 终端会打印校验摘要（时长/里程/净航向/累计转角/v 范围），先看它像不像一次合格的 4 圈。

【参数】
  ~out_file     输出 CSV（默认 /tmp/teach_skidpad.csv）
  ~rate         采样频率 Hz（默认 50）
  ~rpm_scale    >0 时直接覆盖换算系数（m/s 每 rpm）
  ~gear_teeth_motor / ~gear_teeth_wheel / ~wheel_diameter   电机 11T -> 车轮 37T，轮径 0.40 m
  ~rpm_signed   原始字节是否按 S8 解释（默认 False=U8）
  ~rpm_sign     电机 rpm 正方向 = 车前进？（不对就 -1）
  ~wheelbase    m；0 = 读 /vcu_bridge/wheelbase（录制摘要里的转向机几何核对用）
  ~imu_topic / ~speed_topic / ~steer_topic / ~as_topic     话题（默认 /imu/data 等）
  ~stale_imu / ~stale_speed   超过这个秒数没更新就不写这一拍（默认 0.5 / 1.5）

【2026-11-11 按车端实际代码适配（不改车端）】
  * 车端 vcu_bridge 把 CAN 0x1800105 B2-3 当【方向盘角 θ0】解释（CAN=θ0*100），
    而 /vcu_bridge/steer_angle 是 VCU 回传的 Steer_Angle_Real（同为 θ0 量纲）⇒
    本脚本把 steer_deg 按 θ0 记录，并在摘要里用设计公式 f⁻¹ 做一次几何核对：
    残差小说明"设计公式 = 实际转向机"，回放可以直接按公式反解；残差大则回放
    要改用 linear 模式或现场标定（见 teach_replay.py 的 ~steer_model）。
  * IMU 驱动不在 /opt/start.sh 里：跑之前先 roslaunch serial_imu imu_msg.launch。

py2.7 / py3 兼容；纯 LF。
"""

from __future__ import print_function

import math
import sys

import rospy
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32, Int8


DEFAULTS = {
    "out_file": "/tmp/teach_skidpad.csv",
    "rate": 50.0,
    # 电机 11T -> 车轮 37T，轮径 0.40 m；v = rpm * pi*D*(齿电机/齿车轮)/60
    "gear_teeth_motor": 11.0,
    "gear_teeth_wheel": 37.0,
    "wheel_diameter": 0.40,
    "rpm_scale": 0.0,
    "rpm_signed": False,
    "rpm_sign": 1.0,
    "wheelbase": 0.0,         # m；0 = 读 /vcu_bridge/wheelbase（摘要里的几何核对用）
    "imu_topic": "/imu/data",
    "speed_topic": "/vcu_bridge/speed",
    "steer_topic": "/vcu_bridge/steer_angle",
    "as_topic": "/vcu_bridge/as_state",
    "stale_imu": 0.5,
    "stale_speed": 1.5,
}


def _p(name, default):
    return rospy.get_param("~" + name, default)


# ---- 转向机几何（与 mem:steering_geometry 一致，仅用于录制摘要的核对照）----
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


class TeachRecorder(object):
    def __init__(self):
        rospy.init_node("teach_record", anonymous=False)

        for k, v in DEFAULTS.items():
            val = _p(k, v)
            if isinstance(v, bool) and isinstance(val, ("".__class__, u"".__class__)):
                val = val.strip().lower() in ("1", "true", "yes", "on")
            setattr(self, k, val)

        if float(self.rpm_scale) > 0.0:
            self.rpm_scale = float(self.rpm_scale)
        else:
            self.rpm_scale = (math.pi * float(self.wheel_diameter)
                              * float(self.gear_teeth_motor)
                              / (float(self.gear_teeth_wheel) * 60.0))

        if float(self.wheelbase) <= 0.0:
            self.wheelbase = float(rospy.get_param("/vcu_bridge/wheelbase", 1.55))
        self.wheelbase = max(0.2, float(self.wheelbase))

        # 最新样本
        self._wz = 0.0
        self._wz_stamp = -1.0
        self._rpm_raw = 0.0
        self._v = 0.0
        self._spd_stamp = -1.0
        self._steer = 0.0
        self._as = -1

        # 已写行（内存里保留一份，退出时算摘要）
        self._rows = []
        self._skipped = 0
        self._t0 = None
        self._t_end = None
        self._closed = False

        self._fh = open(self.out_file, "w")
        self._fh.write("# teach_record v1 | rpm_scale=%.9f | rpm_signed=%s | rpm_sign=%.1f\n"
                       % (self.rpm_scale, bool(self.rpm_signed), float(self.rpm_sign)))
        self._fh.write("# columns: t,wz,v_mps,rpm_raw,steer_deg,as_state\n")
        self._fh.flush()

        rospy.Subscriber(self.imu_topic, Imu, self._imu_cb, queue_size=20)
        rospy.Subscriber(self.speed_topic, Float32, self._speed_cb, queue_size=5)
        rospy.Subscriber(self.steer_topic, Float32, self._steer_cb, queue_size=5)
        rospy.Subscriber(self.as_topic, Int8, self._as_cb, queue_size=5)

        self._timer = rospy.Timer(rospy.Duration(1.0 / float(self.rate)), self._tick)
        rospy.on_shutdown(self.finish)

        rospy.loginfo("[rec] 开始录制 -> %s | 采样 %.1f Hz | 换算 %.6f m/s 每 rpm",
                      self.out_file, float(self.rate), self.rpm_scale)
        rospy.loginfo("[rec] 若 /imu/data 无数据：IMU 驱动不在开机自启动里，先 "
                      "roslaunch serial_imu imu_msg.launch；示教请用【手动模式】")

    # ------------------------------------------------------------------
    def _imu_cb(self, msg):
        self._wz = float(msg.angular_velocity.z)
        self._wz_stamp = rospy.get_time()

    def _speed_cb(self, msg):
        rpm = float(msg.data)
        if self.rpm_signed and rpm > 127.0:
            rpm -= 256.0
        rpm *= float(self.rpm_sign)
        self._rpm_raw = float(msg.data)
        self._v = rpm * self.rpm_scale
        self._spd_stamp = rospy.get_time()

    def _steer_cb(self, msg):
        self._steer = float(msg.data)

    def _as_cb(self, msg):
        self._as = int(msg.data)

    # ------------------------------------------------------------------
    def _tick(self, _evt):
        if self._closed:
            return
        now = rospy.get_time()
        if self._t0 is None:
            self._t0 = now
        imu_age = (now - self._wz_stamp) if self._wz_stamp >= 0 else 1e9
        spd_age = (now - self._spd_stamp) if self._spd_stamp >= 0 else 1e9
        if imu_age > float(self.stale_imu) or spd_age > float(self.stale_speed):
            self._skipped += 1
            return
        self._t_end = now
        t = now - self._t0
        line = "%.6f,%.6f,%.6f,%.1f,%.6f,%d\n" % (
            t, self._wz, self._v, self._rpm_raw, self._steer, self._as)
        self._fh.write(line)
        self._rows.append((t, self._wz, self._v, self._steer, self._as))
        if len(self._rows) % 500 == 0:
            self._fh.flush()
            rospy.loginfo("[rec] %d 行 (%.1f s)", len(self._rows), t)

    # ------------------------------------------------------------------
    def finish(self):
        if self._closed:
            return
        self._closed = True
        try:
            self._fh.flush()
            self._fh.close()
        except Exception:
            pass
        self._summary()

    def _summary(self):
        n = len(self._rows)
        if n < 10:
            rospy.logwarn("[rec] 行数太少(%d)，本次录制基本无效", n)
            return
        dist = 0.0
        yaw = 0.0
        yaw_abs = 0.0
        v_min = 1e9
        v_max = -1e9
        steer_abs_max = 0.0
        dot = 0.0
        for i in range(1, n):
            t0, w0, v0, s0, _ = self._rows[i - 1]
            t1, w1, v1, s1, _ = self._rows[i]
            dt = t1 - t0
            if dt <= 0.0:
                continue
            dist += 0.5 * (v0 + v1) * dt
            yaw += 0.5 * (w0 + w1) * dt
            yaw_abs += abs(0.5 * (w0 + w1) * dt)
            dot += w1 * s1
            v_min = min(v_min, v1)
            v_max = max(v_max, v1)
            steer_abs_max = max(steer_abs_max, abs(s1))
        dur = self._rows[-1][0] - self._rows[0][0]
        rospy.loginfo("[rec] ===== 录制摘要 =====")
        rospy.loginfo("[rec] 行数=%d 跳过=%d 时长=%.1f s 里程=%.2f m",
                      n, self._skipped, dur, dist)
        rospy.loginfo("[rec] 净航向=%.1f°（4 圈右2+左2 应约 0°） 累计转角=%.1f°"
                      "（规则八字应约 1440°）",
                      math.degrees(yaw), math.degrees(yaw_abs))
        rospy.loginfo("[rec] 车速 %.2f..%.2f m/s（均 %.2f）；|steer| 最大 %.1f°",
                      v_min, v_max, dist / dur if dur > 0 else 0.0, steer_abs_max)
        if abs(dot) > 1e-6:
            rospy.loginfo("[rec] steer/ω 符号关系：%s（|Σω·steer|=%.3f）",
                          "同号" if dot > 0 else "反号", abs(dot))
        # 转向机几何核对：把录制到的 θ0(steer_deg) 与运动学 θ1=atan(L*wz/v) 对照，
        # 残差 = θ0_recorded - f⁻¹(θ1_kinematic)。残差小 ⇒ 设计公式与实际一致。
        res = []
        for i in range(1, n):
            _t0, w0, v0, _s0, _ = self._rows[i - 1]
            _t1, w1, v1, s1, _ = self._rows[i]
            vv = 0.5 * (v0 + v1)
            ww = 0.5 * (w0 + w1)
            if vv < 0.10:
                continue
            th1 = math.degrees(math.atan(float(self.wheelbase) * ww / vv))
            res.append(s1 - theta0_from_theta1(th1))
        if res:
            res.sort()
            med = res[len(res) // 2]
            rms = math.sqrt(sum(r * r for r in res) / float(len(res)))
            rospy.loginfo("[rec] 转向机几何核对（L=%.2f m）：模型残差 中位数 %+.2f°，"
                          "RMS %.2f°（|残差|>5° 说明实际转向机与设计公式不符，"
                          "回放应改用 ~steer_model:=linear 或现场标定）",
                          float(self.wheelbase), med, rms)
        rospy.loginfo("[rec] 文件：%s", self.out_file)
        rospy.loginfo("[rec] 校验：里程应≈253 m、累计转角≈1440°、净航向≈0；"
                      "不满足就别用这份录制跑回放")


def main():
    try:
        TeachRecorder()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
