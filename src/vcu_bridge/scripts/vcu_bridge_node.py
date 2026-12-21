#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
vcu_bridge_node.py — IPC-VCU CAN bridge (FSAC standard V2.4)

Converts /cmd_vel (differential) into CAN 0x1800105 (Ackermann: speed + steer
angle). Manages task state machine (TASK_DOWN → TASK_START → TASK_END).
Monitors all sensors/peripherals and reports IPC_Fault via OR-logic.

Protocol: FSAC V2.4 — CAN 2.0B extended frames (29-bit ID), 500 kbps.
"""

import struct
import socket
import time
import threading
import math
import os
import ctypes
import fcntl
import re
import subprocess

import rospy
from std_msgs.msg import Int8, Int32, Bool, Float32, Header, String
from sensor_msgs.msg import CameraInfo, Imu
from geometry_msgs.msg import Twist

# ScoutStatus optional — only available on Scout chassis
try:
    from scout_msgs.msg import ScoutStatus
    HAS_SCOUT_MSGS = True
except ImportError:
    ScoutStatus = None
    HAS_SCOUT_MSGS = False

# ---------------------------------------------------------------------------
# CAN constants (numeric — Python 2.7 safe)
# ---------------------------------------------------------------------------
PF_CAN          = 29
CAN_RAW         = 1
CAN_MTU         = 16
CAN_EFF_FLAG    = 0x80000000
SIOCGIFINDEX    = 0x8933
CAN_EFF_MASK    = 0x1FFFFFFF

# ---------------------------------------------------------------------------
# FSAC CAN IDs
# ---------------------------------------------------------------------------
# IPC -> VCU
CAN_ID_TASK_DOWN    = 0x1800104   # IPC_Task_Down: task select + Task_ID (event)
CAN_ID_CONTROL      = 0x1800105   # speed/steer/mode/enable  (50Hz)
CAN_ID_IPC_FAULT    = 0x1800106   # IPC_Fault: sensor/device fault (10Hz)

# IPC -> AMI
CAN_ID_AMI_STATUS   = 0x1800402   # vehicle status for AMI display (5Hz)

# VCU -> IPC (per VCU spec, 100ms cycle)
CAN_ID_VEH_INFO     = 0x1800201   # empty frame (placeholder, no data)
CAN_ID_VEH_STATE    = 0x1800202   # AS_State(Byte0) + LV_Voltage(Byte1-2 U16 x0.1V)
CAN_ID_VCU_FAULT    = 0x1800203   # Speed_Wheel(Byte0) + Steer_State(Byte2-3) + ASB_Brake(Byte4)
CAN_ID_GO_SIGNAL    = 0x1800204   # Go_Flag(B0) + EBS(B1) + Steer_Angle(B2) + HV(B3-4) + Fault(B5) + R2D(B6)

DRIVE_MODE_AUTO     = 0x01   # ⚠️ 必须保持 1：2026-11-01 实测发 0 会让 VCU 不再报 AS Driving → 门控关闭 → 一帧不发
CONTROL_ENABLE      = 0x01

# ---------------------------------------------------------------------------
# IPC 故障位 (0x1800106) —— 电平式：判据成立=1，恢复后当拍清零
#   B0 Sensor_Fault（按"最后一次收到消息"判）：
#      0x01 CAMERA  /camera/color/camera_info 超时
#      0x02 LIDAR   保留恒 0（本车无雷达）
#      0x04 IMU     /imu/data 超时
#      0x08 AMI     AMI USB 链路断（ami_bridge 的 ~usb_ok=False）
#      0x10 CAN     VCU 帧（0x1800202/203/204）断流
#      0x20 STORAGE 保留恒 0（未实现）
#   B1 Node_Fault：
#      0x01 SCOUT   保留恒 0（本车无 Scout 底盘）
#      0x02 DARKNET 任务 1/3 运行中 /cmd_vel 断流（yolo 停摆）
#      0x04 AMI_BRG ~usb_ok 话题本身超时（ami_bridge 节点不活）
#      0x08 TASK_MGR /task_manager/status 1Hz 心跳超时
#      0x10 VCU_BRG CAN 发送持续失败（本节点发送环异常）
#   B2 = (B0|B1) 非 0；B3 = TaskFinish 脉冲（不变）
# ---------------------------------------------------------------------------
FAULT_CAMERA    = 0x01
FAULT_LIDAR     = 0x02   # 保留，恒 0
FAULT_IMU       = 0x04
FAULT_AMI       = 0x08
FAULT_CAN       = 0x10
FAULT_STORAGE   = 0x20   # 保留，恒 0

FAULT_SCOUT     = 0x01   # 保留，恒 0
FAULT_DARKNET   = 0x02
FAULT_AMI_BRG   = 0x04
FAULT_TASK_MGR  = 0x08
FAULT_VCU_BRG   = 0x10

# AS_State values (0x1800202 Byte0)
AS_EMERGENCY    = 3      # AS_Emergency：急停导致的归零不算「任务正常跑完」

# 0x1800204 Byte4 Fault_Info 是 6 位错误位向量（左→右 = 故障 1~6，报错置 1），
# 按二进制转十六进制下发。例：【100100】= 0x24 → 转向故障 + 轮速过大
#   bit5 0x20 = 转向故障      bit4 0x10 = EBS激活
#   bit3 0x08 = 转矩故障      bit2 0x04 = 轮速过大
#   bit1 0x02 = EBS故障导致急停未触发   bit0 0x01 = RES故障
VCU_FAULT_BITS = (
    (0x20, "转向故障"),
    (0x10, "EBS激活"),
    (0x08, "转矩故障"),
    (0x04, "轮速过大"),
    (0x02, "EBS故障导致急停未触发"),
    (0x01, "RES故障"),
)

# ---------------------------------------------------------------------------
class VcuBridgeNode(object):
    def __init__(self):
        rospy.init_node("vcu_bridge", log_level=rospy.INFO)

        # --- params ---
        self.can_iface   = rospy.get_param("~can_interface", "can0")
        self.wheelbase   = rospy.get_param("~wheelbase", 1.55)          # m
        self.max_steer   = rospy.get_param("~max_steer_angle", 30.0)    # deg
        self.tx_rate     = rospy.get_param("~tx_rate", 50.0)            # Hz
        self.fault_rate  = rospy.get_param("~fault_rate", 10.0)         # Hz
        self.task_delay  = rospy.get_param("~task_start_delay", 1.0)    # s
        # 任务结束脉冲拍数（1 拍 = _tx_ipc_fault 的一次调用，标称 10Hz）。
        # 0 = 不发这个信号。负数非法 —— 会让 Byte3 上的脉冲永远发不完。
        self._fin_ticks  = int(rospy.get_param("~task_fin_ticks", 5))
        if self._fin_ticks < 0:
            rospy.logwarn("[vcu] ~task_fin_ticks=%d 非法，回退 5", self._fin_ticks)
            self._fin_ticks = 5
        # 0 会让 _tx_loop 的 int(tx_rate/fault_rate) 或 rospy.Rate() 抛除零，
        # TX 线程静默死掉 —— 节点看着一切正常，控制帧一帧都不发。
        if self.tx_rate <= 0:
            rospy.logwarn("[vcu] ~tx_rate=%.1f 非法，回退 50Hz", self.tx_rate)
            self.tx_rate = 50.0
        if self.fault_rate <= 0:
            rospy.logwarn("[vcu] ~fault_rate=%.1f 非法，回退 10Hz", self.fault_rate)
            self.fault_rate = 10.0

        # --- state ---
        self._lock       = threading.Lock()
        self._running    = True
        self._sock       = None
        self._candump_proc = None
        self._twist      = Twist()
        self._twist_stamp = rospy.Time.now()   # /cmd_vel 最后一次到达的时刻
        self._task       = 0
        self._task_stamp = rospy.Time.now()
        # 任务结束脉冲的剩余拍数 → 0x1800106 Byte3（>0 时该字节发 1，每拍减一）
        self._task_fin   = 0
        self._ami_stamp  = rospy.Time.now()
        # /ami_bridge/task_id 的最新值 —— _on_task 靠它区分「AMI 主动取消」
        # 和「任务正常跑完」。取消必经 ESTOP(0x03)，ami_bridge 收到就立刻发
        # task_id=0，所以这里会先变成 0；正常跑完时 AMI 侧一直是任务号
        # （它只在 1Hz 心跳里转发 active_task，而心跳永远晚于本节点的回调）。
        # ★ 初值 -1（还没收到过）而不是 0：必须真的收到过 0，才能断定 AMI 要求停。
        self._ami_task    = -1
        self._scout_fault = 0   # latest chassis fault_code
        self._brake_ext = 0
        # 任务侧直发（转矩/方向盘角）：None = 还没收到；stamp 用 to_sec() 便于比较
        self._torque_cmd   = None
        self._torque_stamp = 0.0
        self._steer_cmd    = None
        self._steer_stamp  = 0.0
        # ★ 2026-11-02 诊断用计数（排查"门控开但不发帧"）：_send 成功/失败次数
        self._tx_ok  = 0
        self._tx_err = 0
        self._scout_alive = False

        # --- IPC 故障判据状态（0x1800106，实时电平）---
        self._t0            = rospy.Time.now()   # 上电宽限起点
        self._fault_key     = (0, 0)             # 上次上报的 (sen, nod)，仅用于打日志
        self._camera_stamp  = None               # 最后一次收到相机消息
        self._imu_stamp     = None               # 最后一次收到 IMU 消息
        self._ami_usb_ok    = None               # ami_bridge 上报的 USB 链路健康
        self._ami_usb_stamp = None               # 最后一次收到 usb_ok
        self._tm_stamp      = None               # 最后一次收到 task_manager 心跳
        self._vcu_rx_stamp  = None               # 最后一次收到 VCU CAN 帧
        self._tx_ok_stamp   = rospy.Time.now()   # 最后一次 CAN 发送成功

        # VCU feedback cache (for AMI display)
        self._vcu_speed      = 0.0    # m/s (from 0x1800203 Byte0)
        self._vcu_steer      = 0.0    # deg (from 0x1800204 Byte2)
        self._vcu_as         = 0      # AS_State (from 0x1800202 Byte0)
        self._vcu_lv         = 0.0    # V   (from 0x1800202 Byte1-2)
        self._vcu_hv         = 0.0    # V   (from 0x1800204 Byte3)
        self._vcu_ebs        = 0      # EBS  (from 0x1800204 Byte1)
        self._vcu_fault_code = 0      #      (from 0x1800204 Byte4)
        # --- 控制帧门控（决定 0x1800105 发不发；载荷另说，来自 /cmd_vel）---
        self._go_received   = False
        # 门控源：
        #   as_state  —— 0x1800202 B0 AS_State == ~as_driving_state(默认2) 才发
        #   go_signal —— 0x1800204 B0 Go_Flag != 0 才发（原 FSAC 语义）
        self._gate_src      = rospy.get_param("~gate_source", "as_state")
        if self._gate_src not in ("as_state", "go_signal"):
            # 拼错的话两条门控路径都不生效，_go_received 永远是 False，
            # 一帧控制帧都不发、而且一条日志都不打 —— 必须显式拦下。
            rospy.logwarn("[vcu] ~gate_source=%r 不认识，回退 as_state", self._gate_src)
            self._gate_src = "as_state"
        self._as_driving    = int(rospy.get_param("~as_driving_state", 2))
        self._go_stamp      = rospy.Time.now()   # 门控源最后一次「开着」的时刻
        self._go_timeout    = float(rospy.get_param("~go_timeout", 1.0))
        # /cmd_vel 断流看门狗：超时就把速度归零（门开着仍继续发，保 50Hz 心跳）。
        # 设 0 关闭。task_manager 的 idle 守护是 50Hz，inspection 25Hz，0.5s 很宽松。
        self._cmdvel_timeout = float(rospy.get_param("~cmdvel_timeout", 0.5))

        # --- 任务侧转矩/转向直发接口（2026-11-11 补丁；占位参数，实测后只改参数）---
        # 车端实测：0x1800105 B0-1 由 VCU 当【转矩】解释，任务侧 linear.x 数值即转矩值
        # （地面 ~150 才动；CAN 原始 = linear.x × scale，scale=100 时 linear.x 上限 327.67）；
        # B2-3 是【方向盘角 θ0(度)】（CAN = θ0*100）。旧 /cmd_vel 的 m/s 语义不再适用。
        # 策略：这两个话题"新鲜就接管、超时回退 /cmd_vel"，旧任务在没人发新话题时行为不变。
        self._cmd_torque_topic  = rospy.get_param("~cmd_torque_topic", "/skidpad/cmd_torque")
        self._cmd_steer_topic   = rospy.get_param("~cmd_steer_topic",  "/skidpad/cmd_steer")
        self._torque_scale      = float(rospy.get_param("~cmd_torque_scale", 100.0))
        self._cmd_extra_timeout = float(rospy.get_param("~cmd_extra_timeout", 0.5))
        if self._torque_scale <= 0.0:
            rospy.logwarn("[vcu] ~cmd_torque_scale=%.2f 非法，回退 100", self._torque_scale)
            self._torque_scale = 100.0

        # --- IPC 故障判据参数（0 = 不做该项检查）---
        self._fault_grace     = float(rospy.get_param("~fault_grace",       10.0))  # s
        self._camera_topic    = rospy.get_param("~camera_info_topic", "/camera/color/camera_info")
        self._camera_timeout  = float(rospy.get_param("~camera_timeout",     0.5))  # s
        self._imu_topic       = rospy.get_param("~imu_topic",   "/imu/data")
        self._imu_timeout     = float(rospy.get_param("~imu_timeout",        0.3))  # s
        self._ami_usb_timeout = float(rospy.get_param("~ami_usb_timeout",    2.0))  # s
        self._can_rx_timeout  = float(rospy.get_param("~can_rx_timeout",     1.0))  # s
        self._darknet_timeout = float(rospy.get_param("~darknet_timeout",    1.5))  # s
        self._darknet_grace   = float(rospy.get_param("~darknet_grace",     15.0))  # s
        self._tm_timeout      = float(rospy.get_param("~task_mgr_timeout",   3.0))  # s
        self._tx_ok_timeout   = float(rospy.get_param("~can_tx_timeout",     0.2))  # s

        # ---- P2（2026-11-11）：task_manager 心跳门控 ----
        # 直发接口(/skidpad/cmd_torque|cmd_steer)与 /cmd_vel 都只在 task_manager 存活时生效。
        # 原因：task_manager 被 kill -9 / 崩溃时 _sd 不执行，它拉起的子进程（yolo、imu_ins、
        # inspection、ebs_test…）会变 orphan 继续发控制话题；vcu_bridge 是唯一能同时看到
        # 两路载荷的出口，这里用 task_manager 的 1 Hz ~status 心跳统一判活、强制零。
        # 默认 True；纯手动台架（不起 task_manager、直接 rostopic pub /cmd_vel）时设 false。
        _req = rospy.get_param("~require_task_mgr_heartbeat", True)
        if isinstance(_req, ("".__class__, u"".__class__)):
            _req = _req.strip().lower() not in ("0", "false", "no", "off")
        self._require_tm_hb  = bool(_req)
        self._ctl_tm_timeout = float(rospy.get_param("~control_tm_timeout", 2.0))  # s
        self._tm_hb_ok_last  = None          # 三态：None=还没判过 / True / False

        # VCU Fault_Info（0x1800204 B4）不再屏蔽：原样转发 + 解码日志，见 _rx_go_signal
        # （2026-11-17 使用者要求：消除之前的"屏蔽"，把 VCU 报错解码后送到 AMI）

        # --- publishers (VCU feedback -> ROS) ---
        self.pub_speed       = rospy.Publisher("~speed",         Float32, queue_size=2)
        self.pub_steer       = rospy.Publisher("~steer_angle",   Float32, queue_size=2)
        self.pub_as_state    = rospy.Publisher("~as_state",      Int8,    queue_size=2, latch=True)
        self.pub_brake_state = rospy.Publisher("~brake_state",   Int8,    queue_size=2, latch=True)
        self.pub_vcu_fault   = rospy.Publisher("~vcu_fault_code", Int8,   queue_size=2, latch=True)
        self.pub_hv_voltage  = rospy.Publisher("~hv_voltage",    Float32, queue_size=2)
        self.pub_lv_voltage  = rospy.Publisher("~lv_voltage",    Float32, queue_size=2)
        self.pub_steer_state = rospy.Publisher("~steer_state",   Int8,    queue_size=2, latch=True)
        self.pub_ebs_state   = rospy.Publisher("~ebs_state",     Int8,    queue_size=2, latch=True)
        self.pub_r2d_status  = rospy.Publisher("~r2d_status",    Int8,    queue_size=2, latch=True)
        # IPC 故障位：(nod<<8)|sen。ami_bridge 订阅后经 USB 0x18 送到 AMI 的 FAULT 行
        self.pub_ipc_fault_bits = rospy.Publisher("~ipc_fault_bits", Int32, queue_size=2, latch=True)

        # --- subscribers ---
        rospy.Subscriber("/cmd_vel", Twist, self._on_twist, queue_size=1)
        rospy.Subscriber("/task_manager/active_task", Int8, self._on_task, queue_size=2)
        rospy.Subscriber("/ami_bridge/task_id", Int8, self._on_ami_beat, queue_size=2)
        rospy.Subscriber("/cmd_brake", Int8, self._on_brake, queue_size=2)
        rospy.Subscriber(self._cmd_torque_topic, Float32, self._on_torque, queue_size=2)
        rospy.Subscriber(self._cmd_steer_topic,  Float32, self._on_steer,  queue_size=2)
        if HAS_SCOUT_MSGS:
            rospy.Subscriber("/scout_status", ScoutStatus, self._on_scout, queue_size=2)
        # 故障判据：只记录"最后一次收到"的时刻（不用 get_published_topics 的注册检查）
        rospy.Subscriber(self._camera_topic, CameraInfo, self._on_camera_msg, queue_size=1)
        rospy.Subscriber(self._imu_topic,    Imu,        self._on_imu_msg,    queue_size=5)
        rospy.Subscriber("/ami_bridge/usb_ok", Bool, self._on_ami_usb, queue_size=2)
        rospy.Subscriber("/task_manager/status", String, self._on_tm_status, queue_size=2)

        # --- open CAN ---
        self._open_can()

        # --- threads ---
        self._tx = threading.Thread(target=self._tx_loop); self._tx.daemon = True; self._tx.start()
        self._rx = threading.Thread(target=self._rx_loop); self._rx.daemon = True; self._rx.start()

        rospy.loginfo("[vcu] Ready on %s (wb=%.2fm steer=+-%.1fdeg)",
                      self.can_iface, self.wheelbase, self.max_steer)
        rospy.loginfo("[vcu] gate=%s (AS_State==%d 才发控制帧, timeout=%.1fs, cmd_vel=%.1fs)",
                      self._gate_src, self._as_driving,
                      self._go_timeout, self._cmdvel_timeout)
        rospy.loginfo("[vcu] task_fin -> 0x1800106 B3=1, %d ticks (~%.0fms)",
                      self._fin_ticks, self._fin_ticks * 100.0)
        rospy.on_shutdown(self._sd)

    # ==================================================================
    # CAN socket
    # ==================================================================
    def _open_can(self):
        try:
            self._sock = socket.socket(PF_CAN, socket.SOCK_RAW, CAN_RAW)
            self._sock.settimeout(0.05)
            ifname = self.can_iface[:15]
            d = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            buf = struct.pack('256s', ifname.encode() if hasattr(ifname,'encode') else ifname)
            res = fcntl.ioctl(d.fileno(), SIOCGIFINDEX, buf)
            idx = struct.unpack('I', res[16:20])[0]; d.close()
            class A(ctypes.Structure):
                _pack_ = 1
                _fields_ = [("f", ctypes.c_ushort), ("_p", ctypes.c_ushort),
                            ("i", ctypes.c_int), ("_r", ctypes.c_uint32 * 2)]
            a = A(PF_CAN, 0, idx)
            a._r[0] = 0; a._r[1] = 0
            c = ctypes.CDLL("libc.so.6", use_errno=True)
            c.bind.restype = ctypes.c_int
            ret = c.bind(self._sock.fileno(), ctypes.byref(a), ctypes.sizeof(a))
            if ret < 0:
                e = ctypes.get_errno()
                raise OSError("bind errno=%d (%s)" % (e, os.strerror(e)))
            rospy.loginfo("[vcu] CAN %s ifidx=%d", self.can_iface, idx)
        except Exception as e:
            rospy.logerr("[vcu] CAN open: %s", e); self._sock = None

    # ==================================================================
    # TX: control @ 50Hz, fault @ 10Hz, task-start delayed
    # ==================================================================
    def _tx_loop(self):
        r = rospy.Rate(self.tx_rate)
        fd = max(1, int(self.tx_rate / self.fault_rate))
        ad = max(1, int(self.tx_rate / 5.0))  # AMI @ 5Hz
        tick = 0
        while self._running and not rospy.is_shutdown():
            if self._sock is None:
                # CAN 打不开：控制帧发不出去，但故障位仍要算并发布给 AMI（USB 通道）
                self._tx_ipc_fault()
                time.sleep(0.1)
                continue
            self._tx_control()
            tick += 1
            if tick % fd == 0:
                self._tx_ipc_fault()
            if tick % ad == 0:
                self._tx_ami_status()
            r.sleep()

    def _tx_control(self):
        now = rospy.Time.now()
        with self._lock:
            open_ = self._go_received
            if open_ and (now - self._go_stamp).to_sec() > self._go_timeout:
                # 门控源断流了（candump 死了 / 0x1800202 停了）—— 自愈关门。
                # 否则会拿着最后一次的电平永远发下去，这是换 AS_State 门控后
                # 新开的口子：AS_State=2 的驻留时间远长于 Go_Flag。
                open_ = False
                self._go_received = False
                gate_stale = True
            else:
                gate_stale = False
            v = self._twist.linear.x
            w = self._twist.angular.z
            cmd_stale = (self._cmdvel_timeout > 0 and
                         (now - self._twist_stamp).to_sec() > self._cmdvel_timeout)
            if cmd_stale:
                v = 0.0; w = 0.0
        if gate_stale:
            rospy.logwarn_throttle(2.0, "[vcu] 门控源 %s 断流 >%.1fs —— 停发控制帧",
                                   self._gate_src, self._go_timeout)
        # ---- P2：task_manager 心跳门控 ----
        # 放在门控 return 之前：门关时也照常判定/打日志 —— 台架没有真 VCU（门关）时，
        # 仍可用日志验证"心跳丢失 -> 控制载荷强制零"这条逻辑。
        tm_ok = True
        if self._require_tm_hb and self._ctl_tm_timeout > 0.0:
            tm_ok = (self._tm_stamp is not None and
                     self._age(self._tm_stamp) <= float(self._ctl_tm_timeout))
        if self._tm_hb_ok_last is None:
            self._tm_hb_ok_last = tm_ok
        elif tm_ok != self._tm_hb_ok_last:
            self._tm_hb_ok_last = tm_ok
            if tm_ok:
                rospy.logwarn("[vcu] task_manager 心跳恢复 —— 恢复控制载荷")
            else:
                rospy.logwarn(
                    "[vcu] task_manager 心跳丢失 >%.1fs —— 控制帧强制零"
                    "（spd=0/sr=0；~require_task_mgr_heartbeat:=false 可关闭）",
                    float(self._ctl_tm_timeout))
        if not open_:
            return  # 门关：一帧不发
        # ---- 载荷来源选择：新接口（转矩/方向盘角）新鲜就接管，超时回退 /cmd_vel ----
        now_sec = now.to_sec()
        with self._lock:
            tq_fresh = (self._torque_cmd is not None and self._cmd_extra_timeout > 0 and
                        (now_sec - self._torque_stamp) <= self._cmd_extra_timeout)
            st_fresh = (self._steer_cmd is not None and self._cmd_extra_timeout > 0 and
                        (now_sec - self._steer_stamp) <= self._cmd_extra_timeout)
            tq_val = self._torque_cmd
            st_val = self._steer_cmd
        if tq_fresh:
            # 转矩：任务侧 linear.x 语义 -> CAN 原始值（scale 默认 100，S16 夹钳）
            spd = max(-32768, min(32767, int(round(float(tq_val) * self._torque_scale))))
            rospy.loginfo_throttle(5.0, "[vcu] 转矩接口生效：T=%.1f -> CAN %d",
                                   float(tq_val), spd)
        else:
            spd = max(-32768, min(32767, int(v / 0.01)))
        if st_fresh:
            # 转向：任务侧发【方向盘角 θ0(度)】-> CAN = θ0*100（夹在 ±max_steer）
            sr = int(round(float(st_val) / 0.01))
            lim = int(round(float(self.max_steer) / 0.01))
            sr = max(-lim, min(lim, sr))
            sr = max(-32768, min(32767, sr))
            rospy.loginfo_throttle(5.0, "[vcu] 转向接口生效：θ0=%.2f° -> CAN %d",
                                   float(st_val), sr)
        else:
            sa = self._d2s(v, w)
            sr = max(-32768, min(32767, int(sa / 0.01)))
        if not tm_ok:
            # P2：task_manager 已死 —— 不论哪路载荷新鲜，一律零转矩/零转角
            spd = 0
            sr = 0
        # B4 = Drive_Mode：必须发 DRIVE_MODE_AUTO(0x01)。2026-11-01 实测改成 0x00 后
        # VCU 不再报 AS State=Driving → 门控关闭 → 控制帧整体停发（不是 IPC 逻辑问题，
        # 是 VCU 反馈导致门控关）。要删这个 01，必须先在 VCU 侧支持自管 Drive_Mode。
        brake = 1 if self._brake_ext else 0
        d   = struct.pack('>hhHBB', spd, sr, brake, CONTROL_ENABLE, 0)
        self._send(CAN_ID_CONTROL, d)
        # ★ 2026-11-02 诊断：门控已开、本拍已尝试发送 —— 用它判断"到底发没发"
        rospy.loginfo_throttle(2.0, "[vcu] tx ctrl ok=%d err=%d spd=%d sr=%d",
                               self._tx_ok, self._tx_err, spd, sr)

    def _d2s(self, v, omega):
        """Differential -> Ackermann steer angle (deg)."""
        if abs(v) < 0.005 or abs(omega) < 0.0005: return 0.0
        r = abs(v / omega)
        s = math.degrees(math.atan(self.wheelbase / r))
        if omega < 0: s = -s
        return max(-self.max_steer, min(self.max_steer, s))

    def _tx_ipc_fault(self):
        """IPC 故障帧 (0x1800106)：实时电平判据 —— 判据成立置 1，恢复后当拍清零。

        判据全部基于"最后一次收到消息的时刻"；不再用 get_published_topics()
        （那只是 publisher 注册状态，僵尸节点会被判健康 —— mem:known_issues #4）。
        """
        t = rospy.Time.now().to_sec()
        sen = 0
        nod = 0
        if (t - self._t0.to_sec()) >= self._fault_grace:
            # ---- B0 传感器 ----
            if self._camera_timeout > 0 and self._age(self._camera_stamp) > self._camera_timeout:
                sen |= FAULT_CAMERA
            if self._imu_timeout > 0 and self._age(self._imu_stamp) > self._imu_timeout:
                sen |= FAULT_IMU
            # AMI：先判 ami_bridge 是否还在发 usb_ok，再判 USB 链路本身
            if self._age(self._ami_usb_stamp) > self._ami_usb_timeout:
                nod |= FAULT_AMI_BRG
            elif not self._ami_usb_ok:
                sen |= FAULT_AMI
            # CAN：VCU 帧断流
            if self._can_rx_timeout > 0 and self._age(self._vcu_rx_stamp) > self._can_rx_timeout:
                sen |= FAULT_CAN
            # ---- B1 节点 ----
            if self._task in (1, 3) and self._darknet_timeout > 0:
                if (self._age(self._twist_stamp) > self._darknet_timeout and
                        self._age(self._task_stamp) > self._darknet_grace):
                    nod |= FAULT_DARKNET
            if self._tm_timeout > 0 and self._age(self._tm_stamp) > self._tm_timeout:
                nod |= FAULT_TASK_MGR
            if self._tx_ok_timeout > 0 and self._age(self._tx_ok_stamp) > self._tx_ok_timeout:
                nod |= FAULT_VCU_BRG

        summary = 1 if (sen | nod) else 0
        # 发布给 ami_bridge → USB 0x18 → AMI 的 FAULT 信息行（0 即清除）
        self.pub_ipc_fault_bits.publish(Int32(data=(nod << 8) | sen))
        # 故障位置变化时打一行日志，便于台架核对
        key = (sen, nod)
        with self._lock:
            changed = (key != self._fault_key)
            self._fault_key = key
        if changed:
            if sen or nod:
                rospy.logwarn("[vcu] ipc fault: sen=0x%02X nod=0x%02X", sen, nod)
            else:
                rospy.loginfo("[vcu] ipc fault cleared")

        # Byte3: 任务结束脉冲。归一化成 0/1 再上线，别把剩余拍数暴露到总线上。
        # 递减必须与读取同锁 —— 无锁的读-改-写会让两拍读到同一个值，脉冲被拉长。
        with self._lock:
            n = self._task_fin
            if n > 0:
                self._task_fin = n - 1
        fin = 1 if n > 0 else 0

        # ★ 必须保留 4x 填充。若写成 'BBBB'，pack 只有 4 字节，而 _send 里
        # dlc = len(data)，线上 DLC 会从 8 变成 4。
        self._send(CAN_ID_IPC_FAULT, struct.pack('BBBB4x', sen, nod, summary, fin))

    def _tx_ami_status(self):
        """IPC→AMI status frame (0x1800402 @ 5Hz) for AMI display."""
        spd = min(255, max(0, int(abs(self._vcu_speed) * 3.6)))  # m/s→km/h
        steer = max(-128, min(127, int(self._vcu_steer)))
        hv = min(255, int(self._vcu_hv / 2.0))
        lv = min(255, int(self._vcu_lv / 2.0))
        # Byte7: bit0-1=EBS(0-2), bit2-7=reserved
        flags = (self._vcu_ebs & 0x03) << 0
        d = struct.pack('BBBBBBBB',
            self._vcu_as,               # Byte0: AS_State
            0,                          # Byte1: ASSI_State (not in VCU spec)
            spd,                        # Byte2: Speed km/h
            steer & 0xFF,               # Byte3: Steer deg S8
            hv,                         # Byte4: HV V/2
            lv,                         # Byte5: LV V/2
            self._vcu_fault_code,       # Byte6: VCU fault code
            flags)                      # Byte7: bit0-1=EBS
        self._send(CAN_ID_AMI_STATUS, d)

    def _age(self, stamp):
        """stamp 距今秒数；从未收到过返回 1e9（等价于早就超时）。"""
        if stamp is None:
            return 1e9
        return (rospy.Time.now() - stamp).to_sec()

    # --- 故障判据的"最后一次收到"回调 ---
    def _on_camera_msg(self, _msg):
        self._camera_stamp = rospy.Time.now()

    def _on_imu_msg(self, _msg):
        self._imu_stamp = rospy.Time.now()

    def _on_ami_usb(self, msg):
        self._ami_usb_ok = bool(msg.data)
        self._ami_usb_stamp = rospy.Time.now()

    def _on_tm_status(self, _msg):
        self._tm_stamp = rospy.Time.now()

    def _send(self, can_id, data):
        if self._sock is None: return False
        dlc = len(data)
        frame = struct.pack('=IB3x8s', can_id | CAN_EFF_FLAG, dlc, data.ljust(8, b'\x00'))
        try:
            self._sock.send(frame)
            self._tx_ok += 1
            self._tx_ok_stamp = rospy.Time.now()   # B1 0x10(VCU_BRG)：CAN 发送存活判据
            return True
        except Exception as e:
            # ★ 2026-11-02 诊断：原来这里 `except Exception: pass` 把发送错误全吞了
            self._tx_err += 1
            rospy.logwarn_throttle(1.0, "[vcu] send 0x%05X failed: %s (ok=%d err=%d)",
                                   can_id, e, self._tx_ok, self._tx_err)
            return False

    # ==================================================================
    # RX — candump subprocess (Python 2.7 safe)
    # ==================================================================
    def _rx_loop(self):
        """Read CAN frames via candump subprocess (skips broken socket.recv).

        candump 死掉（can0 down、被 kill）时原来会静默掉出 for 循环，RX 线程
        无声结束：门控源再也没有心跳，而 _go_received 保持最后一次的值。
        这里改成监督重启，并在每次断流时先把门关上。
        """
        r = re.compile(r"([0-9A-Fa-f]{1,8})\s+\[(\d+)\]\s+([0-9A-Fa-f ]*)")
        while self._running and not rospy.is_shutdown():
            try:
                self._candump_proc = subprocess.Popen(
                    ["candump", "-t", "a", self.can_iface],
                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            except Exception as e:
                rospy.logerr("[vcu] candump 起不来: %s —— 门控强制关闭", e)
                self._set_gate(False)
                time.sleep(1.0); continue
            rx_count = 0
            for line in iter(self._candump_proc.stdout.readline, b""):
                if not self._running: break
                m = r.search(line)
                if not m: continue
                try:
                    cid = int(m.group(1), 16) & CAN_EFF_MASK
                    dlc = int(m.group(2))
                    data = bytearray(int(x, 16) for x in m.group(3).split())
                    self._rx_handle(cid, dlc, data[:dlc])
                    rx_count += 1
                    if rx_count <= 3 or rx_count % 200 == 0:
                        rospy.loginfo("[vcu] rx #%d: id=0x%04X dlc=%d", rx_count, cid, dlc)
                except Exception:
                    pass
            if not self._running or rospy.is_shutdown(): break
            rospy.logerr("[vcu] candump 退出 —— 门控强制关闭，1s 后重起")
            self._set_gate(False)
            time.sleep(1.0)

    def _rx_handle(self, can_id, dlc, data):
        if can_id in (CAN_ID_VEH_STATE, CAN_ID_VCU_FAULT, CAN_ID_GO_SIGNAL):
            self._vcu_rx_stamp = rospy.Time.now()   # VCU 在线判据（B0 CAN 位）
        if   can_id == CAN_ID_VEH_STATE:     self._rx_veh_state(data, dlc)
        elif can_id == CAN_ID_VCU_FAULT:     self._rx_vcu_fault(data, dlc)
        elif can_id == CAN_ID_GO_SIGNAL:     self._rx_go_signal(data, dlc)
        # 0x1800201 is empty per VCU spec, ignore

    def _rx_veh_state(self, d, l):
        """0x1800202: AS_State(B0) + LV_Voltage(B1-2 U16 x0.1V)"""
        b = lambda i: ord(d[i:i+1]) if isinstance(d[i:i+1], str) else d[i]
        if l >= 1:
            as_state = b(0)
            self.pub_as_state.publish(Int8(data=as_state))
            self._vcu_as = as_state
            # 默认门控源：AS_State 是 10Hz 持续上报的电平，== AS_DRIVING 才发控制帧。
            # 不等于就一直不发；断流由 _tx_control 的超时兜底。
            if self._gate_src == "as_state":
                self._set_gate(as_state == self._as_driving)
            # 一旦进 AS Emergency，立刻撤销尚未发完的完成脉冲：绝不让 VCU 在急停
            # 期间看到 TaskFinish=1。EBS 触发后裁判要检查车辆是否稳定停在 Emergency，
            # 而图 6.2 里 AS Emergency 只能靠 RES 触发离开 —— IPC 不得插一脚。
            if as_state == AS_EMERGENCY:
                with self._lock:
                    if self._task_fin:
                        self._task_fin = 0
                        rospy.logwarn("[vcu] AS_Emergency -> 撤销 TaskFinish 脉冲")
        if l >= 3:
            lv = struct.unpack('>H', d[1:3])[0] * 0.1
            self.pub_lv_voltage.publish(Float32(data=lv))
            self._vcu_lv = lv

    def _rx_vcu_fault(self, d, l):
        """0x1800203: Speed(B0) + Steer_State(B2-3 U16) + ASB_Brake(B4)"""
        b = lambda i: ord(d[i:i+1]) if isinstance(d[i:i+1], str) else d[i]
        if l >= 1:
            # Speed: type TBD (U8/S8?), publish as-is for now
            spd = b(0)
            self.pub_speed.publish(Float32(data=float(spd)))
            self._vcu_speed = float(spd)
        if l >= 4:
            self.pub_steer_state.publish(Int8(data=b(2)))
        if l >= 5:
            self.pub_brake_state.publish(Int8(data=b(4)))

    def _rx_go_signal(self, d, l):
        """0x1800204: Go(B0) + EBS(B1) + Steer_Angle(B2 S8 x0.1) + HV(B3 U8 x0.1V) + Fault(B4) + R2D(B5)"""
        b = lambda i: ord(d[i:i+1]) if isinstance(d[i:i+1], str) else d[i]
        # B0 Go_Flag 门控控制帧（仅当 ~gate_source:=go_signal）。
        # 电平语义，不是锁存 —— VCU 一撤 Go，控制帧当拍就断。
        if l >= 1:
            if self._gate_src == "go_signal":
                self._set_gate(b(0) != 0)
        if l >= 2:
            self._vcu_ebs = b(1)
            self.pub_ebs_state.publish(Int8(data=self._vcu_ebs))
        if l >= 3:
            # Steer_Angle_Real: S8 x0.1 deg
            raw = struct.unpack('b', bytearray([d[2]]))[0]
            self._vcu_steer = raw * 0.1
            self.pub_steer.publish(Float32(data=self._vcu_steer))
        if l >= 4:
            hv = b(3) * 0.1
            self.pub_hv_voltage.publish(Float32(data=hv))
            self._vcu_hv = hv
        if l >= 5:
            # Byte4 = Fault_Info：6 位错误位向量（bit5..bit0 = 故障 1~6，置 1 报错）。
            # 例 0x24 = 【100100】= 转向故障 + 轮速过大。★ 2026-11-17：不再屏蔽，原样转发 + 位解码日志
            fc = b(4)
            if fc != self._vcu_fault_code:
                if fc == 0:
                    rospy.loginfo("[vcu] VCU Fault_Info cleared")
                else:
                    names = [n for (mask, n) in VCU_FAULT_BITS if fc & mask]
                    rospy.logwarn("[vcu] VCU Fault_Info 0x%02X (%s)",
                                  fc, "+".join(names) if names else "未定义位")
            self.pub_vcu_fault.publish(Int8(data=fc))
            self._vcu_fault_code = fc
        if l >= 6:
            self.pub_r2d_status.publish(Int8(data=b(5)))

    def _set_gate(self, on):
        """控制帧门控的唯一写入口 —— RX 线程、ROS 回调都走这里。

        电平语义：源持续「开着」就不断刷新时间戳（_tx_control 靠它判活）；
        源一撤、或超时没刷新，门立刻关。
        """
        now = rospy.Time.now()
        with self._lock:
            if on == self._go_received:
                if on:
                    self._go_stamp = now      # 仍开着 → 续命，不重复打日志
                return
            self._go_received = on
            self._go_stamp = now
        rospy.loginfo("[vcu] control %s (gate=%s)",
                      "enabled" if on else "blocked", self._gate_src)

    # ==================================================================
    # ROS callbacks
    # ==================================================================
    def _on_twist(self, msg):
        with self._lock:
            self._twist = msg
            self._twist_stamp = rospy.Time.now()

    def _on_brake(self, msg):
        """刹车请求（任务侧发布 /cmd_brake）：非 0 = 请求制动，0 = 解除。"""
        self._brake_ext = 1 if int(msg.data) else 0

    def _on_torque(self, msg):
        """任务侧转矩直发（linear.x 语义；地面 ~150 才动，上限约 327）。"""
        with self._lock:
            self._torque_cmd = float(msg.data)
            self._torque_stamp = rospy.Time.now().to_sec()

    def _on_steer(self, msg):
        """任务侧方向盘角直发（θ0，度）。"""
        with self._lock:
            self._steer_cmd = float(msg.data)
            self._steer_stamp = rospy.Time.now().to_sec()

    def _on_task(self, msg):
        tid = msg.data
        with self._lock:
            old = self._task
            if tid == old: return
            self._task = tid          # 原来写在锁外，_tx_ipc_fault 会读到半更新状态
            self._task_stamp = rospy.Time.now()   # 任务 1/3 的 yolo 启动宽限起点
            # 任务切换：清掉上一任务残留的转矩/转向直发（避免新任务继承旧命令）
            self._torque_cmd = None
            self._steer_cmd = None
        # as_state 门控下不再关门：AS_State 归零由 VCU 负责，IPC 侧关门反而会
        # 把「AS_DRIVING 但任务刚切」的窗口变成一帧不发。载荷的归零由
        # task_manager 的 50Hz idle 守护 + 本节点的 _cmdvel_timeout 看门狗负责。
        if tid == 0:
            if self._gate_src == "go_signal":
                self._set_gate(False)
            # ★ 只有「正常跑完」才置结束脉冲（old != 0 由上面的去重保证）。
            # 排除两条路径：
            #  ① 急停 —— VCU 自己把 AS_State 拉成了 3，它本来就知道，
            #     IPC 再报一次「任务完成」是错的。
            #  ② AMI 取消 —— ESTOP(0x03) 让 ami_bridge 立刻发 task_id=0。
            # ★ 判据只看 _ami_task 的值，不看时间差。曾经写成「≥0.1s」，那是错的：
            #   _stop_all() 会无条件清空 _procs（task_manager.py:148），于是被杀的
            #   那个进程的 _mon 线程醒来必然看到 remaining==0 而误报一次
            #   auto-complete（task_manager.py:141）。这个假归零距离 ESTOP 只隔
            #   「该进程自己退出的时间」（几十~几百 ms），0.1s 阈值拦不住，
            #   会漏出一个假的 task finished。值判据天然分得开：正常跑完时
            #   _ami_task 仍是任务号。
            ami_cancel = (self._ami_task == 0)
            # ★ 判据从「!= EMERGENCY」收紧为「== AS_DRIVING」：图 6.2 里与任务完成
            #   相关的转换只有 Driving→Finished，Emergency 只能靠 RES 离开。
            #   这样即使收到抖动/复位帧（AS_State=0/1/4），也绝不可能在 EBS 触发
            #   之后补发完成脉冲，保证裁判检查时车辆稳定停在 AS Emergency。
            if (self._fin_ticks > 0 and self._vcu_as == self._as_driving
                    and not ami_cancel):
                with self._lock:
                    self._task_fin = self._fin_ticks
                # 2026-11-12（用户要求："刹几秒、Finish 后一定要松开"）：
                # TaskFinish 生效即松开 IPC 刹车请求（B4-B5=常规制动，非 EBS）。
                # 否则 task_manager 在"刹车保持 → 释放"窗口内被 kill（_sd 不清刹车）
                # 时，B4-B5 会一直保持 0001 直到下次选任务（vcu 只在切新任务时清）。
                if self._brake_ext:
                    self._brake_ext = 0
                    rospy.loginfo("[vcu] task finished -> IPC brake released")
                rospy.loginfo("[vcu] task finished -> 0x1800106 B3=1 x%d",
                              self._fin_ticks)
            else:
                rospy.loginfo("[vcu] task cleared (as=%d ami=%d cancel=%d)",
                              self._vcu_as, self._ami_task, ami_cancel)
        else:
            # ★ 选/切任务绝不发结束脉冲：把上一任务可能残留的拍数清零。
            # 只有「任务结束 → 立刻选新任务」时间隔小于脉冲宽度时才会重叠，
            # 但不清的话，新任务的 TASK_DOWN 刚下发时 0x1800106 B3 还在置位，
            # 看起来就跟「选任务发了 finish」一模一样。清零只可能截短一个
            # 已经发出去的脉冲（人手不可能在 _fin_ticks 拍内选完任务），
            # 不会凭空造出一个。
            with self._lock:
                self._task_fin = 0
            self._send(CAN_ID_TASK_DOWN, b'\x00')
            self._brake_ext = 0
            if self._gate_src == "go_signal":
                self._set_gate(False)
            rospy.loginfo("[vcu] IPC_Task_Down, waiting for Go_Signal")

    def _on_ami_beat(self, msg):
        """Record AMI heartbeat timestamp for fault detection."""
        self._ami_stamp = rospy.Time.now()
        # ★ 值本身也要记：_on_task 靠它区分「AMI 主动取消」和「任务正常跑完」。
        # 判据是纯值比较（==0），不含时间差 —— 所以直接覆盖即可，
        # 不需要挑「非 0 → 0」的那一次。
        self._ami_task = msg.data

    def _on_scout(self, msg):
        """Monitor chassis fault."""
        self._scout_fault = msg.fault_code
        self._scout_alive = True

    # ==================================================================
    def _sd(self):
        # 顺序很重要：先停生产者（TX 线程），再发停止帧。
        # 原来先发停止帧、后置 _running=False，TX 线程完全可能在停止帧之后又跑完
        # 一整拍 _tx_control，把上一拍的非零 _twist 发出去（CONTROL_ENABLE 还是
        # 0x01）—— 总线上最后一帧就成了活的控制指令。
        self._running = False
        if getattr(self, '_tx', None) is not None and self._tx.is_alive():
            self._tx.join(timeout=1.0)
        # 停机帧同理：B4(Drive_Mode) 保持 DRIVE_MODE_AUTO；B6(CONTROL_ENABLE)=0 撤销控制
        stop = struct.pack('>hhHBB', 0, 0, 0, 0, 0)
        for _ in range(10):                 # 连发 10 拍 ≈200ms，防丢帧
            self._send(CAN_ID_CONTROL, stop)
            time.sleep(0.02)
        if self._candump_proc is not None:
            try: self._candump_proc.terminate()
            except: pass
        if getattr(self, '_rx', None) is not None and self._rx.is_alive():
            self._rx.join(timeout=1.0)
        if self._sock:
            try: self._sock.close()
            except: pass
        rospy.loginfo("[vcu] Stopped")

    def shutdown(self):
        self._sd()

# =========================================================================
if __name__ == "__main__":
    node = None
    try:
        node = VcuBridgeNode(); rospy.spin()
    except (rospy.ROSInterruptException, KeyboardInterrupt): pass
    except Exception as e:
        rospy.logerr("[vcu] %s", e)
        import traceback; traceback.print_exc()
    finally:
        if node: node.shutdown()
