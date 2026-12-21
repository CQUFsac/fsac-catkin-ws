#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""ami_bridge_node.py — AMI USB CDC Bridge (AMI_project protocol v1)

Frame format (matches AMI_project/App/usb/usb_protocol.h):
  SOF0 SOF1 VER TYPE LEN DATA[LEN] CRC8
  0xA5 0x5A 0x01  1B   1B  0~8B      1B
CRC8: poly=0x07, init=0x00, covers VER..DATA
"""
from __future__ import print_function

import struct
import threading
import time

import rospy
from std_msgs.msg import Bool, Int8, Int32, String, Float32

try:
    import serial
except ImportError:
    serial = None

# Task IDs — match AMI_project/App/sm/ami_manager.h
TASK_MAP = {
    0: "NONE",
    1: "ACCEL",
    2: "SKIDPAD",
    3: "TRACKDRIVE",
    4: "EBS_TEST",
    5: "INSPECTION",
    6: "MANUAL",
}
TASK_NAME = {
    0: "无任务",
    1: "直线加速",
    2: "八字绕环",
    3: "高速循迹",
    4: "EBS制动",
    5: "车检",
    6: "手动驾驶",
}

USB_SOF0 = 0xA5
USB_SOF1 = 0x5A
USB_PROTO_VER = 0x01
USB_PAYLOAD_MAX = 8
USB_FRAME_OVERHEAD = 6

USB_TYPE_TASK_SELECT = 0x01
USB_TYPE_TASK_START = 0x02
USB_TYPE_TASK_ESTOP = 0x03
USB_TYPE_TASK_FINISH = 0x04
USB_TYPE_SPEED = 0x11
USB_TYPE_VOLTAGE = 0x12
USB_TYPE_VOLTAGE_LV = 0x14
USB_TYPE_FAULT = 0x13
USB_TYPE_EBS_STATE = 0x15
USB_TYPE_TASK_DONE = 0x16
USB_TYPE_TASK_RUN = 0x17
USB_TYPE_IPC_FAULT = 0x18   # IPC→AMI：故障位 3B（sen, nod, vcu_code）；全 0 = 清除
USB_TYPE_HEARTBEAT = 0x20


def _b(x):
    """Byte to int (Python 2/3)."""
    return ord(x) if isinstance(x, str) else x


def crc8_update(crc, byte):
    crc ^= byte & 0xFF
    for _ in range(8):
        if crc & 0x80:
            crc = ((crc << 1) ^ 0x07) & 0xFF
        else:
            crc = (crc << 1) & 0xFF
    return crc


def calc_crc8(ver, typ, length, data):
    crc = 0x00
    crc = crc8_update(crc, ver)
    crc = crc8_update(crc, typ)
    crc = crc8_update(crc, length)
    for i in range(length):
        crc = crc8_update(crc, _b(data[i]))
    return crc


def build_frame(typ, payload):
    """Build one USB protocol frame; returns bytearray (Py2/Py3 safe)."""
    if payload is None:
        payload = b""
    length = len(payload)
    if length > USB_PAYLOAD_MAX:
        raise ValueError("payload too long")
    frame = bytearray([USB_SOF0, USB_SOF1, USB_PROTO_VER, typ, length])
    frame.extend(bytearray(payload))
    frame.append(calc_crc8(USB_PROTO_VER, typ, length, payload))
    return frame


class AmiBridgeNode(object):
    def __init__(self):
        rospy.init_node("ami_bridge", log_level=rospy.INFO)

        self.port = rospy.get_param("~serial_port", "/dev/ttyACM0")
        self.baud = int(rospy.get_param("~baudrate", 115200))
        self.pub_rate = float(rospy.get_param("~publish_rate", 1.0))
        self.tx_rate = float(rospy.get_param("~telemetry_rate", 5.0))
        self.reconnect_s = float(rospy.get_param("~reconnect_interval", 2.0))

        self._lock = threading.Lock()
        self._ser_lock = threading.Lock()
        self._ser = None
        self._running = True

        # SELECT highlights a task; START sets the active (running) task
        self._selected = 0
        # Active task, published as task_id. Mirrors /task_manager/active_task
        # (_on_active) so the 1 Hz heartbeat below can never re-arm a task that
        # already auto-completed.
        self._current = 0

        # Telemetry cache (IPC -> AMI)
        self._speed_kmh = 0  # uint16
        self._voltage_hv_x10 = 0  # uint16, 0.1 V (frame TYPE 0x12 = HV)
        self._voltage_lv_x10 = 0  # uint16, 0.1 V (frame TYPE 0x14 = LV)
        self._fault_code = 0
        self._ebs_state = 0
        # USB 链路健康（只判 USB：ser 打开 + 最近一次写成功，不依赖 AMI 心跳帧）
        self._usb_ok = False
        # IPC 故障位（/vcu_bridge/ipc_fault_bits，Int32 = (nod<<8)|sen）
        self._ipc_sen = 0
        self._ipc_nod = 0
        self._ipc_stamp = None

        self._rx_buf = bytearray()

        self.pub_id = rospy.Publisher("~task_id", Int8, queue_size=2, latch=True)
        self.pub_name = rospy.Publisher("~task_name", String, queue_size=2, latch=True)
        self.pub_raw = rospy.Publisher("~task_raw", Int8, queue_size=2, latch=True)
        self.pub_select = rospy.Publisher("~task_select", Int8, queue_size=2, latch=True)
        self.pub_start = rospy.Publisher("~task_start", Int8, queue_size=2)
        self.pub_estop = rospy.Publisher("~task_estop", Int8, queue_size=2)
        self.pub_finish = rospy.Publisher("~task_finish", Int8, queue_size=2)
        self.pub_hb = rospy.Publisher("~heartbeat", Int8, queue_size=2)
        # USB 链路健康（vcu_bridge 订阅，用于 0x1800106 的 B0 0x08 位）
        self.pub_usb_ok = rospy.Publisher("~usb_ok", Bool, queue_size=2, latch=True)

        rospy.Subscriber("/vcu_bridge/speed", Float32, self._on_speed, queue_size=2)
        rospy.Subscriber("/vcu_bridge/hv_voltage", Float32, self._on_voltage_hv, queue_size=2)
        rospy.Subscriber("/vcu_bridge/lv_voltage", Float32, self._on_voltage_lv, queue_size=2)
        rospy.Subscriber("/vcu_bridge/vcu_fault_code", Int8, self._on_fault, queue_size=2)
        rospy.Subscriber("/vcu_bridge/ebs_state", Int8, self._on_ebs, queue_size=2)
        rospy.Subscriber("/task_manager/active_task", Int8, self._on_active, queue_size=2)
        # 任务结束（0=正常完成 1=失败）→ 下发给 AMI，让屏幕显示 FINISHED / FAIL
        rospy.Subscriber("/task_manager/task_done", Int8, self._on_task_done, queue_size=2)
        # 任务"真正开跑"（Go/AS_State==Driving 之后）→ USB 0x17，让 AMI 从 ARMED 切 RUNNING
        rospy.Subscriber("/task_manager/task_started", Int8, self._on_task_started, queue_size=2)
        # IPC 故障位（来自 vcu_bridge）→ USB 0x18，只用于 AMI 的 FAULT 信息行显示
        rospy.Subscriber("/vcu_bridge/ipc_fault_bits", Int32, self._on_ipc_fault, queue_size=2)

        if serial is None:
            rospy.logerr("[ami] pyserial not installed (pip install pyserial)")
            raise RuntimeError("pyserial required")

        rospy.loginfo("[ami] USB CDC on %s @ %d (AMI protocol v1)", self.port, self.baud)

        self._reader = threading.Thread(target=self._read_loop)
        self._reader.daemon = True
        self._reader.start()

        self._tx = threading.Thread(target=self._tx_loop)
        self._tx.daemon = True
        self._tx.start()

        rospy.Timer(rospy.Duration(1.0 / max(self.pub_rate, 0.1)), self._heartbeat)
        # USB 链路健康：独立 5Hz Timer 发布，不依赖串口遥测循环的节奏。
        # （遥测写 USB 偶尔被 CDC flow-control 拖慢，若在 _tx_loop 里发布会出现
        #  >2s 的空档，误触发 vcu_bridge 的 AMI_BRG 位 —— 2026-11-11 实测 ~1Hz/空档 3.7s）
        self._usb_timer = rospy.Timer(rospy.Duration(0.2), self._publish_usb_ok)
        self._publish_task(0, changed=True)
        rospy.loginfo("[ami] Ready")

    # ------------------------------------------------------------------
    # Serial open / TX helper
    # ------------------------------------------------------------------
    def _ensure_open(self):
        with self._ser_lock:
            if self._ser is not None and getattr(self._ser, "is_open", True):
                return True
            try:
                self._ser = serial.Serial(
                    port=self.port,
                    baudrate=self.baud,
                    timeout=0.05,
                    write_timeout=0.2,
                )
                # CDC: purge stale host/device buffers after open
                try:
                    self._ser.reset_input_buffer()
                    self._ser.reset_output_buffer()
                except Exception:
                    pass
                self._usb_ok = True
                rospy.loginfo("[ami] Opened %s", self.port)
                return True
            except Exception as e:
                self._ser = None
                rospy.logwarn_throttle(5.0, "[ami] Open %s failed: %s", self.port, e)
                return False

    def _close_ser(self):
        with self._ser_lock:
            if self._ser is not None:
                try:
                    self._ser.close()
                except Exception:
                    pass
                self._ser = None
                self._usb_ok = False

    def _write_frame(self, typ, payload):
        frame = build_frame(typ, payload)
        with self._ser_lock:
            if self._ser is None:
                self._usb_ok = False
                return False
            try:
                self._ser.write(frame)
                self._usb_ok = True
                return True
            except Exception as e:
                rospy.logwarn_throttle(2.0, "[ami] TX fail: %s", e)
                try:
                    self._ser.close()
                except Exception:
                    pass
                self._ser = None
                self._usb_ok = False
                return False

    def _write_frames(self, frames):
        """一次加锁批量写多帧：减少与读线程抢 _ser_lock 的开销，稳定遥测节奏。"""
        with self._ser_lock:
            if self._ser is None:
                self._usb_ok = False
                return False
            try:
                for typ, payload in frames:
                    self._ser.write(build_frame(typ, payload))
                self._usb_ok = True
                return True
            except Exception as e:
                rospy.logwarn_throttle(2.0, "[ami] TX fail: %s", e)
                try:
                    self._ser.close()
                except Exception:
                    pass
                self._ser = None
                self._usb_ok = False
                return False

    # ------------------------------------------------------------------
    # RX parse
    # ------------------------------------------------------------------
    def _read_loop(self):
        while self._running and not rospy.is_shutdown():
            if not self._ensure_open():
                time.sleep(self.reconnect_s)
                continue
            try:
                with self._ser_lock:
                    ser = self._ser
                    n = ser.in_waiting if ser is not None else 0
                    chunk = ser.read(n if n > 0 else 1) if ser is not None else b""
                if chunk:
                    self._rx_buf.extend(bytearray(chunk))
                    self._process_rx()
            except Exception as e:
                rospy.logwarn_throttle(2.0, "[ami] RX fail: %s", e)
                self._close_ser()
                time.sleep(self.reconnect_s)

    def _process_rx(self):
        while True:
            if len(self._rx_buf) < USB_FRAME_OVERHEAD:
                return

            sof = self._find_sof()
            if sof < 0:
                return
            if sof > 0:
                del self._rx_buf[:sof]

            if len(self._rx_buf) < 5:
                return

            ver = self._rx_buf[2]
            typ = self._rx_buf[3]
            length = self._rx_buf[4]

            if ver != USB_PROTO_VER or length > USB_PAYLOAD_MAX:
                del self._rx_buf[0:1]
                continue

            need = USB_FRAME_OVERHEAD + length
            if len(self._rx_buf) < need:
                return

            data = self._rx_buf[5:5 + length]
            expect = calc_crc8(ver, typ, length, data)
            actual = self._rx_buf[5 + length]
            if expect != actual:
                del self._rx_buf[0:1]
                continue

            self._handle_frame(typ, data)
            del self._rx_buf[:need]

    def _find_sof(self):
        buf = self._rx_buf
        for i in range(len(buf) - 1):
            if buf[i] == USB_SOF0 and buf[i + 1] == USB_SOF1:
                return i
        if len(buf) > 0 and buf[-1] == USB_SOF0:
            self._rx_buf = bytearray([USB_SOF0])
        else:
            self._rx_buf = bytearray()
        return -1

    def _handle_frame(self, typ, data):
        if typ == USB_TYPE_TASK_SELECT:
            if len(data) < 1:
                return
            tid = _b(data[0])
            if tid not in TASK_MAP:
                return
            with self._lock:
                old = self._current
                self._selected = tid
                self._current = tid   # SELECT directly activates task
            self.pub_select.publish(Int8(data=tid))
            self._publish_task(tid, changed=(old != tid))
            rospy.loginfo("[ami] SELECT 0x%02X %s", tid, TASK_NAME.get(tid, "?"))

        elif typ == USB_TYPE_TASK_START:
            if len(data) < 1:
                return
            tid = _b(data[0])
            if tid not in TASK_MAP:
                return
            with self._lock:
                old = self._current
                self._current = tid
                self._selected = tid
            self.pub_start.publish(Int8(data=tid))
            self._publish_task(tid, changed=(old != tid))
            rospy.loginfo("[ami] START 0x%02X %s", tid, TASK_NAME.get(tid, "?"))

        elif typ == USB_TYPE_TASK_ESTOP:
            tid = _b(data[0]) if len(data) >= 1 else 0
            with self._lock:
                self._current = 0
            self.pub_estop.publish(Int8(data=tid))
            self._publish_task(0, changed=True)
            rospy.logwarn("[ami] ESTOP (task 0x%02X)", tid)

        elif typ == USB_TYPE_TASK_FINISH:
            tid = _b(data[0]) if len(data) >= 1 else 0
            with self._lock:
                self._current = 0
            self.pub_finish.publish(Int8(data=tid))
            self._publish_task(0, changed=True)
            rospy.loginfo("[ami] FINISH (task 0x%02X)", tid)

        elif typ == USB_TYPE_HEARTBEAT:
            # optional [knob, task, state]
            self.pub_hb.publish(Int8(data=1))

        else:
            rospy.logdebug("[ami] ignore TYPE 0x%02X len=%d", typ, len(data))

    # ------------------------------------------------------------------
    # Publish helpers / heartbeat
    # ------------------------------------------------------------------
    def _publish_task(self, tid, changed=False):
        name = TASK_MAP.get(tid, "UKN")
        self.pub_id.publish(Int8(data=tid))
        self.pub_name.publish(String(data=name))
        self.pub_raw.publish(Int8(data=tid))
        if changed:
            rospy.loginfo("[ami] Active: [%s] %s", name, TASK_NAME.get(tid, ""))

    def _on_active(self, msg):
        """Mirror task_manager's task state into _current."""
        with self._lock:
            self._current = msg.data

    def _heartbeat(self, _event):
        """Republish task_id at ~1 Hz; vcu_bridge uses it as the AMI liveness beat."""
        with self._lock:
            t = self._current
        self._publish_task(t)

    def _publish_usb_ok(self, _event):
        """USB 链路健康（独立 5Hz Timer）：ok = ser 已打开且最近一次写成功。

        与串口遥测循环解耦 —— 遥测写慢/卡顿不再拉长本话题的发布间隔，
        避免 vcu_bridge 把 AMI_BRG(0x04) 误判为"ami_bridge 节点不活"。
        """
        try:
            self.pub_usb_ok.publish(Bool(data=bool(self._usb_ok and self._ser is not None)))
        except Exception:
            pass

    # ------------------------------------------------------------------
    # IPC -> AMI telemetry TX
    # ------------------------------------------------------------------
    def _on_speed(self, msg):
        # VCU speed is m/s → AMI expects km/h uint16 LE
        kmh = int(round(abs(msg.data) * 3.6))
        if kmh < 0:
            kmh = 0
        if kmh > 65535:
            kmh = 65535
        with self._lock:
            self._speed_kmh = kmh

    def _on_voltage_hv(self, msg):
        # AMI expects 0.1 V units (frame TYPE 0x12 VOLTAGE_HV)
        x10 = int(round(msg.data * 10.0))
        if x10 < 0:
            x10 = 0
        if x10 > 65535:
            x10 = 65535
        with self._lock:
            self._voltage_hv_x10 = x10

    def _on_voltage_lv(self, msg):
        # AMI expects 0.1 V units (frame TYPE 0x14 VOLTAGE_LV)
        x10 = int(round(msg.data * 10.0))
        if x10 < 0:
            x10 = 0
        if x10 > 65535:
            x10 = 65535
        with self._lock:
            self._voltage_lv_x10 = x10

    def _on_ipc_fault(self, msg):
        """IPC 故障位（Int32 = (nod<<8)|sen）→ 缓存，5Hz 随遥测一起下发 USB 0x18。"""
        v = int(msg.data)
        with self._lock:
            self._ipc_sen = v & 0xFF
            self._ipc_nod = (v >> 8) & 0xFF
        self._ipc_stamp = rospy.Time.now()

    def _on_fault(self, msg):
        with self._lock:
            self._fault_code = int(msg.data) & 0xFF

    def _on_ebs(self, msg):
        with self._lock:
            self._ebs_state = int(msg.data) & 0xFF

    def _on_task_done(self, msg):
        """任务结束通知 → USB 0x16 TASK_DONE（0=完成 1=失败），AMI 显示 FINISHED / FAIL。

        完成判定在 task_manager 侧（各任务判据不同）；这里只做转发。
        """
        code = int(msg.data) & 0xFF
        rospy.loginfo("[ami] task_done code=%d -> USB 0x16", code)
        self._write_frame(USB_TYPE_TASK_DONE, struct.pack("B", code))

    def _on_task_started(self, msg):
        """任务真正开跑（IPC 侧 Go 之后）→ USB 0x17 TASK_RUN(task_id)。

        与固件的 ARM/RUN 两段式对齐：AMI 收到才从 ARMED 切 RUNNING 并开始计时，
        这样屏上的 RUNNING / 计时起点 = Go，而不是"选中后 4 秒"。
        """
        tid = int(msg.data) & 0xFF
        rospy.loginfo("[ami] task_started 0x%02X -> USB 0x17", tid)
        self._write_frame(USB_TYPE_TASK_RUN, struct.pack("B", tid))

    def _tx_loop(self):
        period = 1.0 / max(self.tx_rate, 0.1)
        while self._running and not rospy.is_shutdown():
            # USB 链路健康由独立 Timer(_publish_usb_ok) 发布；这里只管串口是否还在
            ok = bool(self._usb_ok and self._ser is not None)
            if not ok:
                time.sleep(period)
                continue
            with self._lock:
                spd = self._speed_kmh
                volt_hv = self._voltage_hv_x10
                volt_lv = self._voltage_lv_x10
                fault = self._fault_code
                ebs = self._ebs_state
                sen = self._ipc_sen
                nod = self._ipc_nod
                ipc_stamp = self._ipc_stamp
            # vcu_bridge 死了则故障位不再更新：用 B1 0x10(VCU_BRG) 兜底，别让屏一直显示旧值
            if ipc_stamp is None or (rospy.Time.now() - ipc_stamp).to_sec() > 3.0:
                nod |= 0x10
            # ★ 一 次加锁批量写 5 帧（原来逐帧各抢一次 _ser_lock，与读线程争锁会拖慢节奏）
            # 注意：0x13 FAULT 帧不再发送 —— 固件收到非零会进 FAULT 状态并回发 ESTOP；
            #       VCU Fault_Info 统一走 0x18 第 3 字节（只更新 FAULT 行，不打断任务）。
            self._write_frames([
                (USB_TYPE_SPEED, struct.pack("<H", spd)),
                (USB_TYPE_VOLTAGE, struct.pack("<H", volt_hv)),     # 0x12 -> AMI HV
                (USB_TYPE_VOLTAGE_LV, struct.pack("<H", volt_lv)),  # 0x14 -> AMI LV
                (USB_TYPE_EBS_STATE, struct.pack("B", ebs)),        # 0x15 -> AMI EBS
                # 0x18: sen, nod, VCU Fault_Info 原码（第 3 字节；0=正常/清除）
                (USB_TYPE_IPC_FAULT, struct.pack("BBB", sen, nod, fault & 0xFF)),
            ])
            time.sleep(period)

    def shutdown(self):
        self._running = False
        self._close_ser()
        rospy.loginfo("[ami] Stopped")


if __name__ == "__main__":
    node = None
    try:
        node = AmiBridgeNode()
        rospy.spin()
    except (rospy.ROSInterruptException, KeyboardInterrupt):
        pass
    except Exception as e:
        rospy.logerr("[ami] Fatal: %s", e)
        import traceback
        traceback.print_exc()
    finally:
        if node:
            node.shutdown()
