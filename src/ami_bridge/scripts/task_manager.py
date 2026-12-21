#!/usr/bin/env python
# -*- coding: utf-8 -*-
import os, signal, subprocess, threading, time
import rospy
from std_msgs.msg import Bool, Int8, String
from geometry_msgs.msg import Twist

# 同目录脚本按绝对路径直接调用，不走 rosrun —— devel/ 和 src/ 下同名脚本会让 rosrun
# 弹 "non-unique executable" 菜单并读 stdin，这里没人应答，进程会永久挂住
# （_mon 用 poll() 判断存活，于是永远不报退出码，任务永远不 auto-complete）。
_SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))

# subprocess.DEVNULL 是 Python 3.3 才有的常量，Melodic 跑的是 python2.7，直接用会
# AttributeError，并被 _spawn 的 except 吞成 "[tm] xxx: 'module' object has no
# attribute 'DEVNULL'"。用 os.devnull 开一个全局句柄，py2/py3 通用。
_DEVNULL = open(os.devnull, "r")


def _bool_param(name, default):
    """读 bool 型 rosparam：字符串 "false" 不能直接用 bool()（bool("false")=True）。"""
    v = rospy.get_param(name, default)
    if isinstance(v, ("".__class__, u"".__class__)):
        return v.strip().lower() not in ("0", "false", "no", "off", "")
    return bool(v)


# Task IDs match AMI_project/App/sm/ami_manager.h
TASK_CN = {0x00:"无任务",0x01:"直线加速",0x02:"八字绕环",0x03:"高速循迹",0x04:"EBS制动",0x05:"车检",0x06:"手动驾驶"}

class TaskManager(object):
    def __init__(self):
        rospy.init_node("task_manager", log_level=rospy.INFO)
        self.stop_timeout = rospy.get_param("~stop_timeout", 3.0)
        # —— ARM / RUN 两段式（2026-10-29）——
        #   选择/确认任务时只"装填"（_armed），不拉起任何进程；等 VCU 把 AS_State 推进到
        #   Driving（AS Ready→Driving = Go + 5s 延迟同时满足）才真正启动任务脚本
        #   ⇒ 脚本自己的 t0 恰好是 Go，写死时间轴的任务（八字回放、车检正弦）不会在
        #   Go 之前就把路径/波形跑掉。
        #   规则依据：AV 2.6.4 进 Driving 后必须立即起步 —— 所以用 50Hz 轮询触发（≤20ms）。
        #   ~require_as_driving=false 用于没有 VCU 的纯台架（装填即启动）。
        _req = rospy.get_param("~require_as_driving", True)
        if isinstance(_req, ("".__class__, u"".__class__)):
            # rosparam 若被写成字符串 "false"，bool("false") 会是 True —— 显式按字符串解
            _req = _req.strip().lower() not in ("0", "false", "no", "off")
        self._require_as  = bool(_req)
        self._as_driving  = int(rospy.get_param("~as_driving_state", 2))
        self._arm_timeout = float(rospy.get_param("~arm_timeout", 300.0))
        self._armed       = 0        # 已装填、等 Go 的任务号（0 = 无）
        self._armed_stamp = 0.0      # 装填时刻（rospy.get_time()），用于超时
        self._as          = None     # 最后一次收到的 AS_State（None = 还没收到）
        self._lock = threading.Lock()
        self._task = 0x00
        self._procs = []
        self._done_for = None      # 已上报结束的任务号：防止同一次结束被上报两遍
        self._cmd_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        self._sp = rospy.Publisher("~status", String, queue_size=2, latch=True)
        self._status_txt = "Init"    # 最近一次状态文本（1Hz 心跳重发用）
        self._ap = rospy.Publisher("~active_task", Int8, queue_size=2, latch=True)
        # 任务结束事件（0=正常完成 1=失败）：ami_bridge 订阅后经 USB 0x16 通知 AMI 显示。
        # 故意不 latch —— 否则 ami_bridge 一重启就会把正在跑任务的 AMI 直接打成 FINISHED。
        self._dp = rospy.Publisher("~task_done", Int8, queue_size=2)
        # 任务"真正开跑"事件（Go/AS_State==Driving 之后才发）：ami_bridge 订阅后经
        # USB 0x17 通知 AMI 把显示从 ARMED 切到 RUNNING 并开始计时 —— 与固件的
        # ARM/RUN 两段式对齐，避免"还没 Go 屏上就显示在跑、计时多算一截"。
        self._tsp = rospy.Publisher("~task_started", Int8, queue_size=2)
        # ---- 直线加速（任务 1）直发执行层参数 / 刹车发布（2026-11-11）----
        #  转矩 + 固定小转角由 accel_cmd.py 发到 /skidpad/cmd_torque|cmd_steer，
        #  vcu_bridge 已有对应直发接口；这些参数只透传给 adapter，vcu/yolo 不改。
        self._accel_enable = _bool_param("~accel_enable", True)
        self._accel_script = rospy.get_param("~accel_script", "")
        self._accel_lost_frames = int(rospy.get_param("~accel_lost_frames", 150))
        # 默认 327（地面用）；台架调试可启动时传 _accel_torque:=50 覆盖
        self._accel_torque = float(rospy.get_param("~accel_torque", 327.0))
        self._accel_steer_deg = float(
            rospy.get_param("~accel_steer_wheel_deg", 2.0))
        self._accel_steer_sign = float(rospy.get_param("~accel_steer_sign", 1.0))
        self._accel_deadband = float(rospy.get_param("~accel_deadband_rad", 0.005))
        self._accel_rate = float(rospy.get_param("~accel_publish_rate", 50.0))
        self._accel_yolo_to = float(rospy.get_param("~accel_yolo_timeout", 0.3))
        self._accel_stop_wait = float(rospy.get_param("~accel_stop_wait", 5.0))
        self._accel_brake_tail = float(rospy.get_param("~accel_brake_tail", 1.0))
        self._accel_brake_topic = rospy.get_param(
            "~accel_brake_topic", "/cmd_brake")
        self._bp = rospy.Publisher(self._accel_brake_topic, Int8, queue_size=2)
        # ---- 高速循迹（任务 3）执行层参数（2026-11-11）----
        #   感知 = high_speed_tracking（逆透视 BEV 中线），执行 = track_cmd.py
        #   （转矩 + 方向盘角，与任务 1 同一个车端接口 /skidpad/cmd_torque|cmd_steer）。
        #   yolo_trt_cone_follower 不再直接驱动任务 3 —— 车端 VCU 把 0x1800105
        #   B0-1 当转矩解释，yolo 的 0.3~1.5 m/s 在转矩语义下几乎不出力。
        self._track_enable = _bool_param("~track_enable", True)
        self._track_script = rospy.get_param("~track_script", "")
        self._track_engine = rospy.get_param("~track_engine_path", "")
        self._track_torque = float(rospy.get_param("~track_torque", 150.0))
        self._track_lookahead = float(
            rospy.get_param("~track_lookahead_m", 1.5))
        self._track_steer_sign = float(rospy.get_param("~track_steer_sign", 1.0))
        self._track_rate = float(rospy.get_param("~track_publish_rate", 20.0))
        self._track_cent_to = float(
            rospy.get_param("~track_centerline_timeout", 0.3))
        # 丢线保护：连续丢线该时长（秒）且此前循迹过 -> track_cmd 发 run_finished
        self._track_lost_s = float(rospy.get_param("~track_lost_s", 5.0))
        # 任务 3 收尾（与任务 1 同款）：先刹车 -> 等停 -> TaskFinish -> 释放刹车
        self._track_stop_wait = float(rospy.get_param("~track_stop_wait", 5.0))
        self._track_brake_tail = float(rospy.get_param("~track_brake_tail", 1.0))
        rospy.Subscriber("/ami_bridge/task_id", Int8, self._on_task, queue_size=2)
        rospy.Subscriber("/vcu_bridge/as_state", Int8, self._on_as_state, queue_size=2)
        # 任务 1/3 的完成信号：yolo 节点判定冲线（连续丢线超阈值且此前正常循迹过）
        rospy.Subscriber("/yolo_trt_cone_follower/run_finished", Bool,
                         self._on_run_finished, queue_size=2)
        # idle守护线程：idle时50Hz发零速（保证任何残留节点都压不住）
        self._idle_running = True
        self._guard = threading.Thread(target=self._idle_loop)
        self._guard.daemon = True
        self._guard.start()

        self._say("Ready")
        rospy.on_shutdown(self._sd)

    def _idle_loop(self):
        r = rospy.Rate(50)
        z = Twist()
        hb = 0
        while self._idle_running and not rospy.is_shutdown():
            with self._lock:
                if self._task == 0x00:
                    self._cmd_pub.publish(z)
                armed = self._armed
                armed_for = (rospy.get_time() - self._armed_stamp) if armed else 0.0
                as_state = self._as
            hb += 1
            if hb % 50 == 0:   # 1 Hz 心跳：vcu_bridge 用 /task_manager/status 判 TASK_MGR 位
                self._sp.publish(String(data=self._status_txt))
            # —— 已装填（ARM）但还没发射：在这里做 50Hz 状态机 ——
            if armed:
                if as_state == 3:
                    # 急停优先：AS 进 Emergency 后绝不能再发射任务
                    rospy.logwarn("[tm] AS_Emergency —— 放弃已装填的 0x%02X（不发射）", armed)
                    with self._lock: self._armed = 0
                elif self._arm_timeout > 0 and armed_for > self._arm_timeout:
                    # 一直等不到 Go：不能让任务永远挂 ARMED（操作员会以为在跑）
                    rospy.logwarn("[tm] ARMED 0x%02X 等 AS_State==%d(Go) 已 %.0fs —— 超时放弃",
                                  armed, self._as_driving, armed_for)
                    with self._lock: self._armed = 0
                    self._set(0); self._say("ARM TIMEOUT")
                elif as_state == self._as_driving:
                    # ★ Go 生效：VCU 已进 AS Driving ⇒ 立刻发射（≤20ms）
                    with self._lock:
                        tid = self._armed
                        self._armed = 0
                    if tid: self._run(tid)
            r.sleep()

    def _on_as_state(self, msg):                            
        """VCU AS_Emergency -> emergency stop."""            
        self._as = msg.data
        if msg.data == 3 and self._task != 0:                
            rospy.logwarn("[tm] AS_Emergency — stopping")   
            self._stop_all(force=True)                      # 急停：直接 SIGKILL，不等优雅退出
            self._set(0)                                   
            self._say("Emergency")                          
                               
    def _on_task(self, msg):
        tid = msg.data
        with self._lock: old = self._task
        if tid == old: return
        rospy.loginfo("[tm] Req 0x%02X %s", tid, TASK_CN.get(tid,"?"))
        # ★ 先清装填再 _stop_all()：否则 _stop_all 的 ~0.6s 窗口里，idle 循环可能看到
        #   "旧的 armed + AS==2" 而把上一个任务发射出去（与本次切换打架）。
        with self._lock:
            self._armed = 0; self._armed_stamp = 0.0
        self._stop_all()
        # 这里不能 _set(0)：_stop_all 要花 ~0.6s，而 ami_bridge 的 1Hz 心跳会把
        # active_task 的中间态 0 当成新指令回灌，正好在这个窗口里把刚起来的任务杀掉
        # （症状：任务启动 3ms 后紧跟一条 Req 0x00）。让 _task 在切换期间保持旧值，
        # 回灌的 0 就会撞上上面的 `if tid == old: return` 而被忽略。
        if tid == 0:
            with self._lock:
                self._armed = 0; self._armed_stamp = 0.0
            self._set(0); self._say("Idle"); return
        # —— 装填（ARM）：_set(tid) 让 AMI/vcu_bridge 立刻看到"任务已选"
        #    （vcu_bridge 会发 TASK_DOWN 事件帧），但**不 spawn 任何进程**；
        #    真正启动交给 _idle_loop → _run()（等 AS_State==Driving）。
        with self._lock:
            self._armed = tid
            self._armed_stamp = rospy.get_time()
        self._set(tid)
        self._say("ARMED %s" % TASK_CN.get(tid, "?"))
        # 三种情况装填后立刻启动，不必等 Go：
        #   ① 台架 ~require_as_driving:=false；② 手动驾驶(0x06) 不走 AS Driving；
        #   ③ 装填这一刻 AS_State 已经是 Driving（Go 早于选任务）。
        if (not self._require_as) or tid == 6 or self._as == self._as_driving:
            with self._lock:
                self._armed = 0; self._armed_stamp = 0.0
            if not self._require_as:
                rospy.logwarn("[tm] ~require_as_driving=false（台架模式）—— 装填后直接启动")
            elif tid == 6:
                rospy.loginfo("[tm] 手动驾驶不走 AS Driving 门控 —— 直接生效")
            else:
                rospy.loginfo("[tm] 装填时 AS_State 已是 %d —— 立即启动", self._as_driving)
            self._run(tid)

    def _run(self, tid):
        """Go 已生效 → 真正拉起任务进程；任务脚本自己的 t0 就从此刻开始。"""
        with self._lock:
            # 发射前再确认一次：这期间可能已被取消(0)或切到别的任务
            if self._task != tid:
                rospy.logwarn("[tm] GO 时任务已被取消/切换（现为 0x%02X）—— 不启动 0x%02X",
                              self._task, tid)
                return
        rospy.loginfo("[tm] GO (as_state=%s) -> RUN 0x%02X %s",
                      self._as, tid, TASK_CN.get(tid, "?"))
        if not self._start(tid):
            self._set(0); self._say("FAIL")
        else:
            # 通知 AMI：任务真正开跑（屏显 ARMED → RUNNING，计时从此刻起）
            self._tsp.publish(Int8(data=tid))

    def _start(self, tid):
        if tid == 1: return self._accel()
        if tid == 2: return self._skidpad()
        if tid == 3: return self._track()
        if tid == 4: return self._ebs()
        if tid == 5: return self._insp()
        if tid == 6: self._set(6,"MANUAL"); self._say("Manual"); return True
        rospy.logwarn("[tm] NI:0x%02X", tid); return False

    def _accel(self):
        p = rospy.get_param("~accel_onnx_path","")
        e = rospy.get_param("~accel_engine_path","")
        if not e:
            # 2026-11-04 交接的 3 类 YOLOv8n engine（0=bc 蓝 / 1=rc 红橙 / 2=yc 黄）
            c = "/home/agilex/catkin_ws/deploy_xavier/deploy_xavier/best_v8n_3c_640_fp16.engine"
            if os.path.isfile(c): e = c
        if not e and not p:
            c = "/home/agilex/catkin_ws/models/best.onnx"
            if os.path.isfile(c): p = c
        # 任务 1 专用参数：无雷达、正速度、3 类模型阈值、丢线保持帧数（~accel_lost_frames）
        args = ["roslaunch","scout_deeplearning","yolo_trt_cone_follower.launch",
                "enable_rslidar:=false","drive_sign:=1.0",
                "conf_thres:=0.55",
                "speed_reset_lost_frames:=%d" % self._accel_lost_frames]
        if e: args.append("engine_path:=%s"%e)
        elif p: args.append("onnx_path:=%s"%p)
        ms = float(rospy.get_param("~accel_max_speed", 0.0))
        if ms > 0.0: args.append("max_speed:=%s"%ms)
        if not self._spawn(args,"accel"):
            return False
        self._set(1,"ACCEL"); self._say("ACCEL")
        # 直发执行层（恒定转矩 + 固定小转角）：只在任务 1 启动；
        # 启不来就判任务失败（否则车不会动，操作员会以为在跑）。
        if self._accel_enable and not self._spawn_accel_cmd():
            rospy.logerr("[tm] accel_cmd 启动失败 —— 直线加速不会发转矩，按失败处理")
            self._stop_all()
            return False
        return True

    def _spawn_accel_cmd(self):
        """启动 accel_cmd.py（任务 1 专用；参数全部透传为节点私有参数）。"""
        if not self._accel_script:
            script = os.path.join(_SCRIPT_DIR, "accel_cmd.py")
        else:
            script = str(self._accel_script)
        if not os.path.isfile(script):
            rospy.logerr("[tm] accel_cmd 不存在: %s", script)
            return False
        args = [script,
                "_torque:=%s" % self._accel_torque,
                "_steer_wheel_deg:=%s" % self._accel_steer_deg,
                "_steer_sign:=%s" % self._accel_steer_sign,
                "_deadband_rad:=%s" % self._accel_deadband,
                "_publish_rate:=%s" % self._accel_rate,
                "_yolo_timeout:=%s" % self._accel_yolo_to]
        return self._spawn(args, "accel_cmd")

    def _ebs(self):
        spd = rospy.get_param("~ebs_speed", 1.0)
        args = [os.path.join(_SCRIPT_DIR, "ebs_test.py"), "_speed:=%s" % spd]
        if self._spawn(args, "ebs"):
            self._set(4, "EBS"); self._say("EBS accel %.1f m/s" % spd); return True
        return False

    def _track(self):
        """高速循迹（任务 3）：高循迹 BEV 感知 + track_cmd 转矩/方向盘角执行层。

        2026-11-11 起不再用 yolo_trt_cone_follower 直发 /cmd_vel：车端 VCU 把
        0x1800105 B0-1 当【转矩】解释（地面 ~150 才动），yolo 发的 linear.x
        0.3~1.5 等于不出力。转向/转矩改由 track_cmd.py 经 /skidpad/cmd_* 直发；
        yolo 仍只用于任务 1（直线加速）。
        完成信号仍走 /yolo_trt_cone_follower/run_finished，_mon/_finish 判据不变。
        """
        e = self._track_engine
        if not e:
            # 2026-11-04 交接的 3 类 YOLOv8n engine（0=bc 蓝 / 1=rc 红橙 / 2=yc 黄）
            c = ("/home/agilex/catkin_ws/deploy_xavier/deploy_xavier/"
                 "best_v8n_3c_640_fp16.engine")
            if os.path.isfile(c):
                e = c
        args = ["roslaunch", "high_speed_tracking",
                "high_speed_tracking.launch",
                "model_backend:=tensorrt",
                "image_topic:=/camera/color/image_raw"]
        if e:
            args.append("engine_path:=%s" % e)
        if not self._spawn(args, "track"):
            return False
        self._set(3, "TRACK"); self._say("Trackdrive")
        # 执行层：起不来就判任务失败（否则车不会动，操作员会以为在跑）
        if self._track_enable and not self._spawn_track_cmd():
            rospy.logerr("[tm] track_cmd 启动失败 —— 高速循迹不会发转矩，按失败处理")
            self._stop_all()
            return False
        return True

    def _spawn_track_cmd(self):
        """启动 track_cmd.py（任务 3 专用；参数全部透传为节点私有参数）。"""
        if not self._track_script:
            script = os.path.join(_SCRIPT_DIR, "track_cmd.py")
        else:
            script = str(self._track_script)
        if not os.path.isfile(script):
            rospy.logerr("[tm] track_cmd 不存在: %s", script)
            return False
        args = [script,
                "_torque:=%s" % self._track_torque,
                "_lookahead_m:=%s" % self._track_lookahead,
                "_steer_sign:=%s" % self._track_steer_sign,
                "_publish_rate:=%s" % self._track_rate,
                "_centerline_timeout:=%s" % self._track_cent_to,
                "_run_finished_lost_s:=%s" % self._track_lost_s]
        return self._spawn(args, "track_cmd")

    def _insp(self):
        """Inspection: slow spin + sine steer, 28s, auto-complete."""
        args = [os.path.join(_SCRIPT_DIR, "inspection.py")]
        if self._spawn(args, "insp"):
            self._set(5, "INSP"); self._say("Inspection running"); return True
        return False

    def _skidpad(self):
        pf = rospy.get_param("~skidpad_path_file","")
        rospy.loginfo("[tm] odom...")
        if not self._spawn(["roslaunch","scout_imu_odom","imu_odom.launch"],"odom"):
            self._stop_all(); return False
        rospy.sleep(2.0)
        rospy.loginfo("[tm] replay...")
        args = ["roslaunch","scout_imu_ins","imu_ins.launch","operation:=replay"]
        if pf: args.append("path_file:=%s"%pf)
        if not self._spawn(args,"ins"):
            self._stop_all(); return False
        self._set(2,"SKIDPAD"); self._say("SKIDPAD"); return True

    def _spawn(self, args, name):
        rospy.loginfo("[tm] + %s", name)
        try:
            p = subprocess.Popen(args, stdin=_DEVNULL,
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                preexec_fn=os.setsid if hasattr(os,"setsid") else None)
        except Exception as e:
            rospy.logerr("[tm] %s: %s", name, e); return False
        with self._lock: self._procs.append({"p":p,"n":name})
        t = threading.Thread(target=self._mon, args=(p,name)); t.daemon = True; t.start()
        return True

    def _mon(self, proc, name):
        while proc.poll() is None: proc.stdout.readline()
        rc = proc.wait()
        rospy.logwarn("[tm] - %s (%d)", name, rc)
        with self._lock:
            # 进程若已被 _stop_all() 从 _procs 里清掉，说明这次退出是任务切换/取消/
            # 正常完成的收尾，不是独立事件 —— 不能上报（否则就是在制造假完成）。
            alive = any(e["p"] is proc for e in self._procs)
            self._procs = [e for e in self._procs if e["p"] is not proc]
            task = self._task
        if not alive or task == 0:
            return
        # 完成判据按任务分派（对应各任务的"自然结束"方式）：
        if task == 2 and name == "ins":          # 八字：回放进程正常退出（imu_path_nav 已改为跑完即退）
            self._finish(0 if rc == 0 else 1, "imu_ins exit rc=%d" % rc)
        elif task == 2 and name == "odom":       # 八字的里程计中途挂掉 → 任务已废
            self._finish(1, "imu_odom exit rc=%d" % rc)
        elif task == 5 and name == "insp":       # 车检：28s 后自行退出
            self._finish(0 if rc == 0 else 1, "inspection exit rc=%d" % rc)
        elif task in (1, 3):                     # 加速/循迹：正常完成靠 run_finished，
            self._finish(1, "%s exit rc=%d w/o run_finished" % (name, rc))
        else:
            rospy.loginfo("[tm] task 0x%02X: %s exited rc=%d (no completion rule)",
                          task, name, rc)

    def _on_run_finished(self, msg):
        """yolo 节点冲线判定：连续丢线超阈值且此前正常循迹过 → 任务 1/3 完成。"""
        if not msg.data:
            return
        with self._lock:
            task = self._task
            armed = self._armed
        if armed:
            # 装填阶段（进程还没起、等 Go）不接受冲线信号：上一轮 yolo 的 latch 消息
            # 可能在切换瞬间还排在回调队列里，会误报一次假完成。
            return
        if task in (1, 3):
            self._finish(0, "run_finished (task 0x%02X)" % task)

    def _finish(self, code, why):
        """任务结束：code 0=正常完成 1=失败。两件后果：

        ① _set(0) → /task_manager/active_task 归零 → vcu_bridge 发 CAN TaskFinish
           （0x1800106 B3），VCU 才能从 AS Driving 进 AS Finished；
        ② ~task_done → ami_bridge 经 USB 0x16 通知 AMI 显示 FINISHED / FAIL。

        规则依据：
        - D 15.1.6：停止后 30s 内未进入"完成状态"即判不安全停止（USS，直线加速/八字
          为 DQ、高速循迹为 DNF）→ 所以**异常退出也必须走结束流程**，不能不报；
        - AV 2.6.2：禁止定义或使用任何额外 AS 状态或转换路径 → "失败"只能是 AMI 的
          显示层概念，不能是一个新的 AS 状态。
        """
        with self._lock:
            task = self._task
            if task == 0:
                return
            if self._done_for == task:
                # 同一次运行的重复上报必须挡住（任务 2 的 ins+odom、任务 1/3 的
                # run_finished + 进程退出），但不能静默 —— 静默会掩盖"任务结束后
                # _task 没归零"这类回归（症状：门开着、0x1800105 载荷恒零）。
                rospy.logwarn("[tm] 0x%02X 已上报过结束(%s) —— 忽略重复上报", task, why)
                return
            self._done_for = task
            self._armed = 0
            self._armed_stamp = 0.0
        if task in (1, 3):
            # 任务 1/3 收尾：先刹车 → 等车停 → 再发 TaskFinish → 释放刹车。
            # 放独立线程，避免在 ROS 回调里阻塞（刹车等待 ~5 s）。
            t = threading.Thread(target=self._finish_stop_sequence,
                                 args=(task, code, why))
            t.daemon = True
            t.start()
            return
        if code == 0:
            rospy.loginfo("[tm] COMPLETE 0x%02X (%s)", task, why)
            self._say("Done")
        else:
            rospy.logerr("[tm] FAILED 0x%02X (%s)", task, why)
            self._say("FAIL")
        self._set(0)                        # 先归零：vcu_bridge 立刻开始发 TaskFinish 脉冲
        self._dp.publish(Int8(data=code))   # 通知 ami_bridge → USB 0x16 → AMI 显示
        self._stop_all()                    # 再清子进程；_procs 清空后 _mon 不会重复上报

    def _finish_stop_sequence(self, task, code, why):
        """任务 1/3 收尾：先刹车 → 等停 → TaskFinish → 保持 → 释放。

        顺序依据（2026-11-11 使用者要求）：刹车请求（0x1800105 B4-B5）要先于
        TaskFinish（0x1800106 B3）；等车基本停住后再让 VCU 进 AS Finished。
        刹车是常规制动请求（非 EBS），不会进 AS Emergency、不影响其它状态。
        vcu_bridge 在 active_task 归零时**不清刹车**（只有切新任务才清），
        所以释放必须由本函数在最后发 /cmd_brake=0。
        任务 1 与任务 3 共用本流程，等待时长各自可配（~accel_* / ~track_*）。
        """
        if task == 1:
            stop_wait = self._accel_stop_wait
            brake_tail = self._accel_brake_tail
        else:
            stop_wait = self._track_stop_wait
            brake_tail = self._track_brake_tail
        try:
            rospy.logwarn("[tm] 0x%02X brake -> wait %.1fs before TaskFinish",
                          task, float(stop_wait))
            self._bp.publish(Int8(data=1))
            rospy.sleep(max(0.0, float(stop_wait)))
            with self._lock:
                still = (self._task == task)
            if not still:
                # 等待期间任务被取消/切换：不覆盖新任务；刹车释放掉避免卡死
                rospy.logwarn("[tm] 0x%02X finish: task 已变化，放弃本次收尾并释放刹车",
                              task)
                self._bp.publish(Int8(data=0))
                return
            if code == 0:
                rospy.loginfo("[tm] COMPLETE 0x%02X (%s)", task, why)
                self._say("Done")
            else:
                rospy.logerr("[tm] FAILED 0x%02X (%s)", task, why)
                self._say("FAIL")
            self._set(0)                        # 此时 vcu_bridge 才发 TaskFinish 脉冲
            self._dp.publish(Int8(data=code))   # ami_bridge → USB 0x16
            self._stop_all()                    # 杀 yolo / accel_cmd / 高循迹 / track_cmd
            tail = max(0.0, float(brake_tail))
            if tail > 0.0:
                rospy.sleep(tail)
            self._bp.publish(Int8(data=0))      # 释放刹车
            rospy.loginfo("[tm] 0x%02X brake released", task)
        except Exception as e:
            rospy.logerr("[tm] 0x%02X finish_sequence: %s", task, e)
            try:
                self._bp.publish(Int8(data=0))
            except Exception:
                pass

    def _stop_all(self, force=False):
        """停止所有子进程 + pkill 兜底。

        force=False：先 SIGINT 给优雅退出机会（adapter 会发 0），超时再 SIGKILL。
        force=True ：直接 SIGKILL（只给急停 AS_Emergency 用 —— 不能等 3 s）。
        """
        with self._lock: procs = list(reversed(self._procs))
        for e in procs:
            if force:
                self._kill_now(e["p"], e["n"])
            else:
                self._kill(e["p"], e["n"])
        with self._lock: self._procs = []
        # idle守护已在50Hz发零速 — 等0.3s让imu_ins的/c/vel清空
        rospy.sleep(0.3)
        # 确保残留节点真死
        os.system("pkill -9 -f imu_path_nav")
        os.system("pkill -9 -f imu_odom_node")
        os.system("pkill -9 -f yolo_trt_cone")
        os.system("pkill -9 -f accel_cmd")          # 任务 1 直发层（2026-11-11 漏了兜底）
        os.system("pkill -9 -f high_speed_tracking_node")
        os.system("pkill -9 -f high_speed_tracking.launch")
        os.system("pkill -9 -f track_cmd")
        os.system("pkill -9 -f ebs_test")
        rospy.sleep(0.2)
        rospy.loginfo("[tm] STOP")

    def _kill(self, proc, name):
        """先 SIGINT 给机会优雅退出（adapter 的 _shutdown 会发 0），超时再 SIGKILL。

        ⚠️ 不能用 proc.wait(timeout=...)：车上 python2.7 的 Popen.wait() 没有
        timeout 参数（3.3+ 才有），会 TypeError 被吞掉 → 直接 SIGKILL，
        "优雅收尾"从未生效。这里改成自己轮询 poll()。
        """
        if proc.poll() is not None: return
        rospy.loginfo("[tm] kill %s pid=%d", name, proc.pid)
        try:
            if hasattr(os,"killpg"): os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            else: proc.send_signal(signal.SIGINT)
        except Exception as e:
            rospy.logwarn("[tm] kill %s: SIGINT 发送失败: %s", name, e)
        deadline = time.time() + max(0.0, float(self.stop_timeout))
        while proc.poll() is None and time.time() < deadline:
            time.sleep(0.05)
        if proc.poll() is not None:
            return
        rospy.logwarn("[tm] kill %s: SIGINT 后 %.1fs 未退出 —— SIGKILL",
                      name, float(self.stop_timeout))
        try:
            if hasattr(os,"killpg"): os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            else: proc.kill()
            proc.wait()
        except Exception as e:
            rospy.logwarn("[tm] kill %s: SIGKILL 失败/回收异常: %s", name, e)

    def _set(self, tid, n=""):
        with self._lock:
            # 值没变就不重复发（_ap 是 latch，重复发只会让 active_task 出现多余的
            # 5→5、0→0 抖动；装填和真正启动都会走到这里，靠这个去重）。
            changed = (self._task != tid)
            self._task = tid
            if tid != 0:
                # 新一轮任务开始 → 解除上一轮的"已上报结束"锁。_done_for 原先永不清零，
                # 于是同一任务第二次跑完时 _finish() 直接 return：不 _set(0) → idle 守护
                # 不再灌零、vcu_bridge 拿不到归零沿（不发 TaskFinish/~task_done），而任务
                # 进程已自行退出 → /cmd_vel 没人喂 → 载荷被看门狗归零（"门开着恒零"）。
                # 按"每轮任务"清零不影响防重复：同一次运行的重复上报仍被 _finish 挡住。
                self._done_for = None
        if changed:
            self._ap.publish(Int8(data=tid))

    def _say(self, txt):
        self._status_txt = txt
        self._sp.publish(String(data=txt)); rospy.loginfo("[tm] %s", txt)

    def _sd(self):
        """进程退出钩子（rosnode kill / Ctrl-C / 异常退出）：**必须把子进程一起杀掉**。

        为什么不调 _stop_all()：它里面有 rospy.sleep()，shutdown 期间可能被打断/抛
        ROSInterruptException；这里要的是一次性同步清理，不能依赖 sleep。

        这是"task_manager 先死、子进程还活着"场景的唯一防线 —— 留下的 orphan
        accel_cmd / track_cmd 会通过 vcu_bridge 的"直发接口新鲜就接管"继续驱动车辆，
        yolo 也会继续往 /cmd_vel 喂命令。全部 SIGKILL 进程组 + pkill 兜底。
        """
        try:
            self._idle_running = False
        except Exception:
            pass
        with self._lock:
            procs = list(reversed(self._procs))
            self._procs = []
            self._task = 0x00
            self._armed = 0
        for e in procs:
            self._kill_now(e["p"], e["n"])
        # 快照之外/进程组漏掉的兜底（argv[0] 是绝对路径，pkill -f 能匹配）
        os.system("pkill -9 -f yolo_trt_cone")
        os.system("pkill -9 -f accel_cmd")
        os.system("pkill -9 -f high_speed_tracking_node")
        os.system("pkill -9 -f high_speed_tracking.launch")
        os.system("pkill -9 -f track_cmd")
        os.system("pkill -9 -f imu_path_nav")
        os.system("pkill -9 -f imu_odom_node")
        os.system("pkill -9 -f ebs_test")
        try:
            self._cmd_pub.publish(Twist())
        except Exception:
            pass

    def _kill_now(self, proc, name):
        """shutdown 专用：不等待、不抛异常，直接 SIGKILL 整个进程组。"""
        try:
            if proc.poll() is not None:
                return
            rospy.loginfo("[tm] shutdown: SIGKILL %s pid=%d", name, proc.pid)
            if hasattr(os, "killpg"):
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            else:
                proc.kill()
        except Exception as e:
            rospy.logwarn("[tm] shutdown: kill %s 失败: %s", name, e)

if __name__ == "__main__":
    try: TaskManager(); rospy.spin()
    except (rospy.ROSInterruptException, KeyboardInterrupt): pass
    except Exception as e: rospy.logerr("[tm] %s", e)
