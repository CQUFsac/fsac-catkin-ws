#!/usr/bin/env python2
# -*- coding: utf-8 -*-

import math
import os
import subprocess
import time
import threading

import cv2
import numpy as np
import rospy
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image
from std_msgs.msg import Bool

try:
    import tensorrt as trt
    import pycuda.driver as cuda
except Exception:
    trt = None
    cuda = None

try:
    from scout_msgs.msg import ScoutStatus
except Exception:
    ScoutStatus = None

try:
    from nav_msgs.msg import Odometry
except Exception:
    Odometry = None

# =============================================================================
# 可调默认参数 — 优先改这里；roslaunch / rosparam 同名 ~参数 会覆盖下列默认值
# 图像坐标：y 向下增大，画面下方更靠近车头
# =============================================================================
CFG = {
    # --- ROS 话题 ---
    "image_topic": "/camera/image_raw",
    # 相机倒置安装（2026-11-17 使用者：位置受限需倒着装，图像是反的）：
    # 0/90/180/270，送 YOLO 前先把图像转正；当前本车倒装 => 180。
    # 相机装正后改回 0 即可（只影响本节点，不影响 high_speed_tracking 任务 3）。
    "image_rotate_deg": 180,
    "cmd_topic": "/cmd_vel",
    "debug_image_topic": "/yolo_trt_debug_image",
    # False 可跳过 debug 图发布，减轻 CPU/带宽，提高实际处理帧率
    "publish_debug": True,
    # 底盘实测速度话题（用于日志，与软件 cmd_set 区分）
    "scout_status_topic": "/scout_status",
    "odom_topic": "/odom",

    # --- TensorRT / YOLO（launch 里常覆盖 onnx_path / engine_path）---
    "onnx_path": "",
    "engine_path": "",
    "model_imgsz": 640,
    "fp16": True,
    "workspace": 2048,
    # YOLO 置信度阈值，低于此值的锥桶直接丢弃（0.80 = 80%）
    "conf_thres": 0.80,
    "iou_thres": 0.45,
    "max_det": 60,
    "blue_class_id": 0,
    "orange_class_id": 1,
    # 3 类模型（2026-11-04 交接）：0=bc 蓝 / 1=rc 红橙 / 2=yc 黄。
    # 黄锥只做 debug 显示，不参与控制（规则里它标记终点后的安全停车区）。
    "yellow_class_id": 2,

    # --- 中线拟合（纯直道：用 1 次多项式更不易左右扭）---
    "poly_degree": 1,
    "fit_min_points": 2,
    "boundary_extend_near_ratio": 0.08,
    "boundary_extend_far_ratio": 0.12,
    "boundary_sparse_min_cones": 3,
    "boundary_sparse_extend_scale": 0.45,
    "boundary_sample_count": 28,
    # 沿中线取跟踪点：从中线近端往远处的比例（越大点越靠上）
    "centerline_track_ratio": 0.55,
    "track_x_alpha": 0.18,

    # --- 直道行驶 ---
    "drive_sign": -1.0,
    "speed_start": 0.30,
    # 软件下发上限（m/s），不是底盘实测；Scout 实测通常约 1~1.5 m/s
    "max_speed": 1.5,
    # False：按 ramp 逐渐加速；True 则一帧拉到 target
    "speed_snap_to_target": False,
    # 线速度爬升加速度 m/s²（直道较快、弯道较慢）
    "speed_ramp_rate_straight": 0.40,
    "speed_ramp_rate_turn": 0.25,
    "speed_ramp_rate_coast": 0.30,
    # True：仅当底盘实测已动起来后才从 speed_start 继续爬升
    "speed_ramp_require_motion": True,
    # 实测线速度 |v| 或四轮 |rpm| 最大值超过该阈值才允许继续加速（m/s 或 rpm）
    "speed_ramp_motion_min_mps": 0.30,
    "speed_ramp_motion_min_rpm": 0.30,
    "speed_reset_lost_frames": 30,
    # 连续丢线多少帧后才把速度重置为 speed_start（应 >= speed_reset_lost_frames）
    "speed_hard_reset_lost_frames": 60,
    # 冲线判定：此前正常循迹过、且连续丢线达到该帧数 → 发布 ~run_finished（任务完成信号）
    "run_finished_lost_frames": 30,
    # 置 False 可关闭完成信号（排障时用）
    "run_finished_enable": True,

    # --- 黄色锥桶刹车线（任务 1 用，2026-11-17 新增）---
    # 3 类模型的黄锥（默认 class 2）以前只做 debug 显示；现在用于直线加速的
    # 刹车线：相机看到黄锥"足够近"且连续命中 N 帧 → 记下时刻 → 延时
    # yellow_brake_delay_s（1~2 s，覆盖"车尾过黄线"）→ 发布 ~run_finished。
    # task_manager 收到 run_finished 后走"先刹车 → 等停 → TaskFinish → 松刹车"。
    # 下列阈值是初值，需按黄锥实际摆放位置/相机安装/车速在场地标定。
    "yellow_brake_enable": True,
    # 黄锥置信度门槛（任务 1 的全局 conf_thres 被 task_manager 降到 0.55，
    # 这里单独要求更高，减少远处小黄锥/误检触发）
    "yellow_brake_conf": 0.75,
    # bbox 底边 y2/图像高 >= 该值 → 认为黄锥已很近
    "yellow_brake_bottom_frac": 0.80,
    # bbox 高度/图像高 >= 该值 → 滤掉远处小框/误检
    "yellow_brake_min_height_frac": 0.08,
    # 连续命中帧数（防单帧误检；~30Hz 下 3 帧 ≈ 0.1s）
    "yellow_brake_frames": 3,
    # 命中后延时多久发 run_finished（车尾过黄线的时间；1~2 s 可调）
    "yellow_brake_delay_s": 1.5,
    # 只认画面中间区域的黄锥（0.6 = 中央 60% 宽度；1.0 = 全宽）
    "yellow_brake_center_frac": 0.6,
    # 直道判定（舵机）：横向偏差 / 航向角死区
    "straight_dx_deadband_px": 40.0,
    "straight_angle_deadband_rad": 0.07,
    # 直道判定（加速）：比舵机更宽，便于直道尽快提速
    "speed_straight_dx_scale": 2.5,
    "speed_straight_angle_scale": 2.0,
    # 连续直道帧数达到该值后 target=max_speed（0=首帧即满速）
    "speed_straight_warmup_frames": 0,
    "steer_sign": -1.0,
    "k_steer": 0.32,
    "max_angular": 0.22,
    "min_control_dy_px": 100.0,
    "angular_output_alpha": 0.15,
}


def _cfg_bool(v):
    """rosparam 常为字符串；bool('false') 在 Python 里为 True，需显式解析。"""
    if isinstance(v, bool):
        return v
    if isinstance(v, (int, float)):
        return v != 0
    if isinstance(v, str):
        return v.strip().lower() in ("1", "true", "yes", "on")
    return bool(v)


def _cfg(name, cast=float):
    """读取 ~name 参数，缺省用 CFG[name]。"""
    if name not in CFG:
        raise KeyError("unknown config key: %s" % name)
    v = rospy.get_param("~" + name, CFG[name])
    if cast is bool:
        return _cfg_bool(v)
    if cast is int:
        return int(v)
    if cast is str:
        return str(v)
    if cast is float:
        return float(v)
    return v


# ─────────────────────────────────────────────
# Geometry helpers
# ─────────────────────────────────────────────

def letterbox(img, new_shape=(640, 640), color=(114, 114, 114)):
    shape = img.shape[:2]
    if isinstance(new_shape, int):
        new_shape = (new_shape, new_shape)
    r = min(float(new_shape[0]) / shape[0], float(new_shape[1]) / shape[1])
    ratio = (r, r)
    new_unpad = (int(round(shape[1] * r)), int(round(shape[0] * r)))
    dw = float(new_shape[1] - new_unpad[0]) / 2.0
    dh = float(new_shape[0] - new_unpad[1]) / 2.0
    if shape[::-1] != new_unpad:
        img = cv2.resize(img, new_unpad, interpolation=cv2.INTER_LINEAR)
    top    = int(round(dh - 0.1))
    bottom = int(round(dh + 0.1))
    left   = int(round(dw - 0.1))
    right  = int(round(dw + 0.1))
    img = cv2.copyMakeBorder(img, top, bottom, left, right,
                              cv2.BORDER_CONSTANT, value=color)
    return img, ratio, (dw, dh)


def nms(boxes, scores, iou_thres):
    if len(boxes) == 0:
        return []
    boxes  = np.asarray(boxes,  dtype=np.float32)
    scores = np.asarray(scores, dtype=np.float32)
    order  = scores.argsort()[::-1]
    keep   = []
    x1 = boxes[:, 0]; y1 = boxes[:, 1]
    x2 = boxes[:, 2]; y2 = boxes[:, 3]
    areas = np.maximum(0.0, x2 - x1) * np.maximum(0.0, y2 - y1)
    while order.size > 0:
        i = int(order[0])
        keep.append(i)
        if order.size == 1:
            break
        rest = order[1:]
        xx1 = np.maximum(x1[i], x1[rest]); yy1 = np.maximum(y1[i], y1[rest])
        xx2 = np.minimum(x2[i], x2[rest]); yy2 = np.minimum(y2[i], y2[rest])
        inter = np.maximum(0.0, xx2 - xx1) * np.maximum(0.0, yy2 - yy1)
        iou   = inter / (areas[i] + areas[rest] - inter + 1e-6)
        order = rest[iou < iou_thres]
    return keep


def _dets_to_pts(dets):
    return [(float(d["cx"]), float(d["cy"])) for d in dets]


def balance_cone_sets_by_nearest(left_dets, right_dets):
    """
    左右锥桶数量不一致时：各取最近 min(n_l, n_r) 个，再按 y 最近邻配对后返回。
    数量相等时原样返回。cy 越大越靠近车头（图像下方）。
    """
    n_l, n_r = len(left_dets), len(right_dets)
    if n_l == 0 or n_r == 0:
        return [], []
    if n_l == n_r:
        return list(left_dets), list(right_dets)

    ls = sorted(left_dets, key=lambda d: d["cy"], reverse=True)
    rs = sorted(right_dets, key=lambda d: d["cy"], reverse=True)
    n = min(n_l, n_r)
    ls = ls[:n]
    rs = rs[:n]

    used_r = set()
    left_out = []
    right_out = []
    for ld in ls:
        best_j = -1
        best_dy = 1e18
        for j, rd in enumerate(rs):
            if j in used_r:
                continue
            dy = abs(ld["cy"] - rd["cy"])
            if dy < best_dy:
                best_dy = dy
                best_j = j
        if best_j >= 0:
            used_r.add(best_j)
            left_out.append(ld)
            right_out.append(rs[best_j])
    return left_out, right_out


def fit_boundary_poly(pts, poly_degree, min_points):
    """
    沿行驶方向（图像 y）拟合单侧赛道边界 x = poly(y)。
    锥桶按 y 从大到小排序后等效于沿赛道连线再拟合。
    """
    if len(pts) < min_points:
        if len(pts) == 1:
            return np.array([pts[0][0]], dtype=np.float64)
        return None
    ys = np.array([p[1] for p in pts], dtype=np.float64)
    xs = np.array([p[0] for p in pts], dtype=np.float64)
    deg = max(1, min(int(poly_degree), len(pts) - 1))
    try:
        return np.polyfit(ys, xs, deg=deg)
    except Exception:
        return None


def _y_extent_from_pts(all_pts, img_h):
    """观测锥桶 y 范围：y_near=靠下(近)，y_far=靠上(远)。"""
    ys = [p[1] for p in all_pts]
    y_near = float(max(ys))
    y_far = float(min(ys))
    span = max(y_near - y_far, 1.0)
    return y_near, y_far, span


def _extended_y_range(y_near, y_far, span, img_h,
                      extend_near_ratio, extend_far_ratio,
                      extend_scale=1.0):
    """在观测范围基础上向前后延伸并裁剪到图像内。"""
    sc = float(np.clip(extend_scale, 0.0, 1.5))
    y_lo = float(np.clip(y_far - extend_far_ratio * span * sc, 0.0, img_h - 1.0))
    y_hi = float(np.clip(y_near + extend_near_ratio * span * sc, 0.0, img_h - 1.0))
    if y_hi <= y_lo:
        y_hi = min(img_h - 1.0, y_lo + 1.0)
    return y_lo, y_hi


def sample_midline_from_boundaries(left_poly, right_poly, y_lo, y_hi, n_samples):
    """左右边界多项式在 [y_lo, y_hi] 上取平均得到中线采样点。"""
    n = int(max(2, n_samples))
    ys = np.linspace(y_lo, y_hi, n)
    mids = []
    for y in ys:
        xl = float(np.polyval(left_poly, y))
        xr = float(np.polyval(right_poly, y))
        if xl > xr:
            xl, xr = xr, xl
        mids.append(((xl + xr) * 0.5, float(y)))
    mids.sort(key=lambda p: p[1], reverse=True)
    return mids


def build_centerline_mids(left_dets, right_dets, img_w, img_h,
                          poly_degree, fit_min_points,
                          extend_near_ratio, extend_far_ratio,
                          sample_count,
                          sparse_min_cones=3,
                          sparse_extend_scale=0.45):
    """
    左右锥桶各拟合边界 → 延伸 → 取中得中线。
    数量不一致时仅用两侧各 min(n) 个最近锥桶（y 最近邻配对）。
    返回 (mids, track_dbg)。
    """
    track_dbg = {
        "left_poly": None, "right_poly": None, "center_poly": None,
        "y_lo": 0.0, "y_hi": float(img_h - 1),
        "track_y": None, "track_x": None,
        "paired_count": 0,
    }
    left_dets, right_dets = balance_cone_sets_by_nearest(left_dets, right_dets)
    track_dbg["paired_count"] = min(len(left_dets), len(right_dets))
    left_pts = _dets_to_pts(left_dets)
    right_pts = _dets_to_pts(right_dets)
    n_l, n_r = len(left_pts), len(right_pts)
    if n_l < fit_min_points or n_r < fit_min_points:
        return [], track_dbg

    lp = fit_boundary_poly(left_pts, poly_degree, fit_min_points)
    rp = fit_boundary_poly(right_pts, poly_degree, fit_min_points)
    if lp is None or rp is None:
        return [], track_dbg

    ext_scale = 1.0
    if min(n_l, n_r) < int(sparse_min_cones):
        ext_scale = float(sparse_extend_scale)

    all_pts = left_pts + right_pts
    y_near, y_far, span = _y_extent_from_pts(all_pts, img_h)
    y_lo, y_hi = _extended_y_range(
        y_near, y_far, span, img_h, extend_near_ratio, extend_far_ratio,
        extend_scale=ext_scale)
    track_dbg.update(left_poly=lp, right_poly=rp, y_lo=y_lo, y_hi=y_hi)

    mids = sample_midline_from_boundaries(lp, rp, y_lo, y_hi, sample_count)
    if len(mids) < fit_min_points:
        return [], track_dbg

    ys = np.array([p[1] for p in mids], dtype=np.float64)
    xs = np.array([p[0] for p in mids], dtype=np.float64)
    cdeg = max(1, min(poly_degree, len(mids) - 1))
    try:
        track_dbg["center_poly"] = np.polyfit(ys, xs, deg=cdeg)
    except Exception:
        return [], track_dbg

    return mids, track_dbg


def _draw_poly_on_image(img, poly, y_lo, y_hi, color, thickness=2):
    if poly is None:
        return
    y_lo = int(np.clip(y_lo, 0, img.shape[0] - 1))
    y_hi = int(np.clip(y_hi, 0, img.shape[0] - 1))
    if y_hi <= y_lo:
        return
    ys = np.linspace(y_lo, y_hi, 48)
    pt_prev = None
    for y in ys:
        x = int(np.clip(np.polyval(poly, y), 0, img.shape[1] - 1))
        pt = (x, int(y))
        if pt_prev is not None:
            cv2.line(img, pt_prev, pt, color, thickness)
        pt_prev = pt


# ─────────────────────────────────────────────
# TensorRT runner
# ─────────────────────────────────────────────

class TrtYoloRunner(object):
    def __init__(self, onnx_path, engine_path,
                 input_h=640, input_w=640, fp16=True, workspace=2048):
        if trt is None or cuda is None:
            raise RuntimeError(
                "TensorRT/PyCUDA not found. "
                "Please install Jetson TensorRT python runtime.")
        cuda.init()
        self.cuda_ctx = cuda.Device(0).make_context()
        self._closed = False
        self._lock = threading.Lock()

        self.onnx_path   = onnx_path
        self.engine_path = engine_path
        self.input_h     = int(input_h)
        self.input_w     = int(input_w)
        self.fp16        = bool(fp16)
        self.workspace   = int(workspace)

        if not os.path.isfile(self.engine_path):
            self.build_engine_with_trtexec()

        self.logger = trt.Logger(trt.Logger.WARNING)
        with open(self.engine_path, "rb") as f:
            runtime = trt.Runtime(self.logger)
            self.engine = runtime.deserialize_cuda_engine(f.read())
        if self.engine is None:
            raise RuntimeError(
                "Failed to deserialize engine: %s" % self.engine_path)

        self.context = self.engine.create_execution_context()
        self.bindings      = [None] * self.engine.num_bindings
        self.host_inputs   = []; self.cuda_inputs  = []
        self.host_outputs  = []; self.cuda_outputs = []
        self.output_shapes = []
        self.stream        = cuda.Stream()

        for i in range(self.engine.num_bindings):
            is_input = self.engine.binding_is_input(i)
            shape    = tuple(self.context.get_binding_shape(i))
            if -1 in shape and is_input:
                shape = (1, 3, self.input_h, self.input_w)
                self.context.set_binding_shape(i, shape)
            size      = trt.volume(shape)
            dtype     = trt.nptype(self.engine.get_binding_dtype(i))
            host_mem  = cuda.pagelocked_empty(size, dtype)
            dev_mem   = cuda.mem_alloc(host_mem.nbytes)
            self.bindings[i] = int(dev_mem)
            if is_input:
                self.host_inputs.append(host_mem)
                self.cuda_inputs.append(dev_mem)
            else:
                self.host_outputs.append(host_mem)
                self.cuda_outputs.append(dev_mem)
                self.output_shapes.append(shape)

    def build_engine_with_trtexec(self):
        if not os.path.isfile(self.onnx_path):
            raise RuntimeError("ONNX not found: %s" % self.onnx_path)
        cmd = [
            "trtexec",
            "--onnx=%s"       % self.onnx_path,
            "--saveEngine=%s" % self.engine_path,
            "--workspace=%d"  % self.workspace,
            "--shapes=input:1x3x%dx%d" % (self.input_h, self.input_w),
        ]
        if self.fp16:
            cmd.append("--fp16")
        rospy.loginfo("Building TensorRT engine via trtexec...")
        p = subprocess.Popen(cmd, stdout=subprocess.PIPE,
                             stderr=subprocess.STDOUT,
                             universal_newlines=True)
        out = []
        for line in iter(p.stdout.readline, ""):
            out.append(line.rstrip("\n"))
            rospy.loginfo_throttle(1.0, "trtexec building engine...")
        p.wait()
        if p.returncode != 0:
            raise RuntimeError(
                "trtexec failed:\n%s" % "\n".join(out[-40:]))
        rospy.loginfo("TensorRT engine built: %s", self.engine_path)

    def close(self):
        with self._lock:
            if self._closed:
                return
            self._closed = True
            try:
                for dev in list(self.cuda_inputs) + list(self.cuda_outputs):
                    try:
                        dev.free()
                    except Exception:
                        pass
                self.cuda_inputs = []
                self.cuda_outputs = []
                self.context = None
                self.engine = None
                if self.cuda_ctx is not None:
                    try:
                        self.cuda_ctx.pop()
                    except cuda.LogicError:
                        pass
                    except cuda.Error:
                        pass
                    try:
                        self.cuda_ctx.detach()
                    except Exception:
                        pass
                    self.cuda_ctx = None
            except Exception as e:
                rospy.logwarn("TrtYoloRunner cleanup: %s", e)

    def infer(self, img):
        with self._lock:
            if self._closed:
                return []
            self.cuda_ctx.push()
            try:
                np.copyto(self.host_inputs[0], img.ravel())
                cuda.memcpy_htod_async(
                    self.cuda_inputs[0], self.host_inputs[0], self.stream)
                self.context.execute_async_v2(
                    bindings=self.bindings,
                    stream_handle=self.stream.handle)
                for i in range(len(self.cuda_outputs)):
                    cuda.memcpy_dtoh_async(
                        self.host_outputs[i], self.cuda_outputs[i], self.stream)
                self.stream.synchronize()
            finally:
                self.cuda_ctx.pop()
            return [h.reshape(s)
                    for h, s in zip(self.host_outputs, self.output_shapes)]


# ─────────────────────────────────────────────
# Main ROS node
# ─────────────────────────────────────────────

class YoloTrtConeFollower(object):

    def __init__(self):
        self.bridge = CvBridge()
        self._load_cfg()
        self._log_speed_config()
        self._current_speed = float(self.speed_start)
        self._last_speed_ts = time.time()
        self._track_x_smooth = None
        self._angular_smooth = None
        self._track_lost_count = 0
        self._has_tracked = False      # 曾经成功循迹过（防止从未起步就误报冲线）
        self._run_finished = False     # 冲线信号只发一次
        # 黄色刹车线（任务 1）：连续命中计数 / 触发时刻 / 是否已触发
        self._yellow_close_count = 0
        self._yellow_armed_ts = None
        self._yellow_triggered = False
        self._yellow_best_frac = 0.0
        self._straight_frame_count = 0
        self._last_ramp_rate = 0.0
        self._target_speed = float(self.speed_start)
        self._fps_last_done_ts = None
        self._fps_window_start = time.time()
        self._fps_window_count = 0
        self._feedback_lock = threading.Lock()
        self._actual_linear_v = None
        self._actual_angular_v = None
        self._actual_motor_rpm = None
        self._feedback_from = "none"

        if not self.onnx_path and not self.engine_path:
            raise RuntimeError("Set ~onnx_path or ~engine_path.")
        if not self.engine_path:
            self.engine_path = self.onnx_path + ".engine"

        self.runner = TrtYoloRunner(
            onnx_path=self.onnx_path,
            engine_path=self.engine_path,
            input_h=self.model_imgsz,
            input_w=self.model_imgsz,
            fp16=self.fp16,
            workspace=self.workspace,
        )

        self.run_finished_enable = _cfg("run_finished_enable", bool)
        self.run_finished_lost_frames = _cfg("run_finished_lost_frames", int)

        # 黄色刹车线（任务 1）
        self.yellow_brake_enable = _cfg("yellow_brake_enable", bool)
        self.yellow_brake_conf = _cfg("yellow_brake_conf", float)
        self.yellow_brake_bottom_frac = _cfg("yellow_brake_bottom_frac", float)
        self.yellow_brake_min_height_frac = _cfg("yellow_brake_min_height_frac", float)
        self.yellow_brake_frames = max(1, _cfg("yellow_brake_frames", int))
        self.yellow_brake_delay_s = max(0.0, _cfg("yellow_brake_delay_s", float))
        self.yellow_brake_center_frac = _cfg("yellow_brake_center_frac", float)

        self.cmd_pub = rospy.Publisher(self.cmd_topic, Twist, queue_size=1)
        # 任务完成信号：latch=True，订阅者晚启动也能收到
        self.run_finished_pub = rospy.Publisher(
            "~run_finished", Bool, queue_size=1, latch=True)
        self.debug_pub = None
        if self.publish_debug:
            self.debug_pub = rospy.Publisher(
                self.debug_topic, Image, queue_size=1)
        self.image_sub = rospy.Subscriber(
            self.image_topic, Image, self.image_callback, queue_size=1)
        if ScoutStatus is not None:
            rospy.Subscriber(
                self.scout_status_topic, ScoutStatus,
                self._scout_status_cb, queue_size=1)
        if Odometry is not None:
            rospy.Subscriber(
                self.odom_topic, Odometry, self._odom_cb, queue_size=1)

        rospy.on_shutdown(self._on_shutdown)

        rospy.loginfo(
            "yolo_trt_cone_follower started. image=%s cmd=%s "
            "image_rotate_deg=%d publish_debug=%s debug_topic=%s "
            "(cmd_set vs actual: %s / %s)",
            self.image_topic, self.cmd_topic,
            int(self.image_rotate_deg), self.publish_debug, self.debug_topic,
            self.scout_status_topic, self.odom_topic)

    def _load_cfg(self):
        """从文件顶部 CFG 加载默认参数（rosparam 可覆盖）。"""
        self.image_topic = _cfg("image_topic", str)
        self.image_rotate_deg = int(_cfg("image_rotate_deg", int)) % 360
        self.cmd_topic = _cfg("cmd_topic", str)
        self.debug_topic = _cfg("debug_image_topic", str)
        self.publish_debug = _cfg("publish_debug", bool)
        self.scout_status_topic = _cfg("scout_status_topic", str)
        self.odom_topic = _cfg("odom_topic", str)

        self.onnx_path = _cfg("onnx_path", str)
        self.engine_path = _cfg("engine_path", str)
        self.model_imgsz = _cfg("model_imgsz", int)
        self.fp16 = _cfg("fp16", bool)
        self.workspace = _cfg("workspace", int)

        self.conf_thres = _cfg("conf_thres", float)
        self.iou_thres = _cfg("iou_thres", float)
        self.max_det = _cfg("max_det", int)
        self.blue_class_id = _cfg("blue_class_id", int)
        self.orange_class_id = _cfg("orange_class_id", int)
        self.yellow_class_id = _cfg("yellow_class_id", int)

        self.poly_degree = _cfg("poly_degree", int)
        self.fit_min_points = _cfg("fit_min_points", int)
        self.boundary_extend_near_ratio = _cfg("boundary_extend_near_ratio", float)
        self.boundary_extend_far_ratio = _cfg("boundary_extend_far_ratio", float)
        self.boundary_sample_count = _cfg("boundary_sample_count", int)
        self.boundary_sparse_min_cones = _cfg("boundary_sparse_min_cones", int)
        self.boundary_sparse_extend_scale = _cfg("boundary_sparse_extend_scale", float)
        self.centerline_track_ratio = _cfg("centerline_track_ratio", float)
        self.track_x_alpha = _cfg("track_x_alpha", float)

        self.drive_sign = _cfg("drive_sign", float)
        self.speed_start = _cfg("speed_start", float)
        self.max_speed = _cfg("max_speed", float)
        self.speed_snap_to_target = _cfg("speed_snap_to_target", bool)
        self.speed_ramp_rate_straight = _cfg("speed_ramp_rate_straight", float)
        self.speed_ramp_rate_turn = _cfg("speed_ramp_rate_turn", float)
        self.speed_ramp_rate_coast = _cfg("speed_ramp_rate_coast", float)
        self.speed_ramp_require_motion = _cfg("speed_ramp_require_motion", bool)
        self.speed_ramp_motion_min_mps = _cfg("speed_ramp_motion_min_mps", float)
        self.speed_ramp_motion_min_rpm = _cfg("speed_ramp_motion_min_rpm", float)
        self.speed_reset_lost_frames = _cfg("speed_reset_lost_frames", int)
        self.speed_hard_reset_lost_frames = _cfg("speed_hard_reset_lost_frames", int)
        if self.speed_hard_reset_lost_frames < self.speed_reset_lost_frames:
            self.speed_hard_reset_lost_frames = self.speed_reset_lost_frames
        self.straight_dx_deadband_px = _cfg("straight_dx_deadband_px", float)
        self.straight_angle_deadband_rad = _cfg("straight_angle_deadband_rad", float)
        self.speed_straight_dx_scale = _cfg("speed_straight_dx_scale", float)
        self.speed_straight_angle_scale = _cfg("speed_straight_angle_scale", float)
        self.speed_straight_warmup_frames = _cfg("speed_straight_warmup_frames", int)
        self.steer_sign = _cfg("steer_sign", float)
        self.k_steer = _cfg("k_steer", float)
        self.max_angular = _cfg("max_angular", float)
        self.min_control_dy_px = _cfg("min_control_dy_px", float)
        self.angular_output_alpha = _cfg("angular_output_alpha", float)

    def _log_speed_config(self):
        mode = "snap" if self.speed_snap_to_target else "ramp"
        rospy.loginfo("using script: %s", os.path.abspath(__file__))
        rospy.loginfo(
            "speed config (from rosparam, launch overrides CFG): "
            "start=%.2f max=%.2f mode=%s "
            "ramp_straight=%.2f ramp_turn=%.2f ramp_coast=%.2f warmup_frames=%d "
            "motion_gate=%s (v>=%.2f or rpm>=%.1f)",
            float(self.speed_start), float(self.max_speed), mode,
            float(self.speed_ramp_rate_straight),
            float(self.speed_ramp_rate_turn),
            float(self.speed_ramp_rate_coast),
            int(self.speed_straight_warmup_frames),
            bool(self.speed_ramp_require_motion),
            float(self.speed_ramp_motion_min_mps),
            float(self.speed_ramp_motion_min_rpm))

    def _on_shutdown(self):
        rospy.loginfo("yolo_trt_cone_follower shutting down...")
        if hasattr(self, "runner") and self.runner is not None:
            self.runner.close()
            self.runner = None

    def _is_straight_for_steer(self, dx, angle):
        return (abs(dx) < float(self.straight_dx_deadband_px) or
                abs(angle) < float(self.straight_angle_deadband_rad))

    def _is_straight_for_speed(self, dx, angle):
        dx_lim = float(self.straight_dx_deadband_px) * float(self.speed_straight_dx_scale)
        ang_lim = float(self.straight_angle_deadband_rad) * float(self.speed_straight_angle_scale)
        return (abs(dx) < dx_lim or abs(angle) < ang_lim)

    def _speed_cap(self):
        warmup = int(self.speed_straight_warmup_frames)
        if warmup <= 0 or self._straight_frame_count >= warmup:
            return float(self.max_speed)
        n = max(warmup, 1)
        frac = float(self._straight_frame_count) / float(n)
        return float(self.speed_start + frac * (self.max_speed - self.speed_start))

    def _motion_allows_ramp_up(self):
        """底盘已动（线速度或电机转速超阈值）才允许超过 speed_start 继续加速。"""
        if not bool(self.speed_ramp_require_motion):
            return True
        actual_v, _, motor_rpm, _ = self._get_actual_motion()
        thr_v = float(self.speed_ramp_motion_min_mps)
        thr_rpm = float(self.speed_ramp_motion_min_rpm)
        if actual_v is not None and abs(float(actual_v)) >= thr_v:
            return True
        if motor_rpm is not None and len(motor_rpm) >= 1:
            if max(abs(float(r)) for r in motor_rpm[:4]) >= thr_rpm:
                return True
        return False

    def _ramp_speed(self, ramp_rate):
        """更新线速度：snap 模式下一帧拉到 target，否则按 ramp 积分。"""
        cap = float(self._speed_cap())
        self._target_speed = cap
        start_v = float(self.speed_start)
        now = time.time()
        if bool(self.speed_snap_to_target):
            self._last_ramp_rate = -1.0
            if bool(self.speed_ramp_require_motion) and not self._motion_allows_ramp_up():
                self._current_speed = start_v
            else:
                self._current_speed = cap
            self._last_speed_ts = now
            return float(self._current_speed)
        ramp = max(float(ramp_rate), 0.0)
        self._last_ramp_rate = ramp
        if not self._motion_allows_ramp_up():
            self._current_speed = start_v
            self._last_speed_ts = now
            return float(self._current_speed)
        if ramp <= 1e-6:
            return float(self._current_speed)
        dt = float(np.clip(now - self._last_speed_ts, 0.01, 0.25))
        self._last_speed_ts = now
        if float(self._current_speed) < start_v - 1e-6:
            self._current_speed = start_v
        self._current_speed = min(
            cap,
            float(self._current_speed) + ramp * dt)
        return float(self._current_speed)

    def _scout_status_cb(self, msg):
        with self._feedback_lock:
            self._actual_linear_v = float(msg.linear_velocity)
            self._actual_angular_v = float(msg.angular_velocity)
            if len(msg.motor_states) >= 4:
                self._actual_motor_rpm = [
                    float(msg.motor_states[i].rpm) for i in range(4)]
            self._feedback_from = "scout_status"

    def _odom_cb(self, msg):
        with self._feedback_lock:
            self._actual_linear_v = float(msg.twist.twist.linear.x)
            self._actual_angular_v = float(msg.twist.twist.angular.z)
            if self._feedback_from != "scout_status":
                self._feedback_from = "odom"

    def _get_actual_motion(self):
        with self._feedback_lock:
            return (self._actual_linear_v, self._actual_angular_v,
                    self._actual_motor_rpm, self._feedback_from)

    def _log_speed(self, cmd_linear_x):
        """打印软件指令速度 cmd_set 与底盘实测 actual（二者常不一致）。"""
        if abs(cmd_linear_x) < 1e-4:
            target = 0.0
        else:
            target = float(getattr(self, "_target_speed", self._speed_cap()))
        cmd_set = float(self._current_speed)
        ramp_txt = ("snap" if float(self._last_ramp_rate) < 0.0
                    else "%.2f" % float(self._last_ramp_rate))
        if bool(self.speed_ramp_require_motion) and not self._motion_allows_ramp_up():
            ramp_txt += " hold"
        actual_v, actual_w, motor_rpm, fb_src = self._get_actual_motion()
        if actual_v is None:
            actual_txt = "actual=n/a (no %s/%s)" % (
                self.scout_status_topic, self.odom_topic)
        else:
            rpm_txt = ""
            if motor_rpm is not None:
                rpm_txt = " rpm=[%.0f,%.0f,%.0f,%.0f]" % tuple(motor_rpm[:4])
            actual_txt = ("actual=%.3f m/s w=%.3f rad/s%s (from %s)" % (
                float(actual_v), float(actual_w or 0.0), rpm_txt, fb_src))
        rospy.loginfo_throttle(
            0.5,
            "speed cmd_set=%.3f target=%.3f max=%.3f cmd_vel=%.3f | %s | "
            "ramp=%s str=%d lost=%d",
            cmd_set, target, float(self.max_speed), float(cmd_linear_x),
            actual_txt, ramp_txt,
            int(self._straight_frame_count), int(self._track_lost_count))

    def _log_pipeline_fps(self, t_callback_start, stage_ms):
        """回调整帧结束后的真实处理帧率（含 debug）；相机高帧率时 queue_size=1 会丢帧。"""
        now = time.time()
        total_ms = (now - t_callback_start) * 1000.0

        fps_inst = 0.0
        if self._fps_last_done_ts is not None:
            dt = now - self._fps_last_done_ts
            if dt > 1e-6:
                fps_inst = 1.0 / dt
        self._fps_last_done_ts = now

        self._fps_window_count += 1
        win_dt = now - self._fps_window_start
        if win_dt >= 1.0:
            fps_avg = float(self._fps_window_count) / win_dt
            self._fps_window_start = now
            self._fps_window_count = 0
        elif win_dt > 1e-6:
            fps_avg = float(self._fps_window_count) / win_dt
        else:
            fps_avg = 0.0

        rospy.loginfo_throttle(
            0.5,
            "frame_rate=%.2f Hz (1s_avg=%.2f) total_ms=%.1f "
            "pre=%.1f infer=%.1f post=%.1f ctrl=%.1f dbg=%.1f "
            "(callback end; camera>FPS时仅处理~1/帧)",
            fps_inst, fps_avg, total_ms,
            stage_ms.get("pre", 0.0), stage_ms.get("infer", 0.0),
            stage_ms.get("post", 0.0), stage_ms.get("ctrl", 0.0),
            stage_ms.get("dbg", 0.0))

    def image_callback(self, msg):
        t_callback = time.time()
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except CvBridgeError as e:
            rospy.logwarn("cv_bridge: %s", e)
            return

        # 相机倒装校正：在 letterbox / YOLO 之前把图像转正（默认 180°）
        rot = int(getattr(self, "image_rotate_deg", 0)) % 360
        if rot == 180:
            frame = cv2.flip(frame, -1)
        elif rot == 90:
            frame = np.ascontiguousarray(np.rot90(frame, 1))
        elif rot == 270:
            frame = np.ascontiguousarray(np.rot90(frame, 3))

        h0, w0 = frame.shape[:2]
        cx_img  = w0 / 2.0
        stage_ms = {}

        # ── Preprocess ──────────────────────────────────────────
        t_stage = time.time()
        inp, ratio, dwdh = letterbox(
            frame, (self.model_imgsz, self.model_imgsz))
        inp = cv2.cvtColor(inp, cv2.COLOR_BGR2RGB)
        inp = inp.astype(np.float32) / 255.0
        inp = np.transpose(inp, (2, 0, 1))[None]  # NCHW
        stage_ms["pre"] = (time.time() - t_stage) * 1000.0

        t_stage = time.time()
        outs = self.runner.infer(inp)
        stage_ms["infer"] = (time.time() - t_stage) * 1000.0
        infer_ms = stage_ms["infer"]

        # ── Parse YOLOv8 output (1,6,8400) ──────────────────────
        t_stage = time.time()
        arr = outs[0]
        if arr.ndim == 3 and arr.shape[0] == 1:
            arr = arr[0]
        if arr.ndim == 2 and arr.shape[0] < arr.shape[1]:
            arr = arr.T
        dets = self._postprocess(arr, ratio, dwdh, w0, h0)
        stage_ms["post"] = (time.time() - t_stage) * 1000.0

        t_stage = time.time()

        left   = [d for d in dets if d["cls"] == self.blue_class_id]
        right  = [d for d in dets if d["cls"] == self.orange_class_id]
        # 黄锥只显示，不参与 left/right 边界与中线
        yellow = [d for d in dets if d["cls"] == self.yellow_class_id]
        # 任务 1 黄色刹车线：足够近 → 延时 → 发 run_finished（不参与转向控制）
        self._update_yellow_brake(yellow, w0, h0)
        left.sort( key=lambda d: d["cy"], reverse=True)
        right.sort(key=lambda d: d["cy"], reverse=True)

        # ── 左右边界 → 中线 ───────────────────────────────────────
        mids, track_dbg = build_centerline_mids(
            left, right, w0, h0,
            poly_degree=self.poly_degree,
            fit_min_points=self.fit_min_points,
            extend_near_ratio=self.boundary_extend_near_ratio,
            extend_far_ratio=self.boundary_extend_far_ratio,
            sample_count=self.boundary_sample_count,
            sparse_min_cones=self.boundary_sparse_min_cones,
            sparse_extend_scale=self.boundary_sparse_extend_scale)

        track_pt = None
        center_poly = track_dbg.get("center_poly")
        cmd = Twist()
        has_cones = (len(left) >= self.fit_min_points and
                     len(right) >= self.fit_min_points)
        tracking_ok = (center_poly is not None and
                       len(mids) >= self.fit_min_points)

        if tracking_ok:
            ys = [p[1] for p in mids]
            y_near = float(max(ys))
            y_far = float(min(ys))
            span = max(y_near - y_far, 1.0)
            r = float(np.clip(self.centerline_track_ratio, 0.05, 0.9))
            track_y = float(np.clip(y_near - r * span, y_far, y_near))
            track_x = float(np.polyval(center_poly, track_y))
            a_tx = float(np.clip(self.track_x_alpha, 0.05, 1.0))
            if self._track_x_smooth is None:
                self._track_x_smooth = track_x
            else:
                self._track_x_smooth = (1.0 - a_tx) * self._track_x_smooth + a_tx * track_x
            track_x = float(self._track_x_smooth)
            track_dbg["track_y"] = track_y
            track_dbg["track_x"] = track_x
            track_pt = (track_x, track_y)

            self._track_lost_count = 0
            self._has_tracked = True
            dx = track_x - cx_img
            dy = max((h0 - 1) - track_y, max(self.min_control_dy_px, 1e-3))
            angle = math.atan2(dx, dy)
            is_straight_steer = self._is_straight_for_steer(dx, angle)
            is_straight_speed = self._is_straight_for_speed(dx, angle)
            track_dbg["is_straight"] = is_straight_steer
            track_dbg["is_straight_speed"] = is_straight_speed

            if is_straight_speed:
                self._straight_frame_count += 1
            else:
                self._straight_frame_count = max(0, self._straight_frame_count - 2)

            if is_straight_steer:
                ang_cmd = 0.0
            else:
                ang_cmd = float(np.clip(
                    self.steer_sign * self.k_steer * angle,
                    -self.max_angular, self.max_angular))

            if is_straight_speed:
                ramp = float(self.speed_ramp_rate_straight)
            else:
                ramp = float(self.speed_ramp_rate_turn)

            a_ang = float(np.clip(self.angular_output_alpha, 0.05, 1.0))
            if self._angular_smooth is None:
                self._angular_smooth = ang_cmd
            else:
                self._angular_smooth = (1.0 - a_ang) * self._angular_smooth + a_ang * ang_cmd
            cmd.angular.z = float(self._angular_smooth)
            self._ramp_speed(ramp)
            cmd.linear.x = self.drive_sign * float(self._current_speed)
        else:
            self._track_lost_count += 1
            self._straight_frame_count = max(0, self._straight_frame_count - 1)
            if self._track_lost_count >= int(self.speed_reset_lost_frames):
                self._track_x_smooth = None
                self._angular_smooth = None
                cmd.linear.x = 0.0
                cmd.angular.z = 0.0
                # 冲线判定（任务 1/3）：此前正常循迹过 → 连续丢线超阈值视为冲出终点。
                # 只发一次；跟丢/漏检同样会走这条分支，故用 _has_tracked 做前置条件。
                if (self.run_finished_enable and not self._run_finished
                        and self._has_tracked
                        and self._track_lost_count >= int(self.run_finished_lost_frames)):
                    self._run_finished = True
                    self.run_finished_pub.publish(Bool(data=True))
                    rospy.loginfo(
                        "[cone] run finished: cones lost for %d frames after tracking",
                        self._track_lost_count)
                if self._track_lost_count >= int(self.speed_hard_reset_lost_frames):
                    self._current_speed = float(self.speed_start)
                    self._straight_frame_count = 0
                    self._last_speed_ts = time.time()
            else:
                if has_cones:
                    self._ramp_speed(float(self.speed_ramp_rate_coast))
                if self._angular_smooth is not None:
                    cmd.angular.z = float(self._angular_smooth) * 0.5
                cmd.linear.x = self.drive_sign * float(self._current_speed)
                self._target_speed = float(self._speed_cap()) if has_cones else 0.0

        stage_ms["ctrl"] = (time.time() - t_stage) * 1000.0
        self._log_speed(cmd.linear.x)
        self.cmd_pub.publish(cmd)

        t_stage = time.time()
        if self.publish_debug:
            self._publish_debug(frame, left, right, yellow, mids, cmd,
                                cx_img, infer_ms, track_pt, track_dbg)
        stage_ms["dbg"] = (time.time() - t_stage) * 1000.0
        self._log_pipeline_fps(t_callback, stage_ms)

    # ── Detection postprocessing ───────────────────────────────────
    def _postprocess(self, pred, ratio, dwdh, w0, h0):
        pred = np.asarray(pred, dtype=np.float32)
        if pred.ndim != 2 or pred.shape[0] == 0:
            return []

        cls_sc = pred[:, 4:]
        cls_id = np.argmax(cls_sc, axis=1).astype(np.int32)
        conf = cls_sc[np.arange(pred.shape[0]), cls_id]
        mask = conf >= self.conf_thres
        if not np.any(mask):
            return []

        pred = pred[mask]
        cls_id = cls_id[mask]
        conf = conf[mask]

        cx, cy, bw, bh = pred[:, 0], pred[:, 1], pred[:, 2], pred[:, 3]
        x1 = (cx - bw / 2.0 - dwdh[0]) / ratio[0]
        x2 = (cx + bw / 2.0 - dwdh[0]) / ratio[0]
        y1 = (cy - bh / 2.0 - dwdh[1]) / ratio[1]
        y2 = (cy + bh / 2.0 - dwdh[1]) / ratio[1]
        x1 = np.clip(x1, 0, w0 - 1)
        x2 = np.clip(x2, 0, w0 - 1)
        y1 = np.clip(y1, 0, h0 - 1)
        y2 = np.clip(y2, 0, h0 - 1)
        valid = (x2 > x1) & (y2 > y1)
        if not np.any(valid):
            return []

        x1 = x1[valid]; x2 = x2[valid]
        y1 = y1[valid]; y2 = y2[valid]
        conf = conf[valid]
        cls_id = cls_id[valid]

        boxes = np.stack([x1, y1, x2, y2], axis=1)
        results = []
        for cid in np.unique(cls_id):
            idxs = np.where(cls_id == cid)[0]
            cb = boxes[idxs].tolist()
            cs = conf[idxs].tolist()
            keep = nms(cb, cs, self.iou_thres)
            for k in keep:
                i = int(idxs[k])
                bx1, by1, bx2, by2 = boxes[i]
                results.append({
                    "cls": int(cls_id[i]), "conf": float(conf[i]),
                    "x1": float(bx1), "y1": float(by1),
                    "x2": float(bx2), "y2": float(by2),
                    "cx": 0.5 * (bx1 + bx2), "cy": 0.5 * (by1 + by2),
                })
        results.sort(key=lambda d: d["conf"], reverse=True)
        return results[:self.max_det]

    # ── 黄色刹车线（任务 1，2026-11-17）────────────────────────────
    def _update_yellow_brake(self, yellow, w0, h0):
        """黄锥足够近 → 延时 → 发 ~run_finished（任务 1 刹车线）。

        判定：置信度达标 + bbox 底边足够靠下 + bbox 足够大 + 位于画面中央区域，
        连续命中 yellow_brake_frames 帧后"上膛"，再过 yellow_brake_delay_s 秒
        发布 run_finished；只发一次。task_manager 收到后执行
        "刹车 → 等停 → TaskFinish → 松刹车"。
        """
        if not self.yellow_brake_enable:
            return
        if self._run_finished:
            return
        now = time.time()

        # 已上膛：倒计时到点就发完成信号（黄锥此时可能已出画面，不影响）
        if self._yellow_armed_ts is not None:
            if (now - self._yellow_armed_ts) >= float(self.yellow_brake_delay_s):
                self._run_finished = True
                self._yellow_triggered = True
                self.run_finished_pub.publish(Bool(data=True))
                rospy.loginfo(
                    "[cone] run finished: yellow brake line after %.2fs "
                    "(y2/h=%.2f)", now - self._yellow_armed_ts,
                    self._yellow_best_frac)
            return

        # 还没上膛：必须此前正常循迹过，避免起步前/静止时误触发
        if not self._has_tracked:
            return

        cx0 = float(w0) * 0.5
        half_w = float(w0) * 0.5 * float(self.yellow_brake_center_frac)
        h_min = float(self.yellow_brake_min_height_frac) * float(h0)
        y_min = float(self.yellow_brake_bottom_frac) * float(h0)

        best = None
        for d in yellow:
            if float(d["conf"]) < float(self.yellow_brake_conf):
                continue
            bh = float(d["y2"]) - float(d["y1"])
            if bh < h_min:
                continue
            if float(d["y2"]) < y_min:
                continue
            if abs(float(d["cx"]) - cx0) > half_w:
                continue
            if best is None or float(d["y2"]) > float(best["y2"]):
                best = d

        if best is None:
            self._yellow_close_count = 0
            return

        self._yellow_close_count += 1
        self._yellow_best_frac = float(best["y2"]) / float(h0)
        rospy.loginfo_throttle(
            0.5, "[cone] yellow close: y2/h=%.2f conf=%.2f frames=%d",
            self._yellow_best_frac, float(best["conf"]),
            self._yellow_close_count)

        if self._yellow_close_count >= int(self.yellow_brake_frames):
            self._yellow_armed_ts = now
            rospy.loginfo(
                "[cone] yellow brake line detected -> run_finished in %.2fs "
                "(y2/h=%.2f)", float(self.yellow_brake_delay_s),
                self._yellow_best_frac)

    # ── Debug visualisation ────────────────────────────────────────
    def _publish_debug(self, frame, left, right, yellow, mids,
                       cmd, cx_img, infer_ms, track_pt, track_dbg=None):
        dbg = frame.copy()
        ok = track_pt is not None
        sc = (0, 200, 0) if ok else (0, 0, 220)

        for d in left:
            cv2.rectangle(dbg,
                          (int(d["x1"]), int(d["y1"])),
                          (int(d["x2"]), int(d["y2"])), (255, 0, 0), 2)
            cv2.putText(dbg, "B%.2f" % d["conf"],
                        (int(d["x1"]), int(d["y1"]) - 4),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 0, 0), 1)
        for d in right:
            cv2.rectangle(dbg,
                          (int(d["x1"]), int(d["y1"])),
                          (int(d["x2"]), int(d["y2"])), (0, 140, 255), 2)
            cv2.putText(dbg, "O%.2f" % d["conf"],
                        (int(d["x1"]), int(d["y1"]) - 4),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 140, 255), 1)
        # 黄锥（3 类模型新增）：只画框/标分数，不参与控制
        for d in yellow:
            cv2.rectangle(dbg,
                          (int(d["x1"]), int(d["y1"])),
                          (int(d["x2"]), int(d["y2"])), (0, 255, 255), 2)
            cv2.putText(dbg, "Y%.2f" % d["conf"],
                        (int(d["x1"]), int(d["y1"]) - 4),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 255), 1)

        if track_dbg is not None:
            y0 = track_dbg.get("y_lo", 0)
            y1 = track_dbg.get("y_hi", dbg.shape[0] - 1)
            _draw_poly_on_image(dbg, track_dbg.get("left_poly"), y0, y1,
                                (255, 120, 0), 2)
            _draw_poly_on_image(dbg, track_dbg.get("right_poly"), y0, y1,
                                (0, 180, 255), 2)
            _draw_poly_on_image(dbg, track_dbg.get("center_poly"), y0, y1,
                                (0, 255, 0), 2)

        for p in mids:
            cv2.circle(dbg, (int(p[0]), int(p[1])), 3, (0, 255, 0), -1)

        if track_pt is not None:
            cv2.circle(dbg, (int(track_pt[0]), int(track_pt[1])),
                       8, (0, 255, 255), -1)
            cv2.line(dbg,
                     (int(cx_img), dbg.shape[0] - 1),
                     (int(track_pt[0]), int(track_pt[1])),
                     (0, 255, 255), 2)

        cv2.line(dbg, (int(cx_img), 0),
                 (int(cx_img), dbg.shape[0] - 1), (200, 200, 200), 1)

        cv2.rectangle(dbg, (0, 0), (dbg.shape[1], 36), sc, -1)
        if not ok:
            tag = "STOP"
        elif track_dbg is not None and track_dbg.get("is_straight_speed"):
            tag = "ACC"
        elif track_dbg is not None and track_dbg.get("is_straight"):
            tag = "STR"
        else:
            tag = "TRK"
        paired = 0
        if track_dbg is not None:
            paired = int(track_dbg.get("paired_count", 0))
        actual_v, _, _, _ = self._get_actual_motion()
        if actual_v is None:
            act_s = "act=n/a"
        else:
            act_s = "act=%.2f" % float(actual_v)
        if self._yellow_triggered:
            yb_s = "FIRED"
        elif self._yellow_armed_ts is not None:
            yb_s = "ARM"
        else:
            yb_s = "-"
        text = ("%s  cmd=%.2f %s cap=%.2f w=%.3f "
                "lost=%d str=%d infer=%.0fms B=%d O=%d Y=%d p=%d yb=%s") % (
            tag, cmd.linear.x, act_s, self._speed_cap(),
            cmd.angular.z,
            self._track_lost_count, self._straight_frame_count,
            infer_ms, len(left), len(right), len(yellow), paired, yb_s)
        cv2.putText(dbg, text, (6, 24),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)

        try:
            self.debug_pub.publish(self.bridge.cv2_to_imgmsg(dbg, "bgr8"))
        except CvBridgeError as e:
            rospy.logwarn_throttle(2.0, "debug publish: %s", e)


if __name__ == "__main__":
    rospy.init_node("yolo_trt_cone_follower", anonymous=False)
    YoloTrtConeFollower()
    rospy.spin()
