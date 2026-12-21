#!/usr/bin/env python
# -*- coding: utf-8 -*-

import inspect
import os
import subprocess
import sys
import threading

import cv2
import numpy as np


def _supports_weights_only(loader):
    # 工控机是 python2.7，没有 inspect.signature；旧版 torch.load 也没有 weights_only 参数
    signature = getattr(inspect, "signature", None)
    if signature is None:
        return False
    try:
        return "weights_only" in signature(loader).parameters
    except (TypeError, ValueError):
        return False


def letterbox(image, size):
    height, width = image.shape[:2]
    ratio_value = min(float(size) / height, float(size) / width)
    resized = (int(round(width * ratio_value)), int(round(height * ratio_value)))
    dw = (size - resized[0]) / 2.0
    dh = (size - resized[1]) / 2.0
    if (width, height) != resized:
        image = cv2.resize(image, resized, interpolation=cv2.INTER_LINEAR)
    top, bottom = int(round(dh - 0.1)), int(round(dh + 0.1))
    left, right = int(round(dw - 0.1)), int(round(dw + 0.1))
    image = cv2.copyMakeBorder(image, top, bottom, left, right,
                               cv2.BORDER_CONSTANT, value=(114, 114, 114))
    return image, (ratio_value, ratio_value), (dw, dh)


def preprocess(image, size):
    input_image, ratio, padding = letterbox(image, size)
    input_image = cv2.cvtColor(input_image, cv2.COLOR_BGR2RGB)
    input_image = input_image.astype(np.float32) / 255.0
    input_image = np.ascontiguousarray(input_image.transpose(2, 0, 1)[None])
    return input_image, ratio, padding


def numpy_nms(boxes, scores, iou_threshold):
    if len(boxes) == 0:
        return []
    boxes = np.asarray(boxes, dtype=np.float32)
    scores = np.asarray(scores, dtype=np.float32)
    order = scores.argsort()[::-1]
    areas = np.maximum(0.0, boxes[:, 2] - boxes[:, 0]) * np.maximum(
        0.0, boxes[:, 3] - boxes[:, 1])
    keep = []
    while order.size:
        index = int(order[0])
        keep.append(index)
        if order.size == 1:
            break
        rest = order[1:]
        xx1 = np.maximum(boxes[index, 0], boxes[rest, 0])
        yy1 = np.maximum(boxes[index, 1], boxes[rest, 1])
        xx2 = np.minimum(boxes[index, 2], boxes[rest, 2])
        yy2 = np.minimum(boxes[index, 3], boxes[rest, 3])
        intersection = np.maximum(0.0, xx2 - xx1) * np.maximum(0.0, yy2 - yy1)
        iou = intersection / (areas[index] + areas[rest] - intersection + 1e-6)
        order = rest[iou <= iou_threshold]
    return keep


class TorchConeDetector(object):
    def __init__(self, params):
        weights = params["weights_path"]
        root = params["yolov5_root"]
        if not os.path.isfile(weights):
            raise RuntimeError("PyTorch 模型不存在: %s" % weights)
        if not os.path.isdir(root):
            raise RuntimeError("YOLOv5 目录不存在: %s" % root)
        if root not in sys.path:
            sys.path.insert(0, root)
        try:
            import torch
            from models.common import DetectMultiBackend
            from utils.general import check_img_size, non_max_suppression, scale_coords
            from utils.torch_utils import select_device
        except ImportError as exc:
            raise RuntimeError("无法导入 PyTorch/YOLOv5: %s" % exc)

        self.torch = torch
        self.non_max_suppression = non_max_suppression
        self.scale_coords = scale_coords
        self.confidence = float(params["conf_thres"])
        self.iou = float(params["iou_thres"])
        self.max_det = int(params["max_det"])
        self.device = select_device(params["device"])
        original_load = torch.load
        if _supports_weights_only(original_load):
            def load_checkpoint(*args, **kwargs):
                kwargs["weights_only"] = False
                return original_load(*args, **kwargs)
            torch.load = load_checkpoint
        try:
            self.model = DetectMultiBackend(weights, device=self.device, dnn=False)
        finally:
            torch.load = original_load
        self.size = check_img_size(int(params["model_imgsz"]), s=self.model.stride)
        self.half = bool(params["fp16"]) and self.device.type != "cpu"
        if self.model.pt or self.model.jit:
            self.model.model.half() if self.half else self.model.model.float()
        self.model.warmup(imgsz=(1, 3, self.size, self.size), half=self.half)

    def infer(self, image):
        input_image, _, _ = preprocess(image, self.size)
        tensor = self.torch.from_numpy(input_image).to(self.device)
        tensor = tensor.half() if self.half else tensor.float()
        with self.torch.no_grad():
            prediction = self.model(tensor, augment=False, visualize=False)
            prediction = self.non_max_suppression(
                prediction, self.confidence, self.iou, max_det=self.max_det)[0]
        if prediction is None or len(prediction) == 0:
            return []
        prediction[:, :4] = self.scale_coords(
            input_image.shape[2:], prediction[:, :4], image.shape).round()
        values = prediction.detach().cpu().numpy()
        return [{
            "class_id": int(row[5]),
            "confidence": float(row[4]),
            "box": [float(value) for value in row[:4]],
            "point": [float((row[0] + row[2]) * 0.5), float(row[3])],
        } for row in values]

    def close(self):
        pass


class TensorRtEngine(object):
    def __init__(self, params):
        try:
            import tensorrt as trt
            import pycuda.driver as cuda
        except ImportError as exc:
            raise RuntimeError("无法导入 TensorRT/PyCUDA: %s" % exc)
        self.trt = trt
        self.cuda = cuda
        self.size = int(params["model_imgsz"])
        self.input_name = None
        self.closed = False
        self.lock = threading.Lock()
        cuda.init()
        self.cuda_context = cuda.Device(int(params.get("cuda_device", 0))).make_context()
        try:
            engine_path = params["engine_path"]
            if not engine_path or not os.path.isfile(engine_path):
                engine_path = self.build_engine(params)
            self.logger = trt.Logger(trt.Logger.WARNING)
            with open(engine_path, "rb") as engine_file:
                runtime = trt.Runtime(self.logger)
                self.engine = runtime.deserialize_cuda_engine(engine_file.read())
            if self.engine is None:
                raise RuntimeError("TensorRT engine 反序列化失败: %s" % engine_path)
            self.context = self.engine.create_execution_context()
            for index in range(self.engine.num_bindings):
                if self.engine.binding_is_input(index):
                    shape = (1, 3, self.size, self.size)
                    self.context.set_binding_shape(index, shape)
                    self.input_name = self.engine.get_binding_name(index)
            self.bindings = [0] * self.engine.num_bindings
            self.host_memories = []
            self.device_memories = []
            self.outputs = []
            for index in range(self.engine.num_bindings):
                shape = tuple(self.context.get_binding_shape(index))
                if not shape or -1 in shape:
                    raise RuntimeError("无法确定 TensorRT binding %d 的形状: %s" % (index, shape))
                host = cuda.pagelocked_empty(trt.volume(shape), trt.nptype(
                    self.engine.get_binding_dtype(index)))
                device = cuda.mem_alloc(host.nbytes)
                self.host_memories.append(host)
                self.device_memories.append(device)
                self.bindings[index] = int(device)
                if not self.engine.binding_is_input(index):
                    self.outputs.append((host, shape))
            self.input_index = next(index for index in range(self.engine.num_bindings)
                                    if self.engine.binding_is_input(index))
            self.stream = cuda.Stream()
        except Exception:
            self.close()
            raise

    def build_engine(self, params):
        onnx_path = params["onnx_path"]
        engine_path = params["engine_path"]
        if not os.path.isfile(onnx_path):
            raise RuntimeError("需要有效 engine_path，或用于构建 engine 的 onnx_path: %s" % onnx_path)
        if not engine_path:
            raise RuntimeError("由 ONNX 构建时必须设置 engine_path 作为输出路径")
        parent = os.path.dirname(os.path.abspath(engine_path))
        if not os.path.isdir(parent):
            os.makedirs(parent)
        command = [
            "trtexec", "--onnx=%s" % onnx_path, "--saveEngine=%s" % engine_path,
            "--workspace=%d" % int(params["trt_workspace_mb"]),
            "--shapes=input:1x3x%dx%d" % (self.size, self.size),
        ]
        if params["fp16"]:
            command.append("--fp16")
        process = subprocess.Popen(command, stdout=subprocess.PIPE,
                                   stderr=subprocess.STDOUT,
                                   universal_newlines=True)
        output = process.communicate()[0] or ""
        if process.returncode != 0:
            raise RuntimeError("trtexec 构建失败:\n%s" % output[-5000:])
        return engine_path

    def infer(self, input_image):
        with self.lock:
            if self.closed:
                raise RuntimeError("TensorRT engine 已关闭")
            self.cuda_context.push()
            try:
                np.copyto(self.host_memories[self.input_index], input_image.ravel())
                self.cuda.memcpy_htod_async(
                    self.device_memories[self.input_index],
                    self.host_memories[self.input_index], self.stream)
                self.context.execute_async_v2(
                    bindings=self.bindings, stream_handle=self.stream.handle)
                for host, _ in self.outputs:
                    index = self.host_memories.index(host)
                    self.cuda.memcpy_dtoh_async(host, self.device_memories[index], self.stream)
                self.stream.synchronize()
                return [host.reshape(shape).copy() for host, shape in self.outputs]
            finally:
                self.cuda_context.pop()

    def close(self):
        with getattr(self, "lock", threading.Lock()):
            if getattr(self, "closed", True):
                return
            self.closed = True
            for memory in getattr(self, "device_memories", []):
                try:
                    memory.free()
                except Exception:
                    pass
            self.device_memories = []
            context = getattr(self, "cuda_context", None)
            if context is not None:
                try:
                    context.pop()
                except Exception:
                    pass
                try:
                    context.detach()
                except Exception:
                    pass
                self.cuda_context = None


class TensorRtConeDetector(object):
    def __init__(self, params):
        self.engine = TensorRtEngine(params)
        self.size = int(params["model_imgsz"])
        self.confidence = float(params["conf_thres"])
        self.iou = float(params["iou_thres"])
        self.max_det = int(params["max_det"])
        self.layout = str(params["trt_output_layout"]).lower()
        if self.layout not in ("yolov5", "yolov8"):
            raise ValueError("trt_output_layout 必须为 yolov5 或 yolov8")

    def infer(self, image):
        input_image, ratio, padding = preprocess(image, self.size)
        outputs = self.engine.infer(input_image)
        if not outputs:
            return []
        prediction = np.asarray(outputs[0], dtype=np.float32)
        if prediction.ndim == 3 and prediction.shape[0] == 1:
            prediction = prediction[0]
        if prediction.ndim == 2 and prediction.shape[0] < prediction.shape[1]:
            prediction = prediction.T
        minimum_columns = 6 if self.layout == "yolov5" else 5
        if (prediction.ndim != 2 or prediction.shape[0] == 0 or
                prediction.shape[1] < minimum_columns):
            return []
        if self.layout == "yolov5":
            class_scores = prediction[:, 5:] * prediction[:, 4:5]
        else:
            class_scores = prediction[:, 4:]
        class_ids = np.argmax(class_scores, axis=1).astype(np.int32)
        scores = class_scores[np.arange(len(class_scores)), class_ids]
        valid = scores >= self.confidence
        if not np.any(valid):
            return []
        prediction = prediction[valid]
        scores = scores[valid]
        class_ids = class_ids[valid]
        cx, cy, width, height = prediction[:, :4].T
        boxes = np.stack((cx - width / 2.0, cy - height / 2.0,
                          cx + width / 2.0, cy + height / 2.0), axis=1)
        boxes[:, [0, 2]] = (boxes[:, [0, 2]] - padding[0]) / ratio[0]
        boxes[:, [1, 3]] = (boxes[:, [1, 3]] - padding[1]) / ratio[1]
        boxes[:, [0, 2]] = np.clip(boxes[:, [0, 2]], 0, image.shape[1] - 1)
        boxes[:, [1, 3]] = np.clip(boxes[:, [1, 3]], 0, image.shape[0] - 1)
        valid = (boxes[:, 2] > boxes[:, 0]) & (boxes[:, 3] > boxes[:, 1])
        boxes, scores, class_ids = boxes[valid], scores[valid], class_ids[valid]
        detections = []
        for class_id in np.unique(class_ids):
            indices = np.where(class_ids == class_id)[0]
            for kept in numpy_nms(boxes[indices], scores[indices], self.iou):
                index = int(indices[kept])
                x1, y1, x2, y2 = boxes[index]
                detections.append({
                    "class_id": int(class_ids[index]),
                    "confidence": float(scores[index]),
                    "box": [float(x1), float(y1), float(x2), float(y2)],
                    "point": [float((x1 + x2) * 0.5), float(y2)],
                })
        detections.sort(key=lambda item: item["confidence"], reverse=True)
        return detections[:self.max_det]

    def close(self):
        self.engine.close()


def create_detector(params):
    backend = str(params["model_backend"]).lower()
    if backend == "auto":
        model_path = str(params["weights_path"] or params["engine_path"] or params["onnx_path"])
        if not model_path:
            raise ValueError("必须设置锥桶模型 weights_path 或 engine_path/onnx_path")
        backend = "pytorch" if model_path.lower().endswith(".pt") else "tensorrt"
    if backend in ("pytorch", "torch", "pt"):
        return TorchConeDetector(params)
    if backend in ("tensorrt", "trt", "onnx", "engine"):
        return TensorRtConeDetector(params)
    raise ValueError("未知 model_backend: %s" % backend)
