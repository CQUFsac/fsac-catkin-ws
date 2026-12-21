#!/usr/bin/env python
# -*- coding: utf-8 -*-

import json
import os
import time

import cv2
import numpy as np
import rospy
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Point32, PolygonStamped
from sensor_msgs.msg import Image
from std_msgs.msg import String

from detectors import create_detector
from track_geometry import (GroundHomography, fit_centerline, pair_boundaries,
                            smooth_centerline)


DEFAULTS = {
    "image_topic": "/camera/color/image_raw",
    "model_backend": "auto",
    "weights_path": "",
    "onnx_path": "",
    "engine_path": "",
    "yolov5_root": "",
    "device": "0",
    "cuda_device": 0,
    "model_imgsz": 640,
    "conf_thres": 0.4,
    "iou_thres": 0.45,
    "max_det": 80,
    "fp16": True,
    "trt_workspace_mb": 2048,
    "trt_output_layout": "yolov5",
    "left_class_id": 1,
    "right_class_id": 0,
    "frame_id": "camera_ground",
    "debug_image_topic": "/high_speed_tracking/debug_image",
    "bev_image_topic": "/high_speed_tracking/bev_image",
    "centerline_topic": "/high_speed_tracking/centerline",
    "status_topic": "/high_speed_tracking/tracking_status",
    "min_track_width_m": 0.8,
    "max_track_width_m": 5.0,
    "max_pair_dy_m": 1.2,
    "poly_degree": 2,
    "fit_residual_threshold_m": 0.45,
    "centerline_samples": 50,
    "smoothing_alpha": 0.35,
    "publish_debug": True,
}


class HighSpeedTrackingNode(object):
    def __init__(self):
        self.params = {name: rospy.get_param("~" + name, default)
                       for name, default in DEFAULTS.items()}
        # 用 realpath：经 devel/lib 的符号链接启动时，__file__ 在 devel 下，实参路径才对
        default_calibration = os.path.join(
            os.path.dirname(os.path.realpath(__file__)),
            "../config/homography.yaml")
        calibration_file = rospy.get_param("~calibration_file", default_calibration)
        self.homography = GroundHomography.from_file(calibration_file)
        self.detector = create_detector(self.params)
        self.bridge = CvBridge()
        self.previous_centerline = None
        self.debug_publisher = rospy.Publisher(
            self.params["debug_image_topic"], Image, queue_size=1)
        self.bev_publisher = rospy.Publisher(
            self.params["bev_image_topic"], Image, queue_size=1)
        self.centerline_publisher = rospy.Publisher(
            self.params["centerline_topic"], PolygonStamped, queue_size=1)
        self.status_publisher = rospy.Publisher(
            self.params["status_topic"], String, queue_size=1)
        self.subscriber = rospy.Subscriber(
            self.params["image_topic"], Image, self.image_callback,
            queue_size=1, buff_size=2 ** 24)
        rospy.on_shutdown(self.shutdown)
        rospy.loginfo("高速循迹感知节点已启动，图像：%s", self.params["image_topic"])

    def image_callback(self, message):
        started = time.time()
        try:
            frame = self.bridge.imgmsg_to_cv2(message, "bgr8")
            detections = self.detector.infer(frame)
            points = np.asarray([item["point"] for item in detections], dtype=np.float32)
            if len(points):
                world_points = self.homography.image_to_world(points)
                valid = self.homography.inside(world_points)
            else:
                world_points = np.empty((0, 2))
                valid = np.zeros(0, dtype=bool)
            left = [world_points[index] for index, item in enumerate(detections)
                    if valid[index] and item["class_id"] == int(self.params["left_class_id"])]
            right = [world_points[index] for index, item in enumerate(detections)
                     if valid[index] and item["class_id"] == int(self.params["right_class_id"])]
            pairs = pair_boundaries(left, right,
                                    float(self.params["min_track_width_m"]),
                                    float(self.params["max_track_width_m"]),
                                    float(self.params["max_pair_dy_m"]))
            fit = fit_centerline(pairs, int(self.params["poly_degree"]),
                                 float(self.params["fit_residual_threshold_m"]),
                                 int(self.params["centerline_samples"]))
            if fit is not None:
                centerline = smooth_centerline(fit["samples"], self.previous_centerline,
                                               float(self.params["smoothing_alpha"]))
                self.previous_centerline = centerline
                self.publish_centerline(message.header, centerline)
            else:
                centerline = None
                self.previous_centerline = None
            if bool(self.params["publish_debug"]):
                bev = self.homography.warp(frame)
                self.publish_images(message.header, frame, bev, detections,
                                    world_points, valid, pairs, centerline)
            status = {
                "tracking": fit is not None,
                "detections": len(detections),
                "left": len(left),
                "right": len(right),
                "pairs": len(pairs),
                "inliers": fit["inlier_count"] if fit is not None else 0,
                "processing_ms": round((time.time() - started) * 1000.0, 2),
            }
            self.status_publisher.publish(String(data=json.dumps(status)))
        except (CvBridgeError, ValueError, RuntimeError) as exc:
            self.previous_centerline = None
            rospy.logerr_throttle(2.0, "循迹帧处理失败：%s", exc)
            self.status_publisher.publish(String(data=json.dumps(
                {"tracking": False, "error": str(exc)})))

    def publish_centerline(self, header, centerline):
        message = PolygonStamped()
        message.header.stamp = header.stamp
        message.header.frame_id = str(self.params["frame_id"])
        for x_right, y_forward in centerline:
            message.polygon.points.append(Point32(
                x=float(y_forward), y=float(-x_right), z=0.0))
        self.centerline_publisher.publish(message)

    def publish_images(self, header, frame, bev, detections, world_points,
                       valid, pairs, centerline):
        debug = frame.copy()
        source = np.asarray(self.homography.source_points, dtype=np.int32)
        cv2.polylines(debug, [source], True, (0, 255, 255), 1)
        for index, detection in enumerate(detections):
            x1, y1, x2, y2 = [int(round(value)) for value in detection["box"]]
            color = self.class_color(detection["class_id"])
            cv2.rectangle(debug, (x1, y1), (x2, y2), color, 2)
            cv2.putText(debug, "%d %.2f" % (detection["class_id"], detection["confidence"]),
                        (x1, max(15, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)
            if valid[index]:
                point = tuple(int(round(value)) for value in detection["point"])
                cv2.circle(debug, point, 4, color, -1)
        for left, right in pairs:
            left_pixel = self.homography.world_to_pixels(left)[0]
            right_pixel = self.homography.world_to_pixels(right)[0]
            cv2.line(bev, tuple(left_pixel.astype(int)), tuple(right_pixel.astype(int)),
                     (0, 255, 255), 1)
            cv2.circle(bev, tuple(left_pixel.astype(int)), 6, (255, 0, 0), -1)
            cv2.circle(bev, tuple(right_pixel.astype(int)), 6, (0, 140, 255), -1)
        if centerline is not None:
            pixels = self.homography.world_to_pixels(centerline).astype(np.int32)
            cv2.polylines(bev, [pixels], False, (0, 255, 0), 4)
        self.publish_image(self.debug_publisher, header, debug)
        self.publish_image(self.bev_publisher, header, bev)

    def class_color(self, class_id):
        if class_id == int(self.params["left_class_id"]):
            return (255, 0, 0)
        if class_id == int(self.params["right_class_id"]):
            return (0, 140, 255)
        return (180, 180, 180)

    def publish_image(self, publisher, header, image):
        message = self.bridge.cv2_to_imgmsg(image, "bgr8")
        message.header.stamp = header.stamp
        message.header.frame_id = header.frame_id
        publisher.publish(message)

    def shutdown(self):
        self.detector.close()


def main():
    rospy.init_node("high_speed_tracking")
    HighSpeedTrackingNode()
    rospy.spin()


if __name__ == "__main__":
    main()
