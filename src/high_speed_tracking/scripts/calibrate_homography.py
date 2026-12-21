#!/usr/bin/env python
# -*- coding: utf-8 -*-

import os
import threading

import cv2
import numpy as np
import rospy
import yaml
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image

from track_geometry import GroundHomography


class HomographyCalibrator(object):
    labels = ("1 near-left", "2 near-right", "3 far-right", "4 far-left")

    def __init__(self):
        self.bridge = CvBridge()
        self.image_topic = rospy.get_param("~image_topic", "/camera/color/image_raw")
        # 用 realpath：经 devel/lib 的符号链接启动时，__file__ 在 devel 下，实参路径才对
        default_output = os.path.join(
            os.path.dirname(os.path.realpath(__file__)), "../config/homography.yaml")
        self.output_file = os.path.abspath(
            rospy.get_param("~output_file", default_output))
        self.near_width = self.positive_param("~near_width_m", 1.5)
        self.far_width = self.positive_param("~far_width_m", 1.5)
        self.row_distance = self.positive_param("~row_distance_m", 5.0)
        self.frame = None
        self.points = []
        self.lock = threading.Lock()
        self.window = "Homography calibration"
        cv2.namedWindow(self.window, cv2.WINDOW_NORMAL)
        cv2.setMouseCallback(self.window, self.on_mouse)
        self.subscriber = rospy.Subscriber(self.image_topic, Image, self.image_callback,
                                           queue_size=1, buff_size=2 ** 24)
        rospy.loginfo("标定顺序：近左、近右、远右、远左；点击锥桶底边中点。")
        rospy.loginfo("按键：u 撤销，r 清空，四点后 c 保存，q/ESC 退出。输出：%s", self.output_file)

    @staticmethod
    def positive_param(name, default):
        value = float(rospy.get_param(name, default))
        if value <= 0:
            raise ValueError("%s 必须大于 0" % name)
        return value

    def image_callback(self, message):
        try:
            frame = self.bridge.imgmsg_to_cv2(message, "bgr8")
        except CvBridgeError as exc:
            rospy.logwarn_throttle(2.0, "cv_bridge: %s", exc)
            return
        with self.lock:
            self.frame = frame

    def on_mouse(self, event, x, y, flags, userdata):
        if event == cv2.EVENT_LBUTTONUP and len(self.points) < 4:
            self.points.append((float(x), float(y)))

    def draw(self, frame):
        display = frame.copy()
        for index, point in enumerate(self.points):
            xy = tuple(int(round(value)) for value in point)
            cv2.circle(display, xy, 6, (0, 0, 255), -1)
            cv2.putText(display, self.labels[index], (xy[0] + 8, xy[1] - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
        if len(self.points) > 1:
            cv2.polylines(display, [cv2.convexHull(
                np.asarray(self.points, dtype="int32"))], True,
                (0, 255, 255), 1)
        next_label = self.labels[len(self.points)] if len(self.points) < 4 else "press c to save"
        cv2.putText(display, next_label, (15, 30), cv2.FONT_HERSHEY_SIMPLEX,
                    0.7, (0, 255, 255), 2)
        return display

    def config(self):
        with self.lock:
            if self.frame is None:
                raise RuntimeError("尚未收到相机图像")
            height, width = self.frame.shape[:2]
        destination = [
            [-self.near_width / 2.0, 0.0],
            [self.near_width / 2.0, 0.0],
            [self.far_width / 2.0, self.row_distance],
            [-self.far_width / 2.0, self.row_distance],
        ]
        return {
            "calibrated": True,
            "image_width": width,
            "image_height": height,
            "source_points": [[float(x), float(y)] for x, y in self.points],
            "destination_points": destination,
            "bev_width": int(rospy.get_param("~bev_width", 700)),
            "bev_height": int(rospy.get_param("~bev_height", 800)),
            "x_min_m": float(rospy.get_param("~x_min_m", -3.0)),
            "x_max_m": float(rospy.get_param("~x_max_m", 3.0)),
            "y_min_m": float(rospy.get_param("~y_min_m", -1.0)),
            "y_max_m": float(rospy.get_param("~y_max_m", 12.0)),
        }

    def save(self):
        config = self.config()
        GroundHomography(config)
        parent = os.path.dirname(self.output_file)
        if not os.path.isdir(parent):
            os.makedirs(parent)
        with open(self.output_file, "w") as output:
            # 工控机 PyYAML 3.12 不支持 sort_keys（5.1 才有），别加该参数
            yaml.safe_dump(config, output, default_flow_style=False)
        rospy.loginfo("标定已保存并通过矩阵校验：%s", self.output_file)

    def run(self):
        while not rospy.is_shutdown():
            with self.lock:
                frame = None if self.frame is None else self.frame.copy()
            if frame is not None:
                cv2.imshow(self.window, self.draw(frame))
            key = cv2.waitKey(30) & 0xFF
            if key in (27, ord("q")):
                break
            if key == ord("u") and self.points:
                self.points.pop()
            elif key == ord("r"):
                self.points = []
            elif key == ord("c"):
                if len(self.points) != 4:
                    rospy.logwarn("必须先选择四个标定点")
                    continue
                try:
                    self.save()
                    break
                except (ValueError, RuntimeError, IOError) as exc:
                    rospy.logerr("保存标定失败：%s", exc)
        cv2.destroyAllWindows()


def main():
    rospy.init_node("homography_calibrator")
    HomographyCalibrator().run()


if __name__ == "__main__":
    main()
