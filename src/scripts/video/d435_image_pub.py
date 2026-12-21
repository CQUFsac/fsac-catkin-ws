#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""d435_image_pub.py —— 把 RealSense D435 的彩色流发布成 ROS 图像话题。

用途（两个，互不冲突）:
  1) A11 车辆状态视频的「第一视角」: rviz 的 Image 显示 / image_view 订阅本话题,
     和"环境感知与路径规划虚拟视角"摆在同一个屏幕上, 一次屏录即得帧级同步的两路画面。
  2) 任务 1/3（yolo 循迹）默认订阅 /camera/color/image_raw, 而 realsense2_camera
     已不在工作区（幽灵包: devel/share 有、src 里没有、devel/lib 连节点可执行都没有）
     => 该话题原本没有发布者, 本节点把它补上。

⚠️ 不要拿 src/vision/scripts/read_d435.py 当图像源: 它的 while 循环里第 39 行是
   `continue`, 后面的灰度/轮廓/imshow 代码全部不可达, 既不发话题也不显示图像。

运行:  python d435_image_pub.py            (工控机 python = 2.7)
参数:
  ~image_topic   默认 /camera/color/image_raw
  ~fps           默认 15（录制/显示够用, 降低 CPU 与带宽）
  ~width ~height 默认 640x480
  ~frame_id      默认 camera_color_optical_frame
"""

import sys

import numpy as np
import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError

try:
    import pyrealsense2 as rs
except ImportError:
    rs = None


def main():
    rospy.init_node("d435_image_pub")

    if rs is None:
        rospy.logerr("[d435] 没有 pyrealsense2 —— 先确认 D435 驱动: pip install pyrealsense2")
        sys.exit(1)

    topic = rospy.get_param("~image_topic", "/camera/color/image_raw")
    fps = float(rospy.get_param("~fps", 15.0))
    width = int(rospy.get_param("~width", 640))
    height = int(rospy.get_param("~height", 480))
    frame_id = rospy.get_param("~frame_id", "camera_color_optical_frame")

    if fps <= 0.0:
        rospy.logerr("[d435] ~fps 必须 > 0 (当前 %s)", fps)
        sys.exit(1)

    bridge = CvBridge()
    pub = rospy.Publisher(topic, Image, queue_size=1)

    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, 30)

    try:
        pipeline.start(config)
    except Exception as e:
        # 常见原因: 相机没插 / 被别的进程占用（比如另一个 read_d435.py 在跑）
        rospy.logerr("[d435] pipeline.start 失败: %s", e)
        rospy.logerr("[d435] 检查: 相机是否插好、是否被其它进程占用 (lsusb | grep Intel)")
        sys.exit(1)

    rospy.loginfo("[d435] 已发布 %s  %dx%d @ %.1f Hz  frame_id=%s",
                  topic, width, height, fps, frame_id)

    rate = rospy.Rate(fps)
    n_ok = 0
    n_err = 0
    try:
        while not rospy.is_shutdown():
            try:
                frames = pipeline.wait_for_frames(1000)
            except RuntimeError as e:
                # 单帧超时或设备热插拔: 不退出, 等下一拍（运行时拔线是现场常见情况）
                rospy.logwarn_throttle(5.0, "[d435] wait_for_frames 超时: %s", e)
                continue

            color = frames.get_color_frame()
            if not color:
                continue

            img = np.asanyarray(color.get_data())

            try:
                msg = bridge.cv2_to_imgmsg(img, "bgr8")
            except CvBridgeError as e:
                n_err += 1
                rospy.logwarn_throttle(5.0, "[d435] cv2_to_imgmsg 失败: %s", e)
                continue

            # 用采集时刻的系统时间打戳, 便于事后与 bag 对齐
            msg.header.stamp = rospy.Time.now()
            msg.header.frame_id = frame_id
            pub.publish(msg)

            n_ok += 1
            rospy.loginfo_throttle(5.0, "[d435] 已发布 %d 帧 (转换失败 %d)", n_ok, n_err)

            rate.sleep()
    finally:
        pipeline.stop()
        rospy.loginfo("[d435] 已停止, 累计发布 %d 帧, 转换失败 %d 帧", n_ok, n_err)


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
