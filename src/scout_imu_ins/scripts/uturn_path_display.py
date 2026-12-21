#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""uturn_path_display.py —— 只做一件事：把 U 型**规划路径**画到 rviz 里。

【用途】A11 视频第三格（"环境感知与路径规划虚拟视角"）。
  画面 = rviz（一条绿色规划路径）+ 旁边的 CAN 解码终端（`candump | decode_can.py`）。

【为什么这么简单】
  本节点**不订阅任何东西** —— 不用 IMU / 雷达 / 轮速 / `/odom` / `/cmd_vel`，
  只要把 yaml 里的点画出来。原先那套"按 `/cmd_vel` 做航迹推算 + 黄色箭头 + 橙色已走轨迹"
  已按使用者 **2026-10-14 的决定删除**：推算位姿不是定位结果，箭头位置与真车对不上，
  画面里"绿线 vs 箭头"还会互相矛盾。现在画面上只有一条**静态规划路径**：
  不会动、不会跑偏、不会错乱，也不会因为 `/cmd_vel` 上有别的发布者而抖动。

【它发什么】
  /imu_ins/recorded_path   nav_msgs/Path   （latched + 每 ~republish 秒重发）—— rviz 的绿线
  TF  odom -> uturn_display（**静态单位变换**）—— 只为让 rviz 的 Fixed Frame `odom` 存在。
      ⚠️ 子坐标系故意**不叫** base_link：它不表示任何车辆位姿，也避免将来装了 IMU/里程计
      之后与真实 `odom->base_link` 打架。

【路径点的坐标系语义】
  yaml 里的点是**相对回放起点**的（`relative_to_start: true`）：第一个点是 (0,0,0)。
  本节点直接按这个坐标画，不再做任何变换。

【用法】
    rosrun scout_imu_ins uturn_path_display.py
    rosrun scout_imu_ins uturn_path_display.py _path_file:=/abs/path/uturn_path.yaml
    roslaunch scout_imu_ins uturn_display.launch          # 一键：本节点 + rviz

【换一条形状不同的路径】
  改 `paths/uturn_path.yaml`，或用生成器重算，例如"直行 5 m + 半径 0.637 m 的 180° 掉头"：
    python ~/catkin_ws/src/scout_imu_ins/scripts/gen_uturn_path.py \
           --length 5.0 --radius 0.637 --spacing 0.1 --speed 0.5

py2.7 / py3 兼容；纯 LF。
"""

import math
import os

import rospy
import tf2_ros
import yaml
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Path


def load_path_points(path_file):
    """读路径 yaml，返回 [(x, y, yaw), ...]（相对起点的坐标，纯函数便于离线测试）。"""
    with open(path_file, "r") as f:
        data = yaml.safe_load(f) or {}
    pts = []
    for p in data.get("points", []):
        pts.append((float(p["x"]), float(p["y"]), float(p.get("yaw", 0.0))))
    return pts


class UturnDisplay(object):
    def __init__(self):
        rospy.init_node("uturn_display")

        here = os.path.dirname(os.path.realpath(__file__))
        default_path = os.path.join(os.path.dirname(here), "paths", "uturn_path.yaml")

        self.frame = rospy.get_param("~frame_id", "odom")
        # 子坐标系刻意不用 base_link：它不代表车辆位姿，也不与将来的真实 odom 打架
        self.child_frame = rospy.get_param("~child_frame", "uturn_display")
        self.path_file = rospy.get_param("~path_file", default_path)
        self.republish = float(rospy.get_param("~republish", 2.0))

        if not os.path.isfile(self.path_file):
            rospy.logerr("[pd] 找不到路径文件: %s", self.path_file)
            raise SystemExit(1)
        self.pts = load_path_points(self.path_file)
        if len(self.pts) < 2:
            rospy.logerr("[pd] 路径点太少（%d）", len(self.pts))
            raise SystemExit(1)

        xs = [p[0] for p in self.pts]
        ys = [p[1] for p in self.pts]
        total = 0.0
        for i in range(1, len(self.pts)):
            total += math.hypot(self.pts[i][0] - self.pts[i - 1][0],
                                self.pts[i][1] - self.pts[i - 1][1])
        rospy.loginfo("[pd] 规划路径: %d 点, 长 %.2f m, x=[%.2f, %.2f] y=[%.2f, %.2f]  (%s)",
                      len(self.pts), total, min(xs), max(xs), min(ys), max(ys),
                      os.path.basename(self.path_file))
        rospy.loginfo("[pd] ⚠️ 静态【规划路径】显示，不是实时定位；本节点不订阅任何传感器")

        self.pub_path = rospy.Publisher("/imu_ins/recorded_path", Path, queue_size=1, latch=True)
        self._tf = tf2_ros.TransformBroadcaster()

        self._pub_path()
        self._pub_tf()
        rospy.Timer(rospy.Duration(self.republish), self._tick)

    # ------------------------------------------------------------------ 发布
    def _pub_path(self):
        stamp = rospy.Time.now()
        path = Path()
        path.header.frame_id = self.frame
        path.header.stamp = stamp
        for (x, y, yaw) in self.pts:
            ps = PoseStamped()
            ps.header.frame_id = self.frame
            ps.header.stamp = stamp
            ps.pose.position.x = x
            ps.pose.position.y = y
            ps.pose.position.z = 0.05
            ps.pose.orientation.z = math.sin(yaw * 0.5)
            ps.pose.orientation.w = math.cos(yaw * 0.5)
            path.poses.append(ps)
        self.pub_path.publish(path)

    def _pub_tf(self):
        """静态单位变换，只为让 rviz 的 Fixed Frame 存在（不代表任何位姿）。"""
        t = TransformStamped()
        t.header.stamp = rospy.Time.now()
        t.header.frame_id = self.frame
        t.child_frame_id = self.child_frame
        t.transform.translation.x = 0.0
        t.transform.translation.y = 0.0
        t.transform.translation.z = 0.0
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = 0.0
        t.transform.rotation.w = 1.0
        self._tf.sendTransform(t)

    def _tick(self, _evt):
        # 兜底重发：rviz 后开、或中途重启也能看到线（publisher 已 latch，双保险）
        self._pub_path()
        self._pub_tf()


if __name__ == "__main__":
    try:
        UturnDisplay()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
