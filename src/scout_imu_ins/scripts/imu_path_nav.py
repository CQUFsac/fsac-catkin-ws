#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""
IMU + 里程计惯导：遥控器录圈 → 保存路径 → 自动循迹

录制/回放均以各自启动时刻的 /odom 位姿为局部坐标原点；
保存的路径点为相对坐标，与全局 odom 漂移无关。

服务（/imu_ins/）：
  start_record   开始录制
  stop_record    停止并保存到 YAML
  start_replay   加载路径并开始循迹
  stop           停止运动

话题：
  /imu_ins/status         状态：IDLE / RECORDING / REPLAYING / DONE
  /imu_ins/recorded_path  nav_msgs/Path 可视化
  /imu_ins/path_marker    visualization_msgs/Marker 绿色线（RViz 备用）
"""

from __future__ import print_function

import math
import os
import threading

import rospkg
import rospy
import yaml
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from std_srvs.srv import Empty, EmptyResponse
from visualization_msgs.msg import Marker


def normalize_yaw(yaw):
    while yaw > math.pi:
        yaw -= 2.0 * math.pi
    while yaw < -math.pi:
        yaw += 2.0 * math.pi
    return yaw


def yaw_from_quaternion(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def dist_xy(ax, ay, bx, by):
    return math.hypot(ax - bx, ay - by)


def points_to_local_frame(points, origin_x, origin_y, origin_yaw):
    """将路径点从 odom 绝对坐标变换到以 origin 为原点的局部坐标。"""
    c = math.cos(origin_yaw)
    s = math.sin(origin_yaw)
    local = []
    for pt in points:
        dx = float(pt["x"]) - origin_x
        dy = float(pt["y"]) - origin_y
        local.append({
            "x": dx * c + dy * s,
            "y": -dx * s + dy * c,
            "yaw": normalize_yaw(float(pt["yaw"]) - origin_yaw),
            "t": float(pt.get("t", 0.0)),
        })
    return local


class ImuPathNav(object):
    STATE_IDLE = "IDLE"
    STATE_RECORDING = "RECORDING"
    STATE_REPLAYING = "REPLAYING"
    STATE_DONE = "DONE"

    def __init__(self):
        rospy.init_node("imu_ins", anonymous=False)

        pkg_path = rospkg.RosPack().get_path("scout_imu_ins")
        default_path_file = os.path.join(pkg_path, "paths", "lap_path.yaml")

        self.odom_topic = rospy.get_param("~odom_topic", "/imu_odom")
        self.imu_topic = rospy.get_param("~imu_topic", "/imu/data")
        self.cmd_vel_topic = rospy.get_param("~cmd_vel_topic", "/cmd_vel")
        self.frame_id = rospy.get_param("~frame_id", "odom")
        self.path_file = rospy.get_param("~path_file", default_path_file) or default_path_file
        self.path_file = os.path.abspath(self.path_file)

        self.record_min_dist = float(rospy.get_param("~record_min_dist", 0.15))
        self.record_min_yaw = float(rospy.get_param("~record_min_yaw", 0.08))
        self.imu_yaw_alpha = float(rospy.get_param("~imu_yaw_alpha", 0.02))
        self.replay_speed = float(rospy.get_param("~replay_speed", 0.35))
        self.max_speed = float(rospy.get_param("~max_speed", 0.8))
        self.max_angular = float(rospy.get_param("~max_angular", 1.0))
        self.waypoint_tol_xy = float(rospy.get_param("~waypoint_tol_xy", 0.25))
        self.goal_tol_xy = float(rospy.get_param("~goal_tol_xy", 0.25))
        self.goal_tol_yaw = float(rospy.get_param("~goal_tol_yaw", 0.25))
        self.control_rate = float(rospy.get_param("~control_rate", 20.0))
        self.loop_path = bool(rospy.get_param("~loop_path", False))
        self.auto_operation = rospy.get_param("~auto_operation", "")
        self.path_z_offset = float(rospy.get_param("~path_z_offset", 0.05))

        self._lock = threading.Lock()
        self._state = self.STATE_IDLE
        self._path_points = []
        self._record_points = []
        self._last_record_pose = None

        self._odom_x = 0.0
        self._odom_y = 0.0
        self._odom_yaw = 0.0
        self._fused_yaw = 0.0
        self._imu_yaw = 0.0
        self._last_imu_time = None
        self._odom_ready = False
        self._replay_index = 0

        self._origin_x = 0.0
        self._origin_y = 0.0
        self._origin_yaw = 0.0
        self._origin_set = False

        self._cmd_pub = rospy.Publisher(self.cmd_vel_topic, Twist, queue_size=1)
        self._status_pub = rospy.Publisher("~status", String, queue_size=1, latch=True)
        self._path_pub = rospy.Publisher("~recorded_path", Path, queue_size=1, latch=True)
        self._marker_pub = rospy.Publisher("~path_marker", Marker, queue_size=1, latch=True)

        rospy.Subscriber(self.odom_topic, Odometry, self._odom_cb, queue_size=20)
        rospy.Subscriber(self.imu_topic, Imu, self._imu_cb, queue_size=50)

        rospy.Service("~start_record", Empty, self._handle_start_record)
        rospy.Service("~stop_record", Empty, self._handle_stop_record)
        rospy.Service("~start_replay", Empty, self._handle_start_replay)
        rospy.Service("~stop", Empty, self._handle_stop)

        self._control_timer = rospy.Timer(
            rospy.Duration(1.0 / self.control_rate), self._control_loop
        )

        self._set_status(self.STATE_IDLE)
        rospy.loginfo("IMU INS ready | path=%s", self.path_file)

        if self.auto_operation == "record":
            rospy.Timer(rospy.Duration(1.0), self._auto_record_once, oneshot=True)
        elif self.auto_operation == "replay":
            rospy.Timer(rospy.Duration(2.0), self._auto_replay_once, oneshot=True)

    def _auto_record_once(self, _evt):
        self._handle_start_record(Empty())

    def _auto_replay_once(self, _evt):
        if self._load_path():
            self._begin_replay()

    def _set_status(self, text):
        with self._lock:
            self._state = text
        msg = String()
        msg.data = text
        self._status_pub.publish(msg)
        rospy.loginfo("[imu_ins] %s", text)

    def _odom_cb(self, msg):
        self._odom_x = msg.pose.pose.position.x
        self._odom_y = msg.pose.pose.position.y
        self._odom_yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        if not self._odom_ready:
            self._fused_yaw = self._odom_yaw
            self._imu_yaw = self._odom_yaw
            self._odom_ready = True
        else:
            self._fused_yaw = normalize_yaw(
                (1.0 - self.imu_yaw_alpha) * self._odom_yaw
                + self.imu_yaw_alpha * self._imu_yaw
            )
        self._maybe_record_point()

    def _imu_cb(self, msg):
        now = msg.header.stamp.to_sec() if msg.header.stamp else rospy.get_time()
        if self._last_imu_time is None:
            self._last_imu_time = now
            return
        dt = now - self._last_imu_time
        self._last_imu_time = now
        if dt <= 0.0 or dt > 0.5:
            return
        self._imu_yaw = normalize_yaw(self._imu_yaw + msg.angular_velocity.z * dt)

    def _set_origin(self, label):
        """以当前 /odom 位姿作为局部坐标原点。"""
        if not self._odom_ready:
            rospy.logwarn("%s: /odom not ready, origin not set.", label)
            return False
        self._origin_x = self._odom_x
        self._origin_y = self._odom_y
        self._origin_yaw = self._fused_yaw
        self._origin_set = True
        rospy.loginfo(
            "%s origin | odom=(%.3f, %.3f, %.3f rad)",
            label, self._origin_x, self._origin_y, self._origin_yaw,
        )
        return True

    def _to_local_pose(self, x, y, yaw):
        dx = x - self._origin_x
        dy = y - self._origin_y
        c = math.cos(self._origin_yaw)
        s = math.sin(self._origin_yaw)
        lx = dx * c + dy * s
        ly = -dx * s + dy * c
        return lx, ly, normalize_yaw(yaw - self._origin_yaw)

    def _local_to_odom_pose(self, lx, ly, lyaw):
        c = math.cos(self._origin_yaw)
        s = math.sin(self._origin_yaw)
        x = self._origin_x + lx * c - ly * s
        y = self._origin_y + lx * s + ly * c
        return x, y, normalize_yaw(self._origin_yaw + lyaw)

    def _current_pose(self):
        if not self._origin_set:
            return self._odom_x, self._odom_y, self._fused_yaw
        return self._to_local_pose(self._odom_x, self._odom_y, self._fused_yaw)

    def _maybe_record_point(self):
        with self._lock:
            if self._state != self.STATE_RECORDING:
                return
        x, y, yaw = self._current_pose()
        t = rospy.get_time()
        if self._last_record_pose is None:
            self._append_record_point(x, y, yaw, t)
            return
        lx, ly, lyaw, _ = self._last_record_pose
        if (
            dist_xy(x, y, lx, ly) >= self.record_min_dist
            or abs(normalize_yaw(yaw - lyaw)) >= self.record_min_yaw
        ):
            self._append_record_point(x, y, yaw, t)

    def _append_record_point(self, x, y, yaw, t):
        self._record_points.append(
            {"x": float(x), "y": float(y), "yaw": float(yaw), "t": float(t)}
        )
        self._last_record_pose = (x, y, yaw, t)
        self._publish_path_msg(self._record_points)
        if len(self._record_points) % 10 == 0:
            rospy.loginfo("Recording... %d points", len(self._record_points))

    def _publish_path_msg(self, points):
        stamp = rospy.Time.now()
        path = Path()
        path.header.frame_id = self.frame_id
        path.header.stamp = stamp
        for pt in points:
            if self._origin_set:
                px, py, pyaw = self._local_to_odom_pose(pt["x"], pt["y"], pt["yaw"])
            else:
                px, py, pyaw = pt["x"], pt["y"], pt["yaw"]
            ps = PoseStamped()
            ps.header.frame_id = self.frame_id
            ps.header.stamp = stamp
            ps.pose.position.x = px
            ps.pose.position.y = py
            ps.pose.position.z = self.path_z_offset
            ps.pose.orientation.z = math.sin(pyaw * 0.5)
            ps.pose.orientation.w = math.cos(pyaw * 0.5)
            path.poses.append(ps)
        self._path_pub.publish(path)

        marker = Marker()
        marker.header.frame_id = self.frame_id
        marker.header.stamp = stamp
        marker.ns = "recorded_path"
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.DELETE if len(points) < 2 else Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.1
        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.color.a = 1.0
        if len(points) >= 2:
            for pt in points:
                if self._origin_set:
                    px, py, _ = self._local_to_odom_pose(pt["x"], pt["y"], pt["yaw"])
                else:
                    px, py = pt["x"], pt["y"]
                p = Point()
                p.x = px
                p.y = py
                p.z = self.path_z_offset
                marker.points.append(p)
        self._marker_pub.publish(marker)

    def _save_path(self):
        if len(self._record_points) < 2:
            rospy.logwarn("Too few points (%d), not saved.", len(self._record_points))
            return False
        path_dir = os.path.dirname(self.path_file)
        if path_dir and not os.path.isdir(path_dir):
            os.makedirs(path_dir)
        data = {
            "frame_id": self.frame_id,
            "relative_to_start": True,
            "points": self._record_points,
        }
        with open(self.path_file, "w") as f:
            yaml.safe_dump(data, f, default_flow_style=False, allow_unicode=True)
        rospy.loginfo("Path saved: %s (%d points)", self.path_file, len(self._record_points))
        self._path_points = list(self._record_points)
        self._publish_path_msg(self._path_points)
        return True

    def _load_path(self):
        if not os.path.isfile(self.path_file):
            rospy.logerr("Path file not found: %s", self.path_file)
            return False
        with open(self.path_file, "r") as f:
            data = yaml.safe_load(f) or {}
        points = data.get("points", [])
        if len(points) < 2:
            rospy.logerr("Path file has too few points.")
            return False
        self.frame_id = data.get("frame_id", self.frame_id)
        if data.get("relative_to_start", False):
            self._path_points = points
        else:
            ox = float(points[0]["x"])
            oy = float(points[0]["y"])
            oyaw = float(points[0]["yaw"])
            self._path_points = points_to_local_frame(points, ox, oy, oyaw)
            rospy.logwarn(
                "Legacy absolute path converted to local frame using first point."
            )
        self._publish_path_msg(self._path_points)
        rospy.loginfo("Path loaded: %d points from %s", len(self._path_points), self.path_file)
        return True

    def _handle_start_record(self, _req):
        with self._lock:
            if self._state == self.STATE_REPLAYING:
                rospy.logwarn("Stop replay before recording.")
                return EmptyResponse()
            self._record_points = []
            self._last_record_pose = None
        if not self._set_origin("Record"):
            return EmptyResponse()
        self._publish_path_msg([])
        self._publish_stop()
        self._set_status(self.STATE_RECORDING)
        x, y, yaw = self._current_pose()
        self._append_record_point(x, y, yaw, rospy.get_time())
        rospy.loginfo("Recording started. Drive one lap with remote, then call ~stop_record.")
        return EmptyResponse()

    def _handle_stop_record(self, _req):
        with self._lock:
            if self._state != self.STATE_RECORDING:
                rospy.logwarn("Not in RECORDING state.")
                return EmptyResponse()
        ok = self._save_path()
        self._set_status(self.STATE_IDLE if ok else self.STATE_RECORDING)
        return EmptyResponse()

    def _handle_start_replay(self, _req):
        if not self._load_path():
            return EmptyResponse()
        self._begin_replay()
        return EmptyResponse()

    def _begin_replay(self):
        with self._lock:
            if self._state == self.STATE_RECORDING:
                rospy.logwarn("Stop recording first.")
                return
        if not self._set_origin("Replay"):
            return
        self._replay_index = 0
        cx, cy, _ = self._current_pose()
        rospy.loginfo(
            "Replay from path start (index 0/%d). Robot local pose=(%.3f, %.3f).",
            len(self._path_points), cx, cy,
        )
        self._publish_path_msg(self._path_points)
        self._set_status(self.STATE_REPLAYING)

    def _handle_stop(self, _req):
        self._publish_stop()
        self._set_status(self.STATE_IDLE)
        return EmptyResponse()

    def _publish_stop(self):
        self._cmd_pub.publish(Twist())

    def _control_loop(self, _evt):
        with self._lock:
            state = self._state
        if state != self.STATE_REPLAYING or not self._path_points or not self._odom_ready:
            return

        cx, cy, cyaw = self._current_pose()
        n = len(self._path_points)
        target_i = min(self._replay_index, n - 1)
        target = self._path_points[target_i]
        tx, ty = target["x"], target["y"]
        dist = dist_xy(cx, cy, tx, ty)
        is_last = target_i >= n - 1

        if is_last:
            if (
                dist < self.goal_tol_xy
                and abs(normalize_yaw(cyaw - target["yaw"])) < self.goal_tol_yaw
            ):
                self._publish_stop()
                if self.loop_path:
                    self._replay_index = 0
                    rospy.loginfo("Path loop: restarting replay from index 0.")
                    return
                self._set_status(self.STATE_DONE)
                rospy.loginfo("Replay finished.")
                # 任务完成信号（任务 2）：回放结束后主动退出进程。
                # task_manager 以“进程正常退出（退出码 0）”作为任务 2 的完成判据。
                # 退出前上面已 _publish_stop() 发过零速，车不会继续走。
                rospy.signal_shutdown("replay finished")
                return
        elif dist < self.waypoint_tol_xy:
            self._replay_index += 1
            rospy.loginfo(
                "Reached waypoint %d/%d, tracking next point.",
                target_i, n - 1,
            )
            target = self._path_points[self._replay_index]
            tx, ty = target["x"], target["y"]
            dist = dist_xy(cx, cy, tx, ty)

        dx, dy = tx - cx, ty - cy
        yaw_err = normalize_yaw(math.atan2(dy, dx) - cyaw)

        cmd = Twist()
        speed_scale = min(1.0, dist / max(self.waypoint_tol_xy, 0.1))
        cmd.linear.x = min(self.max_speed, self.replay_speed * max(0.25, speed_scale))
        cmd.angular.z = max(-self.max_angular, min(self.max_angular, 2.0 * yaw_err))
        self._cmd_pub.publish(cmd)


if __name__ == "__main__":
    try:
        ImuPathNav()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass

