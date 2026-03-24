#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Safe Move Server for OpenClaw Integration.

Combines movement control with real-time LiDAR-based obstacle detection.
Instead of letting the LLM issue separate "move" and "check obstacle" commands,
this node runs the closed loop entirely on the robot side:

    move → check lidar → obstacle? → stop : continue

Services (all std_srvs/Trigger, response message is JSON):
  ~safe_move_forward   - Move forward  until obstacle in front  or timeout
  ~safe_move_backward  - Move backward until obstacle behind    or timeout
  ~safe_move_left      - Strafe left   until obstacle on left   or timeout
  ~safe_move_right     - Strafe right  until obstacle on right  or timeout

Parameters (ROS private):
  ~scan_topic          (str,   default "/lidar/scan")
  ~base_frame          (str,   default "base_link")
  ~laser_frame         (str,   default "laser")
  ~obstacle_threshold  (float, default 0.45)   metres
  ~linear_speed        (float, default 0.25)   m/s
  ~max_duration        (float, default 10.0)   seconds
  ~check_rate          (float, default 10.0)   Hz
  ~min_noise_points    (int,   default 2)
"""

from __future__ import print_function

import json
import math
import threading
import rospy
import tf
import laser_geometry.laser_geometry as lg
import sensor_msgs.point_cloud2 as pc2
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_srvs.srv import Trigger, TriggerResponse


class SafeMoveServer(object):
    """Move the robot while monitoring LiDAR for obstacles in real time."""

    # Direction → velocity mapping  (linear_x, linear_y)
    _DIR_VEL = {
        "forward":  ( 1.0,  0.0),
        "backward": (-1.0,  0.0),
        "left":     ( 0.0,  1.0),
        "right":    ( 0.0, -1.0),
    }

    def __init__(self):
        # ---------- Parameters ----------
        scan_topic              = rospy.get_param("~scan_topic",         "/lidar/scan")
        self._base_frame        = rospy.get_param("~base_frame",         "base_link")
        self._laser_frame       = rospy.get_param("~laser_frame",        "laser")
        self._obstacle_threshold = rospy.get_param("~obstacle_threshold", 0.45)
        self._linear_speed      = rospy.get_param("~linear_speed",       0.25)
        self._max_duration      = rospy.get_param("~max_duration",       10.0)
        self._check_rate        = rospy.get_param("~check_rate",         10.0)
        self._min_noise_pts     = rospy.get_param("~min_noise_points",   2)

        # ---------- TF ----------
        self._projector   = lg.LaserProjection()
        self._tf_listener = tf.TransformListener()

        # ---------- Shared lidar state ----------
        self._lock          = threading.Lock()
        self._latest_points = []          # list of (bx, by, dist) in base_link
        self._scan_stamp    = None

        # ---------- Publishers / Subscribers ----------
        self._cmd_vel_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        rospy.Subscriber(scan_topic, LaserScan, self._scan_cb, queue_size=1)

        # ---------- Services ----------
        rospy.Service("~safe_move_forward",  Trigger, self._srv_forward)
        rospy.Service("~safe_move_backward", Trigger, self._srv_backward)
        rospy.Service("~safe_move_left",     Trigger, self._srv_left)
        rospy.Service("~safe_move_right",    Trigger, self._srv_right)

        rospy.loginfo(
            "SafeMoveServer ready. speed=%.2f m/s | threshold=%.2f m | max_duration=%.1f s | rate=%.0f Hz",
            self._linear_speed, self._obstacle_threshold, self._max_duration, self._check_rate
        )

    # ==================================================================
    #  LaserScan callback  (runs in subscriber thread)
    # ==================================================================
    def _scan_cb(self, scan_msg):
        try:
            tf_time = rospy.Time(0)
            self._tf_listener.waitForTransform(
                self._base_frame, self._laser_frame,
                tf_time, rospy.Duration(1.0)
            )

            cloud_msg = self._projector.projectLaser(scan_msg)

            (trans, rot) = self._tf_listener.lookupTransform(
                self._base_frame, self._laser_frame, tf_time
            )
            cos_yaw, sin_yaw = self._quat_to_yaw_cossin(rot)
            tx, ty = trans[0], trans[1]

            points = []
            for p in pc2.read_points(cloud_msg, field_names=("x", "y", "z"), skip_nans=True):
                lx, ly = p[0], p[1]
                bx = cos_yaw * lx - sin_yaw * ly + tx
                by = sin_yaw * lx + cos_yaw * ly + ty
                dist = math.sqrt(bx * bx + by * by)
                points.append((bx, by, dist))

            with self._lock:
                self._latest_points = points
                self._scan_stamp    = rospy.Time.now()

        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException) as e:
            rospy.logwarn_throttle(5.0, "SafeMoveServer TF error: %s", str(e))

    # ==================================================================
    #  Geometry helpers  (identical to lidar_skill_server)
    # ==================================================================
    @staticmethod
    def _quat_to_yaw_cossin(q):
        x, y, z, w = q
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        return math.cos(yaw), math.sin(yaw)

    @staticmethod
    def _in_sector(bx, by, direction):
        if direction == "forward":
            return bx > 0 and abs(by) < bx
        elif direction == "backward":
            return bx < 0 and abs(by) < abs(bx)
        elif direction == "left":
            return by > 0 and abs(bx) < by
        elif direction == "right":
            return by < 0 and abs(bx) < abs(by)
        return False

    # ==================================================================
    #  Obstacle check for a given sector
    # ==================================================================
    def _has_obstacle(self, direction):
        """Return (has_obstacle, min_distance) for the given sector."""
        with self._lock:
            points = list(self._latest_points)
            stamp  = self._scan_stamp

        # Freshness check: if data is older than 2 seconds, treat as no data
        if stamp is None or (rospy.Time.now() - stamp).to_sec() > 2.0:
            return False, -1.0  # no data — allow movement (will re-check next tick)

        close_pts = []
        min_dist  = float("inf")

        for bx, by, dist in points:
            if self._in_sector(bx, by, direction):
                if dist <= self._obstacle_threshold:
                    close_pts.append(dist)
                elif dist < min_dist:
                    min_dist = dist

        # Noise filter: need more than min_noise_pts close points to count
        if len(close_pts) > self._min_noise_pts:
            return True, min(close_pts)

        if min_dist == float("inf"):
            return False, -1.0
        return False, min_dist

    # ==================================================================
    #  Core: move-with-avoidance loop
    # ==================================================================
    def _safe_move(self, direction):
        """Move in `direction` while checking lidar. Returns TriggerResponse."""
        resp = TriggerResponse()

        # Build the velocity command for this direction
        vel_sign_x, vel_sign_y = self._DIR_VEL[direction]
        move_cmd = Twist()
        move_cmd.linear.x = vel_sign_x * self._linear_speed
        move_cmd.linear.y = vel_sign_y * self._linear_speed

        stop_cmd = Twist()  # all zeros

        rate = rospy.Rate(self._check_rate)
        t_start = rospy.Time.now()
        stopped_reason = "max_duration_reached"
        obstacle_dist  = None

        while not rospy.is_shutdown():
            elapsed = (rospy.Time.now() - t_start).to_sec()

            # Timeout guard
            if elapsed >= self._max_duration:
                break

            # Check obstacle BEFORE publishing velocity
            has_obs, dist = self._has_obstacle(direction)
            if has_obs:
                stopped_reason = "obstacle_detected"
                obstacle_dist  = round(dist, 3)
                break

            # No obstacle — keep moving
            self._cmd_vel_pub.publish(move_cmd)

            try:
                rate.sleep()
            except rospy.ROSInterruptException:
                stopped_reason = "interrupted"
                break

        # Always send stop
        self._cmd_vel_pub.publish(stop_cmd)
        elapsed = round((rospy.Time.now() - t_start).to_sec(), 2)

        direction_cn = {
            "forward": "前方", "backward": "后方",
            "left": "左侧", "right": "右侧"
        }

        # Build human-readable summary
        if stopped_reason == "obstacle_detected":
            summary = "小车已安全停车！{}发现障碍物，距离 {:.2f} 米，已行驶约 {:.1f} 秒。".format(
                direction_cn[direction], obstacle_dist, elapsed
            )
        elif stopped_reason == "max_duration_reached":
            summary = "小车已到达最大移动时间 ({:.1f} 秒)，自动停止。未发现障碍物。".format(elapsed)
        else:
            summary = "小车移动被中断，已停车。"

        resp.success = True
        resp.message = json.dumps({
            "action":              "safe_move_" + direction,
            "success":             True,
            "stopped_reason":      stopped_reason,
            "obstacle_distance_m": obstacle_dist,
            "elapsed_time_s":      elapsed,
            "threshold_m":         self._obstacle_threshold,
            "summary":             summary,
        })
        return resp

    # ==================================================================
    #  Service handlers
    # ==================================================================
    def _srv_forward(self,  req): return self._safe_move("forward")
    def _srv_backward(self, req): return self._safe_move("backward")
    def _srv_left(self,     req): return self._safe_move("left")
    def _srv_right(self,    req): return self._safe_move("right")


def main():
    rospy.init_node("safe_move_server")
    SafeMoveServer()
    rospy.spin()


if __name__ == "__main__":
    main()
