#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
LiDAR Skill Server for OpenClaw Integration (TF-based).

Instead of using raw laser angles to determine direction, this version:
1. Projects the LaserScan into a point cloud (laser frame)
2. Uses the TF tree to transform all points into the base_link frame
3. Uses X/Y coordinates in base_link to determine direction:
   - front:  X > 0, |Y| < X   (the 90-degree cone ahead)
   - back:   X < 0, |Y| < |X| (the 90-degree cone behind)
   - left:   Y > 0, |X| < Y   (the 90-degree cone to the left)
   - right:  Y < 0, |X| < |Y| (the 90-degree cone to the right)

This matches exactly how move_base costmap determines obstacle directions,
and automatically compensates for any LiDAR mounting angle/offset.

Services (all std_srvs/Trigger, response message is JSON):
  ~check_front       - Is there an obstacle ahead?
  ~check_left        - Is there an obstacle to the left?
  ~check_back        - Is there an obstacle behind?
  ~check_right       - Is there an obstacle to the right?
  ~scan_environment  - Full 4-direction scan summary
"""

from __future__ import print_function

import json
import math
import rospy
import tf
import laser_geometry.laser_geometry as lg
import sensor_msgs.point_cloud2 as pc2
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger, TriggerResponse


class LidarSkillServer(object):
    """Provides obstacle detection using TF-transformed points in base_link frame."""

    def __init__(self):
        # Parameters
        scan_topic            = rospy.get_param("~scan_topic",         "/lidar/scan")
        self._default_threshold = rospy.get_param("~obstacle_threshold",   0.45)  # metres
        self._base_frame      = rospy.get_param("~base_frame",         "base_link")
        self._laser_frame     = rospy.get_param("~laser_frame",        "laser")
        self._min_pts         = rospy.get_param("~min_noise_points",   2)   # lowered: LiDAR min range is 8cm so few points register close-up

        # TF tools
        self._projector   = lg.LaserProjection()
        self._tf_listener = tf.TransformListener()

        # Latest transformed points: list of (bx, by, dist)
        self._latest_points = []
        self._scan_stamp    = None

        # Subscribe to laser scan
        rospy.Subscriber(scan_topic, LaserScan, self._scan_cb, queue_size=1)

        # Services
        rospy.Service("~check_front",      Trigger, self._check_front)
        rospy.Service("~check_left",       Trigger, self._check_left)
        rospy.Service("~check_back",       Trigger, self._check_back)
        rospy.Service("~check_right",      Trigger, self._check_right)
        rospy.Service("~scan_environment", Trigger, self._scan_environment)

        rospy.loginfo(
            "LidarSkillServer ready (TF mode). Listening on %s | base_frame=%s | laser_frame=%s",
            scan_topic, self._base_frame, self._laser_frame
        )

    # ------------------------------------------------------------------
    # LaserScan callback: project + transform into base_link frame
    # ------------------------------------------------------------------
    def _scan_cb(self, scan_msg):
        try:
            # Use rospy.Time(0) = "latest available transform"
            # base_link->laser is STATIC, so this is always correct and avoids
            # the startup race condition where the first laser frame arrives before
            # the static_transform_publisher has populated the TF buffer.
            tf_time = rospy.Time(0)
            self._tf_listener.waitForTransform(
                self._base_frame, self._laser_frame,
                tf_time, rospy.Duration(1.0)
            )

            # Project laser scan to PointCloud2 (still in laser frame)
            cloud_msg = self._projector.projectLaser(scan_msg)

            # Look up the static transform from laser → base_link
            (trans, rot) = self._tf_listener.lookupTransform(
                self._base_frame, self._laser_frame, tf_time
            )

            # Extract yaw from quaternion (we only care about 2D: x, y)
            cos_yaw, sin_yaw = self._quat_to_yaw_cossin(rot)
            tx, ty = trans[0], trans[1]

            # Transform every point and store as (bx, by, 2D_distance)
            points = []
            for p in pc2.read_points(cloud_msg, field_names=("x", "y", "z"), skip_nans=True):
                lx, ly = p[0], p[1]
                bx = cos_yaw * lx - sin_yaw * ly + tx
                by = sin_yaw * lx + cos_yaw * ly + ty
                dist = math.sqrt(bx * bx + by * by)
                points.append((bx, by, dist))

            self._latest_points = points
            self._scan_stamp    = rospy.Time.now()

        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException) as e:
            rospy.logwarn_throttle(5.0, "LidarSkillServer TF error: %s", str(e))

    # ------------------------------------------------------------------
    # Helper: extract yaw cos/sin from quaternion
    # ------------------------------------------------------------------
    @staticmethod
    def _quat_to_yaw_cossin(q):
        x, y, z, w = q
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        return math.cos(yaw), math.sin(yaw)

    # ------------------------------------------------------------------
    # Sector membership test (base_link frame, 4 × 90° quadrants)
    # ------------------------------------------------------------------
    @staticmethod
    def _in_sector(bx, by, direction):
        if direction == "front":
            return bx > 0 and abs(by) < bx
        elif direction == "back":
            return bx < 0 and abs(by) < abs(bx)
        elif direction == "left":
            return by > 0 and abs(bx) < by
        elif direction == "right":
            return by < 0 and abs(bx) < abs(by)
        return False

    # ------------------------------------------------------------------
    # Core analysis: min-distance + noise filter for one sector
    # ------------------------------------------------------------------
    def _get_sector_info(self, direction, threshold_m, min_pts):
        """Return (min_dist, valid_count) for a sector in base_link frame."""
        min_dist        = float("inf")
        valid_count     = 0
        threshold_pts   = []

        for bx, by, dist in self._latest_points:
            if self._in_sector(bx, by, direction):
                valid_count += 1
                if dist <= threshold_m:
                    threshold_pts.append(dist)
                elif dist < min_dist:
                    min_dist = dist

        # Noise filter: require more than min_pts inside danger zone
        if len(threshold_pts) > min_pts:
            min_dist = min(threshold_pts)
        else:
            # Too few close points → treat as noise; keep closest outside zone
            if min_dist == float("inf"):
                min_dist = -1.0  # no data at all for this sector

        return min_dist, valid_count

    # ------------------------------------------------------------------
    # Data freshness check
    # ------------------------------------------------------------------
    def _check_scan_available(self):
        if not self._latest_points or self._scan_stamp is None:
            return False
        return (rospy.Time.now() - self._scan_stamp).to_sec() <= 2.0

    # ------------------------------------------------------------------
    # Service response builder
    # ------------------------------------------------------------------
    def _make_obstacle_response(self, direction):
        resp = TriggerResponse()
        if not self._check_scan_available():
            resp.success = False
            resp.message = json.dumps(
                {"error": "No lidar data or TF not ready. Is the LiDAR running?"}
            )
            return resp

        min_dist, count = self._get_sector_info(
            direction, self._default_threshold, self._min_pts
        )
        has_obstacle = (0 < min_dist <= self._default_threshold)
        resp.success = True
        resp.message = json.dumps({
            "direction":      direction,
            "min_distance_m": round(min_dist, 3) if min_dist > 0 else None,
            "has_obstacle":   has_obstacle,
            "threshold_m":    self._default_threshold,
            "valid_points":   count,
        })
        return resp

    # ------------------------------------------------------------------
    # Per-direction service handlers
    # ------------------------------------------------------------------
    def _check_front(self, req): return self._make_obstacle_response("front")
    def _check_left(self,  req): return self._make_obstacle_response("left")
    def _check_back(self,  req): return self._make_obstacle_response("back")
    def _check_right(self, req): return self._make_obstacle_response("right")

    # ------------------------------------------------------------------
    # Full environment scan
    # ------------------------------------------------------------------
    def _scan_environment(self, req):
        resp = TriggerResponse()
        if not self._check_scan_available():
            resp.success = False
            resp.message = json.dumps(
                {"error": "No lidar data or TF not ready."}
            )
            return resp

        direction_cn = {"front": "前方", "left": "左侧", "back": "后方", "right": "右侧"}
        sectors = {}
        parts   = []

        for d in ["front", "left", "back", "right"]:
            min_dist, count = self._get_sector_info(
                d, self._default_threshold, self._min_pts
            )
            has_obs = (0 < min_dist <= self._default_threshold)
            sectors[d] = {
                "min_distance_m": round(min_dist, 3) if min_dist > 0 else None,
                "has_obstacle":   has_obs,
                "valid_points":   count,
            }
            dist = sectors[d]["min_distance_m"]
            if dist is None or dist < 0:
                parts.append("{}: 无数据".format(direction_cn[d]))
            else:
                tag = " [有障碍物!]" if has_obs else ""
                parts.append("{}: {:.2f}m{}".format(direction_cn[d], dist, tag))

        resp.success = True
        resp.message = json.dumps({
            "sectors":     sectors,
            "threshold_m": self._default_threshold,
            "summary":     ", ".join(parts),
        })
        return resp


def main():
    rospy.init_node("lidar_skill_server")
    LidarSkillServer()
    rospy.spin()


if __name__ == "__main__":
    main()
