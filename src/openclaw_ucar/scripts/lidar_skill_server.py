#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
LiDAR Skill Server for OpenClaw Integration.

Subscribes to /lidar/scan and provides ROS services for:
  - Obstacle detection (per-direction)
  - Full environment scan (all 4 directions)

All services use std_srvs/Trigger (no custom messages needed).
Directions: front (0 deg), left (90 deg), back (180 deg), right (-90 deg).
Each sector covers 90 degrees.
"""

from __future__ import print_function

import json
import math
import rospy
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger, TriggerResponse


class LidarSkillServer(object):
    """Provides obstacle detection and environment scanning via ROS services."""

    # Sector definitions: (center_angle_deg, half_width_deg)
    SECTORS = {
        "front": (0.0, 45.0),
        "left":  (90.0, 45.0),
        "back":  (180.0, 45.0),
        "right": (-90.0, 45.0),
    }

    def __init__(self):
        self._latest_scan = None
        self._scan_stamp = None

        scan_topic = rospy.get_param("~scan_topic", "/lidar/scan")
        self._default_threshold = rospy.get_param("~obstacle_threshold", 0.30)

        # Subscribe to laser scan
        rospy.Subscriber(scan_topic, LaserScan, self._scan_cb, queue_size=1)

        # Per-direction obstacle check services
        rospy.Service("~check_front", Trigger, self._check_front)
        rospy.Service("~check_left",  Trigger, self._check_left)
        rospy.Service("~check_back",  Trigger, self._check_back)
        rospy.Service("~check_right", Trigger, self._check_right)

        # Full environment scan service
        rospy.Service("~scan_environment", Trigger, self._scan_environment)

        rospy.loginfo("LidarSkillServer ready. Listening on %s", scan_topic)

    # ------------------------------------------------------------------
    # LaserScan callback
    # ------------------------------------------------------------------
    def _scan_cb(self, msg):
        self._latest_scan = msg
        self._scan_stamp = rospy.Time.now()

    # ------------------------------------------------------------------
    # Core processing: extract min distance for a sector
    # ------------------------------------------------------------------
    def _get_sector_min_distance(self, scan, center_deg, half_width_deg, threshold_m=0.30, min_points_required=5):
        """Return (min_distance, count) for a sector defined by center +/- half_width.
        Filters out ghost points by requiring at least `min_points_required` points within the given `threshold_m` distance.
        """
        angle_min = scan.angle_min
        angle_inc = scan.angle_increment
        num_ranges = len(scan.ranges)

        center_rad = math.radians(center_deg)
        half_rad = math.radians(half_width_deg)
        lo = center_rad - half_rad
        hi = center_rad + half_rad

        min_dist = [float("inf")]
        valid_count = [0]
        points_in_threshold = []  # Keep track of points within the alert zone

        for i in range(num_ranges):
            angle = angle_min + i * angle_inc
            # Normalise angle to [-pi, pi]
            angle = math.atan2(math.sin(angle), math.cos(angle))

            # Helper function to process a valid range
            def _process_range(r):
                if scan.range_min <= r <= scan.range_max:
                    valid_count[0] += 1
                    if r <= threshold_m:
                       points_in_threshold.append(r)
                    elif r < min_dist[0]:
                       # Only update global min for points outside threshold if we don't have enough threshold points yet.
                       # If we have a massive room, min_dist will be the closest wall.
                       min_dist[0] = r

            if lo <= angle <= hi:
                _process_range(scan.ranges[i])

            # Handle wrap-around for the "back" sector (-180 to +180 boundary)
            if lo < -math.pi:
                wrapped_lo = lo + 2 * math.pi
                if wrapped_lo <= angle or angle <= hi:
                    _process_range(scan.ranges[i])
            if hi > math.pi:
                wrapped_hi = hi - 2 * math.pi
                if angle <= wrapped_hi or angle >= lo:
                    _process_range(scan.ranges[i])

        # Apply noise filtering logic
        if len(points_in_threshold) > min_points_required:
            # We found enough points inside the danger zone! The true danger is the closest of them.
            min_dist[0] = min(points_in_threshold)
        else:
            # Ghost points! Ignore the few points inside the threshold. 
            # min_dist remains whatever the closest VALID point outside the threshold was.
            if min_dist[0] == float("inf"):
                 min_dist[0] = -1.0  # No valid data at all (or everything was filtered out as noise)

        return min_dist[0], valid_count[0]

    def _check_scan_available(self):
        """Return True if scan data is available and fresh."""
        if self._latest_scan is None:
            return False
        age = (rospy.Time.now() - self._scan_stamp).to_sec()
        if age > 2.0:
            return False
        return True

    # ------------------------------------------------------------------
    # Service handlers: obstacle detection (per-direction)
    # ------------------------------------------------------------------
    def _make_obstacle_response(self, direction):
        resp = TriggerResponse()
        if not self._check_scan_available():
            resp.success = False
            resp.message = json.dumps({
                "error": "No lidar data available or data is stale."
            })
            return resp

        center, half_w = self.SECTORS[direction]
        min_dist, count = self._get_sector_min_distance(
            self._latest_scan, center, half_w, threshold_m=self._default_threshold, min_points_required=5
        )

        has_obstacle = (0 < min_dist <= self._default_threshold)
        result = {
            "direction": direction,
            "min_distance_m": round(min_dist, 3) if min_dist > 0 else None,
            "has_obstacle": has_obstacle,
            "threshold_m": self._default_threshold,
            "valid_points": count,
        }
        resp.success = True
        resp.message = json.dumps(result)
        return resp

    def _check_front(self, req):
        return self._make_obstacle_response("front")

    def _check_left(self, req):
        return self._make_obstacle_response("left")

    def _check_back(self, req):
        return self._make_obstacle_response("back")

    def _check_right(self, req):
        return self._make_obstacle_response("right")

    # ------------------------------------------------------------------
    # Service handler: full environment scan
    # ------------------------------------------------------------------
    def _scan_environment(self, req):
        resp = TriggerResponse()
        if not self._check_scan_available():
            resp.success = False
            resp.message = json.dumps({
                "error": "No lidar data available or data is stale."
            })
            return resp

        sectors = {}
        for direction, (center, half_w) in self.SECTORS.items():
            min_dist, count = self._get_sector_min_distance(
                self._latest_scan, center, half_w, threshold_m=self._default_threshold, min_points_required=5
            )
            sectors[direction] = {
                "min_distance_m": round(min_dist, 3) if min_dist > 0 else None,
                "has_obstacle": (0 < min_dist <= self._default_threshold),
                "valid_points": count,
            }

        result = {
            "sectors": sectors,
            "threshold_m": self._default_threshold,
            "summary": self._build_summary(sectors),
        }
        resp.success = True
        resp.message = json.dumps(result)
        return resp

    @staticmethod
    def _build_summary(sectors):
        """Build a human-readable summary string."""
        parts = []
        direction_cn = {
            "front": "前方",
            "left": "左侧",
            "back": "后方",
            "right": "右侧",
        }
        for d in ["front", "left", "back", "right"]:
            info = sectors[d]
            dist = info["min_distance_m"]
            if dist is None or dist < 0:
                parts.append("{}: 无数据".format(direction_cn[d]))
            else:
                status = " [有障碍物!]" if info["has_obstacle"] else ""
                parts.append("{}: {:.2f}m{}".format(direction_cn[d], dist, status))
        return ", ".join(parts)


def main():
    rospy.init_node("lidar_skill_server")
    LidarSkillServer()
    rospy.spin()


if __name__ == "__main__":
    main()
