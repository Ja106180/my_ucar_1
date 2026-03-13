#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Send a fixed sequence of waypoints to move_base and retry each one
until it succeeds.
"""
from __future__ import print_function

import rospy
import actionlib
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from geometry_msgs.msg import Pose, PoseStamped, Quaternion
from tf.transformations import quaternion_from_euler
from actionlib_msgs.msg import GoalStatus

WAYPOINTS = [
    {"name": "wp1", "x": -0.332590073535, "y":  1.47087310429,  "w": 0.999310386025},
    {"name": "wp2", "x": 1.83597071938, "y": 0.710410010854, "w": 0.997863284726},
    {"name": "wp3", "x":  3.00469984132,  "y":  0.179287751545, "w": 0.785831077898},
    {"name": "wp4", "x":  3.20875422955,  "y": -1.68422816838, "w": 0.750763743453},
    {"name": "wp5", "x": 2.6143302263, "y": -3.20814124764, "w": 0.754317950432},
    {"name": "final", "x": 1.98964670651,   "y": -4.82895389963, "w": 0.755531735919},
]

DEFAULT_FRAME = "map"


class WaypointNavigator(object):
    def __init__(self):
        self.frame_id = rospy.get_param("~frame_id", DEFAULT_FRAME)
        self.wait_after_goal = rospy.get_param("~wait_after_goal", 1.0)
        self.retry_delay = rospy.get_param("~retry_delay", 1.0)

        self.client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        rospy.loginfo("Waiting for move_base action server...")
        self.client.wait_for_server()
        rospy.loginfo("Connected to move_base")

    def run(self):
        for wp in WAYPOINTS:
            rospy.loginfo("Navigating to %s (%.3f, %.3f, w=%.3f)",
                          wp["name"], wp["x"], wp["y"], wp["w"])
            self._send_goal_until_success(wp)

        rospy.loginfo("All waypoints completed. Shutting down.")
        rospy.signal_shutdown("mission complete")

    def _send_goal_until_success(self, wp):
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = self.frame_id
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose = self._pose_from_wp(wp)

        while not rospy.is_shutdown():
            self.client.send_goal(goal)
            finished = self.client.wait_for_result()
            if not finished:
                rospy.logwarn("Goal wait interrupted; retrying %s", wp["name"])
                continue

            state = self.client.get_state()
            if state == GoalStatus.SUCCEEDED:
                rospy.loginfo("Reached %s", wp["name"])
                rospy.sleep(self.wait_after_goal)
                return
            else:
                rospy.logwarn("Goal %s failed with state %d (%s). Retrying...",
                              wp["name"], state, self.client.get_goal_status_text())
                rospy.sleep(self.retry_delay)

    @staticmethod
    def _pose_from_wp(wp):
        pose = Pose()
        pose.position.x = wp["x"]
        pose.position.y = wp["y"]
        pose.position.z = 0.0
        pose.orientation = WaypointNavigator._quat_from_w(wp["w"])
        return pose

    @staticmethod
    def _quat_from_w(w_value):
        # Ensure a valid quaternion (assuming planar motion)
        z_sq = max(0.0, 1.0 - w_value * w_value)
        quat = Quaternion()
        quat.x = 0.0
        quat.y = 0.0
        quat.z = z_sq ** 0.5
        quat.w = w_value
        return quat


def main():
    rospy.init_node("waypoint_navigator")
    navigator = WaypointNavigator()
    navigator.run()


if __name__ == "__main__":
    main()
