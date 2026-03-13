#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Monitor move_base goal statuses and run an infinite recovery loop:
rotate in place, clear costmaps, rotate again, until move_base stops
reporting ABORTED (no valid path).
"""

from __future__ import print_function

import rospy
from actionlib_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import Twist
from std_msgs.msg import Empty
from std_srvs.srv import Empty as EmptySrv
from rospy.service import ServiceException


class AutoClearCostmap(object):
    def __init__(self):
        status_topic = rospy.get_param("~status_topic", "/move_base/status")
        clear_topic = rospy.get_param("~clear_topic", "/move_base/clear_costmaps")
        self.abort_threshold = rospy.get_param("~abort_threshold", 1)
        self.cooldown = rospy.get_param("~cooldown", 2.0)
        self.spin_vel = rospy.get_param("~spin_vel", 0.5)          # rad/s
        self.spin_time = rospy.get_param("~spin_time", 2.0)        # seconds

        self._last_status_id = None
        self._last_goal_status = None
        self._consecutive_aborts = 0

        self._clear_pub = rospy.Publisher(clear_topic, Empty, queue_size=1, latch=False)
        self._cmd_vel_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        self._clear_srv = rospy.ServiceProxy(clear_topic, EmptySrv)

        rospy.Subscriber(status_topic, GoalStatusArray, self._status_cb, queue_size=1)
        rospy.loginfo("auto_clear_costmap: monitoring %s, clearing via %s",
                      status_topic, clear_topic)

    def _status_cb(self, msg):
        if not msg.status_list:
            return

        latest = msg.status_list[-1]
        self._last_goal_status = latest.status

        status_id = (latest.goal_id.stamp.to_sec(), latest.status)
        if status_id == self._last_status_id:
            return
        self._last_status_id = status_id

        if self._is_planner_abort(latest):
            self._consecutive_aborts += 1
            rospy.logwarn("auto_clear_costmap: planner abort %d (status text: %s)",
                          self._consecutive_aborts, latest.text)
            self._maybe_recover()
        else:
            self._consecutive_aborts = 0

    def _is_planner_abort(self, status):
        if status.status == GoalStatus.ABORTED:
            text = (status.text or "").lower()
            abort_keys = ["no path", "failed to get a plan", "failed to find a valid plan"]
            if any(key in text for key in abort_keys):
                return True
        return False

    def _should_keep_recovering(self):
        return self._last_goal_status == GoalStatus.ABORTED

    def _spin_once(self):
        twist = Twist()
        twist.angular.z = self.spin_vel
        end_time = rospy.Time.now() + rospy.Duration(self.spin_time)
        rate = rospy.Rate(10)
        while rospy.Time.now() < end_time and not rospy.is_shutdown():
            self._cmd_vel_pub.publish(twist)
            rate.sleep()
        self._cmd_vel_pub.publish(Twist())

    def _clear_costmaps(self):
        try:
            self._clear_srv()
        except ServiceException:
            self._clear_pub.publish(Empty())

    def _maybe_recover(self):
        if self._consecutive_aborts < self.abort_threshold:
            return

        rospy.logwarn("auto_clear_costmap: entering custom rotate-clear loop")
        while self._should_keep_recovering() and not rospy.is_shutdown():
            rospy.logwarn("auto_clear_costmap: spinning before clear")
            self._spin_once()

            rospy.logwarn("auto_clear_costmap: clearing costmaps")
            self._clear_costmaps()

            rospy.logwarn("auto_clear_costmap: spinning after clear")
            self._spin_once()

            rospy.sleep(self.cooldown)

        self._consecutive_aborts = 0


def main():
    rospy.init_node("auto_clear_costmap")
    AutoClearCostmap()
    rospy.spin()


if __name__ == "__main__":
    main()
