#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Move Skill Server for OpenClaw Integration.

Wraps the base_driver's /time_move service with a simple
Trigger-style service that OpenClaw can call via rosbridge.

Services exposed (all use std_srvs/Trigger, response message is JSON):
  ~move_forward   - Move forward at set speed for set duration
  ~move_backward  - Move backward
  ~turn_left      - Turn left (in place)
  ~turn_right     - Turn right (in place)
  ~stop           - Emergency stop

Parameters (ROS private, set via launch or rosparam):
  ~linear_speed   (float, default 0.25) m/s
  ~angular_speed  (float, default 0.5)  rad/s
  ~move_duration  (float, default 1.0)  seconds

OpenClaw calls these services via ros_cli.py call_service command.
All timed movement happens entirely on the robot side — no network heartbeat required.
"""

from __future__ import print_function

import json
import rospy
from std_srvs.srv import Trigger, TriggerResponse
from ucar_controller.srv import MoveBy, MoveByRequest
from geometry_msgs.msg import Twist


class MoveSkillServer(object):
    """Provides simple timed movement services backed by base_driver's /time_move."""

    def __init__(self):
        self._linear_speed  = rospy.get_param("~linear_speed",  0.25)   # m/s
        self._angular_speed = rospy.get_param("~angular_speed", 0.5)    # rad/s
        self._duration      = rospy.get_param("~move_duration", 1.0)    # seconds

        # Wait for the underlying service to be available
        rospy.loginfo("MoveSkillServer: Waiting for /time_move service...")
        try:
            rospy.wait_for_service("/time_move", timeout=10.0)
            self._time_move = rospy.ServiceProxy("/time_move", MoveBy)
            rospy.loginfo("MoveSkillServer: /time_move service found.")
        except rospy.ROSException:
            rospy.logwarn("MoveSkillServer: /time_move service not found. Emergency stop will still work via /cmd_vel.")
            self._time_move = None

        # Emergency stop publisher (used by ~stop, bypasses time_move)
        self._cmd_vel_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)

        # Register skill services
        rospy.Service("~move_forward",  Trigger, self._move_forward)
        rospy.Service("~move_backward", Trigger, self._move_backward)
        rospy.Service("~turn_left",     Trigger, self._turn_left)
        rospy.Service("~turn_right",    Trigger, self._turn_right)
        rospy.Service("~strafe_left",   Trigger, self._strafe_left)
        rospy.Service("~strafe_right",  Trigger, self._strafe_right)
        # Diagonal movements (mecanum exclusive)
        rospy.Service("~move_forward_left",   Trigger, self._move_forward_left)
        rospy.Service("~move_forward_right",  Trigger, self._move_forward_right)
        rospy.Service("~move_backward_left",  Trigger, self._move_backward_left)
        rospy.Service("~move_backward_right", Trigger, self._move_backward_right)
        rospy.Service("~stop",          Trigger, self._stop)

        rospy.loginfo(
            "MoveSkillServer ready. speed=%.2fm/s angular=%.2frad/s duration=%.1fs",
            self._linear_speed, self._angular_speed, self._duration
        )

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------
    def _call_time_move(self, linear_x=0.0, linear_y=0.0, angular_z=0.0, duration=None):
        """Call the /time_move service with the given velocity for the given duration."""
        if self._time_move is None:
            return False, "/time_move service not available"
        if duration is None:
            duration = self._duration

        req = MoveByRequest()
        req.time = duration
        req.vel.linear.x  = linear_x
        req.vel.linear.y  = linear_y
        req.vel.angular.z = angular_z

        try:
            resp = self._time_move(req)
            return resp.success, resp.message
        except rospy.ServiceException as e:
            return False, str(e)

    def _make_response(self, action, success, detail):
        resp = TriggerResponse()
        resp.success = success
        resp.message = json.dumps({
            "action": action,
            "success": success,
            "detail": detail,
            "speed": self._linear_speed,
            "duration": self._duration,
        })
        return resp

    # ------------------------------------------------------------------
    # Service handlers
    # ------------------------------------------------------------------
    def _move_forward(self, req):
        ok, msg = self._call_time_move(linear_x=self._linear_speed)
        return self._make_response("move_forward", ok, msg)

    def _move_backward(self, req):
        ok, msg = self._call_time_move(linear_x=-self._linear_speed)
        return self._make_response("move_backward", ok, msg)

    def _turn_left(self, req):
        ok, msg = self._call_time_move(angular_z=self._angular_speed)
        return self._make_response("turn_left", ok, msg)

    def _turn_right(self, req):
        ok, msg = self._call_time_move(angular_z=-self._angular_speed)
        return self._make_response("turn_right", ok, msg)

    def _strafe_left(self, req):
        """Mecanum wheel exclusive: slide sideways to the left (linear.y positive)."""
        ok, msg = self._call_time_move(linear_y=self._linear_speed)
        return self._make_response("strafe_left", ok, msg)

    def _strafe_right(self, req):
        """Mecanum wheel exclusive: slide sideways to the right (linear.y negative)."""
        ok, msg = self._call_time_move(linear_y=-self._linear_speed)
        return self._make_response("strafe_right", ok, msg)

    def _move_forward_left(self, req):
        """Mecanum: diagonal forward-left (linear.x + linear.y both positive)."""
        spd = self._linear_speed * 0.7  # scale so diagonal speed feels natural
        ok, msg = self._call_time_move(linear_x=spd, linear_y=spd)
        return self._make_response("move_forward_left", ok, msg)

    def _move_forward_right(self, req):
        """Mecanum: diagonal forward-right (linear.x positive, linear.y negative)."""
        spd = self._linear_speed * 0.7
        ok, msg = self._call_time_move(linear_x=spd, linear_y=-spd)
        return self._make_response("move_forward_right", ok, msg)

    def _move_backward_left(self, req):
        """Mecanum: diagonal backward-left (linear.x negative, linear.y positive)."""
        spd = self._linear_speed * 0.7
        ok, msg = self._call_time_move(linear_x=-spd, linear_y=spd)
        return self._make_response("move_backward_left", ok, msg)

    def _move_backward_right(self, req):
        """Mecanum: diagonal backward-right (linear.x and linear.y both negative)."""
        spd = self._linear_speed * 0.7
        ok, msg = self._call_time_move(linear_x=-spd, linear_y=-spd)
        return self._make_response("move_backward_right", ok, msg)

    def _stop(self, req):
        """Immediately publish zero velocity — bypasses time_move."""
        stop_msg = Twist()
        self._cmd_vel_pub.publish(stop_msg)
        return self._make_response("stop", True, "Emergency stop sent.")


def main():
    rospy.init_node("move_skill_server")
    MoveSkillServer()
    rospy.spin()


if __name__ == "__main__":
    main()
