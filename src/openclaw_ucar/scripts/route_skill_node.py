#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import json
import math
import tf
from geometry_msgs.msg import Twist
from std_msgs.msg import String as StringMsg
from actionlib_msgs.msg import GoalID
from openclaw_ucar.srv import ExecuteGoal, ExecuteGoalResponse

def interpolate_path(waypoints, resolution=0.05):
    """Interpolate sparse waypoints into a dense path for Pure Pursuit tracking."""
    dense_path = []
    if not waypoints:
        return dense_path
    
    dense_path.append(waypoints[0])
    for i in range(1, len(waypoints)):
        p1 = waypoints[i-1]
        p2 = waypoints[i]
        dx = p2[0] - p1[0]
        dy = p2[1] - p1[1]
        dist = math.hypot(dx, dy)
        steps = max(1, int(dist / resolution))
        for j in range(1, steps + 1):
            x = p1[0] + dx * float(j) / steps
            y = p1[1] + dy * float(j) / steps
            dense_path.append((x, y))
    return dense_path

class RouteSkillNode:
    def __init__(self):
        rospy.init_node('route_skill_node')
        
        self.active_route_data = None
        self.is_cancelled = False
        
        # TF Listener to get real-time map->base_link pose
        self.tf_listener = tf.TransformListener()
        
        # Publisher for direct robot control (Pure Pursuit)
        self.cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        
        # Service to trigger route execution
        self.srv = rospy.Service('~execute_goal', ExecuteGoal, self.handle_execute_goal)
        
        # Subscribers
        self.route_sub = rospy.Subscriber('/openclaw/active_route', StringMsg, self.route_callback)
        self.cancel_sub = rospy.Subscriber('/move_base/cancel', GoalID, self.cancel_callback)
        
        # Pure Pursuit Parameters
        self.lookahead_dist = 0.5  # meters
        self.base_speed = 0.3      # m/s
        self.max_angular = 1.0     # rad/s
        
        rospy.loginfo("Route Skill Node Ready with Pure Pursuit (Smooth Tracking).")

    def route_callback(self, msg):
        try:
            self.active_route_data = json.loads(msg.data)
            rospy.loginfo("Route data synced.")
        except Exception as e:
            rospy.logerr("Failed to sync route data: %s", str(e))

    def cancel_callback(self, msg):
        self.is_cancelled = True
        rospy.loginfo("Route execution cancelled by user.")

    def get_robot_pose(self):
        try:
            # Wait briefly to ensure transform is available
            self.tf_listener.waitForTransform('/map', '/base_link', rospy.Time(0), rospy.Duration(0.5))
            (trans, rot) = self.tf_listener.lookupTransform('/map', '/base_link', rospy.Time(0))
            _, _, yaw = tf.transformations.euler_from_quaternion(rot)
            return trans[0], trans[1], yaw
        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException, tf.Exception) as e:
            rospy.logwarn_throttle(2.0, "TF Lookup failed: %s", str(e))
            return None, None, None

    def handle_execute_goal(self, req):
        goal_id = req.goal_name.lower().strip()
        if self.active_route_data is None:
            return ExecuteGoalResponse(success=False, message="No route loaded in memory.")

        target_goal = None
        for g in self.active_route_data.get('goals', []):
            if g.get('name', '').lower() == goal_id:
                target_goal = g
                break
        
        if not target_goal:
            return ExecuteGoalResponse(success=False, message="Goal '{}' not found.".format(goal_id))

        # Extract all waypoints including start (current pos) and end
        raw_waypoints = []
        rx, ry, ryaw = self.get_robot_pose()
        if rx is not None:
            raw_waypoints.append((rx, ry))
        else:
            return ExecuteGoalResponse(success=False, message="Cannot get robot pose. Is TF running?")
            
        for wp in target_goal.get('waypoints', []):
            raw_waypoints.append((wp['x'], wp['y']))
            
        final_pose = target_goal.get('pose')
        raw_waypoints.append((final_pose['x'], final_pose['y']))
        
        # Final orientation
        final_qx = final_pose.get('qx', 0)
        final_qy = final_pose.get('qy', 0)
        final_qz = final_pose.get('qz', 0)
        final_qw = final_pose.get('qw', 1)
        _, _, final_yaw = tf.transformations.euler_from_quaternion([final_qx, final_qy, final_qz, final_qw])

        # Interpolate to create a smooth, dense path for Pure Pursuit
        dense_path = interpolate_path(raw_waypoints, resolution=0.05)
        
        if len(dense_path) < 2:
            return ExecuteGoalResponse(success=False, message="Path too short.")

        rospy.loginfo("Starting Pure Pursuit tracking to goal %s", goal_id.upper())
        
        rate = rospy.Rate(20) # 20 Hz control loop
        path_index = 0
        self.is_cancelled = False
        
        while not rospy.is_shutdown() and not self.is_cancelled:
            rx, ry, ryaw = self.get_robot_pose()
            if rx is None:
                self.cmd_pub.publish(Twist())
                rate.sleep()
                continue
                
            # Check distance to final goal
            dist_to_goal = math.hypot(final_pose['x'] - rx, final_pose['y'] - ry)
            
            # 1. If very close to final goal, stop tracking and rotate to align
            if dist_to_goal < 0.15:
                # Rotate to align with final_yaw
                yaw_err = final_yaw - ryaw
                # Normalize yaw error to [-pi, pi]
                while yaw_err > math.pi: yaw_err -= 2.0 * math.pi
                while yaw_err < -math.pi: yaw_err += 2.0 * math.pi
                
                if abs(yaw_err) < 0.1: # Aligned!
                    self.cmd_pub.publish(Twist())
                    rospy.loginfo("Arrived and aligned at final goal %s", goal_id.upper())
                    return ExecuteGoalResponse(success=True, message="Success: Arrived at " + goal_id.upper())
                else:
                    # Spin in place
                    cmd = Twist()
                    angular_vel = 1.0 * yaw_err
                    # Provide a minimum rotation speed so it doesn't stall
                    if angular_vel > 0 and angular_vel < 0.15: angular_vel = 0.15
                    if angular_vel < 0 and angular_vel > -0.15: angular_vel = -0.15
                    cmd.angular.z = max(-self.max_angular, min(self.max_angular, angular_vel))
                    self.cmd_pub.publish(cmd)
                    rate.sleep()
                    continue

            # 2. Pure Pursuit Logic
            # Find the lookahead point
            lookahead_pt = None
            
            # Start searching from the current path_index
            for i in range(path_index, len(dense_path)):
                pt = dense_path[i]
                d = math.hypot(pt[0] - rx, pt[1] - ry)
                if d >= self.lookahead_dist:
                    lookahead_pt = pt
                    path_index = i # Update index so we don't search backwards
                    break
            
            # If no point is further than lookahead distance, use the final goal
            if lookahead_pt is None:
                lookahead_pt = dense_path[-1]
                path_index = len(dense_path) - 1

            # Calculate curvature and steering
            alpha = math.atan2(lookahead_pt[1] - ry, lookahead_pt[0] - rx) - ryaw
            # Normalize alpha
            while alpha > math.pi: alpha -= 2.0 * math.pi
            while alpha < -math.pi: alpha += 2.0 * math.pi

            # Pure pursuit curvature formula
            L = math.hypot(lookahead_pt[0] - rx, lookahead_pt[1] - ry)
            if L < 0.01:
                L = 0.01
                
            curvature = 2.0 * math.sin(alpha) / L
            
            # Dynamic speed adjustment
            speed = self.base_speed
            if abs(alpha) > 0.5: # sharp turn ahead
                speed = speed * 0.5
            
            if dist_to_goal < 0.5: # slow down near end
                speed = max(0.1, speed * (dist_to_goal / 0.5))

            cmd = Twist()
            # If heading is wildly off (e.g. starting off facing backwards), spin in place first
            if abs(alpha) > math.pi / 2:
                cmd.linear.x = 0.0
                cmd.angular.z = max(-self.max_angular, min(self.max_angular, 1.5 * alpha))
            else:
                cmd.linear.x = speed
                cmd.angular.z = speed * curvature
                # Clamp angular
                cmd.angular.z = max(-self.max_angular, min(self.max_angular, cmd.angular.z))
                
            self.cmd_pub.publish(cmd)
            rate.sleep()
            
        # Ensure robot stops if cancelled
        self.cmd_pub.publish(Twist())
        return ExecuteGoalResponse(success=False, message="Navigation Cancelled or Aborted")

if __name__ == '__main__':
    try:
        node = RouteSkillNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
