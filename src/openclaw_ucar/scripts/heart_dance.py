#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import time
import signal
import sys
from geometry_msgs.msg import Twist

class HeartDance:
    def __init__(self):
        rospy.init_node('heart_dance', anonymous=True)
        self.cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        self.is_running = True
        
        # Register shutdown hook
        rospy.on_shutdown(self.stop_robot)
        
        # 520 Valentine ASCII Heart
        self.ascii_heart = """
      ♥♥         ♥♥
    ♥♥    ♥♥   ♥♥    ♥♥
  ♥♥        ♥♥        ♥♥
  ♥♥                  ♥♥
    ♥♥   520 我爱你   ♥♥
      ♥♥            ♥♥
        ♥♥        ♥♥
          ♥♥    ♥♥
            ♥♥
        """
        print(self.ascii_heart)
        print("❤ UCAR 小车正在为你的小玲表演 520 爱心之舞！ ❤")
        print("小车将以起始位置为顶点，在前方循环画出一个完美的爱心轨迹！")

    def stop_robot(self):
        self.is_running = False
        stop_cmd = Twist()
        # Publish multiple times to ensure the robot stops
        for _ in range(5):
            self.cmd_pub.publish(stop_cmd)
            time.sleep(0.05)
        print("\n❤ 爱心舞表演结束，小车已安全停稳！")

    def publish_vel(self, vx, vy, wz, duration):
        rate = 20 # 20Hz control frequency
        dt = 1.0 / rate
        steps = int(duration * rate)
        
        cmd = Twist()
        cmd.linear.x = vx
        cmd.linear.y = vy
        cmd.angular.z = wz
        
        for _ in range(steps):
            if rospy.is_shutdown() or not self.is_running:
                break
            self.cmd_pub.publish(cmd)
            time.sleep(dt)

    def start(self):
        # Allow system to settle
        time.sleep(0.5)
        
        loop_count = 1
        while not rospy.is_shutdown() and self.is_running:
            print("🚀 开始第 {} 轮爱心舞画圆...".format(loop_count))
            
            # Step 1: 左转偏航 45度 准备进入左侧斜边 (wz = 0.6 rad/s, time = 45°/0.6rad/s = 0.785/0.6 = 1.3s)
            self.publish_vel(0.0, 0.0, 0.6, 1.3)
            
            # Step 2: 前进斜行 (左侧心形边缘) (vx = 0.2 m/s, time = 2.5s -> 0.5米)
            self.publish_vel(0.2, 0.0, 0.0, 2.5)
            
            # Step 3: 绘制心形左上半圆 (弧形向右切入) (vx = 0.18 m/s, wz = -0.9 rad/s, time = 180° / 0.9 = 3.14s)
            self.publish_vel(0.18, 0.0, -0.9, 3.48)
            
            # Step 4: 心形中间微向下插针切入 (vx = 0.12 m/s, time = 0.7s)
            self.publish_vel(0.12, 0.0, 0.0, 0.7)
            
            # Step 5: 绘制心形右上半圆 (弧形向右闭合) (vx = 0.18 m/s, wz = -0.9 rad/s, time = 180° / 0.9 = 3.14s)
            self.publish_vel(0.18, 0.0, -0.9, 3.48)
            
            # Step 6: 后退斜行 (或者调头直线返回心形顶点) (vx = 0.2 m/s, time = 2.5s)
            self.publish_vel(0.2, 0.0, 0.0, 2.5)
            
            # Step 7: 左转偏航 45度 恢复初始朝向 (wz = 0.6 rad/s, time = 1.3s)
            self.publish_vel(0.0, 0.0, 0.6, 1.3)
            
            # Step 8: 原地浪漫自转一周，向女朋友致意！ (wz = 1.2 rad/s, time = 360° / 1.2 = 5.23s)
            print("💖 绘制完成！小车原地自转一周向观众致敬！")
            self.publish_vel(0.0, 0.0, 1.2, 5.24)
            
            # Loop delay
            time.sleep(1.0)
            loop_count += 1

def sigint_handler(signal, frame):
    sys.exit(0)

if __name__ == '__main__':
    signal.signal(signal.SIGINT, sigint_handler)
    try:
        dancer = HeartDance()
        dancer.start()
    except rospy.ROSInterruptException:
        pass
