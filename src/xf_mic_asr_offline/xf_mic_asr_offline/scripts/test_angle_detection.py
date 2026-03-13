#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
方位检测测试脚本
功能：测试六麦克风矩阵的方位检测功能
使用方法：
1. 确保 voice_control 节点正在运行
2. 运行此脚本
3. 对着麦克风说唤醒词（如：你好，小微）
4. 脚本会显示检测到的方位角度
"""

import rospy
from std_msgs.msg import Int32, Int8, String
import time

class AngleDetectionTest:
    def __init__(self):
        rospy.init_node("angle_detection_test", anonymous=True)
        
        self.angle_received = False
        self.latest_angle = None
        
        # 订阅话题
        rospy.Subscriber("/mic/awake/angle", Int32, self.angle_callback)
        rospy.Subscriber("awake_flag", Int8, self.awake_flag_callback)
        rospy.Subscriber("voice_words", String, self.voice_words_callback)
        
        print("=" * 60)
        print("方位检测测试程序")
        print("=" * 60)
        print("请对着麦克风说唤醒词（如：你好，小微）")
        print("程序会实时显示检测到的方位角度")
        print("按 Ctrl+C 退出")
        print("=" * 60)
        
    def angle_callback(self, msg):
        """唤醒角度回调"""
        self.latest_angle = msg.data
        self.angle_received = True
        print("\n" + "=" * 60)
        print("✓ 检测到声源方位: {}度".format(msg.data))
        print("=" * 60 + "\n")
        
    def awake_flag_callback(self, msg):
        """唤醒标志位回调"""
        if msg.data == 1:
            print("[系统] 已唤醒，等待方位检测...")
        else:
            print("[系统] 进入休眠状态")
            
    def voice_words_callback(self, msg):
        """唤醒词识别回调"""
        print("[识别] 唤醒词: {}".format(msg.data))
        
    def run(self):
        """运行测试"""
        rate = rospy.Rate(10)  # 10Hz
        while not rospy.is_shutdown():
            rate.sleep()

if __name__ == "__main__":
    try:
        test = AngleDetectionTest()
        test.run()
    except rospy.ROSInterruptException:
        print("\n测试结束")
