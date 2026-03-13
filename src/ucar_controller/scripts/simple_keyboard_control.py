#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
from geometry_msgs.msg import Twist
import sys, select, termios, tty

msg = """
简单键盘控制小车
---------------------------
移动控制:
   u    i    o
   j    k    l
   m    ,    .

i/k/, : 前进/停止/后退
j/l : 左转/右转
u/o/m/. : 斜向移动

q/z : 增加/减少线速度 10%
w/x : 增加/减少角速度 10%
空格键 : 紧急停止

CTRL-C 退出
"""

moveBindings = {
    'i': (1, 0),
    'o': (1, -1),
    'j': (0, 1),
    'l': (0, -1),
    'u': (1, 1),
    ',': (-1, 0),
    '.': (-1, 1),
    'm': (-1, -1),
    'k': (0, 0),
}

speedBindings = {
    'q': (1.1, 1),
    'z': (.9, 1),
    'w': (1, 1.1),
    'x': (1, .9),
}

def getKeyNonBlocking():
    """非阻塞获取按键（终端必须已经是raw模式）"""
    if select.select([sys.stdin], [], [], 0)[0]:
        key = sys.stdin.read(1)
        return key
    return None

def vels(speed, turn):
    return "当前速度:\t线速度 %s\t角速度 %s " % (speed, turn)

if __name__ == "__main__":
    settings = termios.tcgetattr(sys.stdin)

    rospy.init_node('simple_keyboard_control')
    pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)

    speed = rospy.get_param("~speed", 0.3)  # 默认线速度 0.3 m/s
    turn = rospy.get_param("~turn", 0.5)    # 默认角速度 0.5 rad/s
    x = 0
    th = 0
    status = 0

    try:
        print(msg)
        print(vels(speed, turn))
        
        # 等待订阅者
        rospy.loginfo("等待订阅者连接到 /cmd_vel...")
        while pub.get_num_connections() == 0 and not rospy.is_shutdown():
            rospy.sleep(0.1)
        
        if rospy.is_shutdown():
            sys.exit(0)
        
        num_subs = pub.get_num_connections()
        rospy.loginfo("找到 %d 个订阅者，开始控制！", num_subs)
        if num_subs == 0:
            rospy.logwarn("警告：没有订阅者！请确保 base_driver 正在运行")
        
        # 设置终端为非阻塞模式
        tty.setraw(sys.stdin.fileno())
        
        rate = rospy.Rate(20)  # 20Hz，确保持续发布命令
        
        while(1):
            # 非阻塞检查按键
            key = getKeyNonBlocking()
            if key is not None:
                if key in moveBindings.keys():
                    x = moveBindings[key][0]
                    th = moveBindings[key][1]
                    rospy.loginfo("按键: %s -> x=%.2f, th=%.2f", key, x, th)
                elif key in speedBindings.keys():
                    speed = speed * speedBindings[key][0]
                    turn = turn * speedBindings[key][1]
                    print(vels(speed, turn))
                    if (status == 14):
                        print(msg)
                    status = (status + 1) % 15
                elif key == ' ' or key == 'k':
                    x = 0
                    th = 0
                    rospy.loginfo("停止")
                elif key == '\x03':  # CTRL-C
                    break

            # 持续发布速度命令（20Hz），这样小车才能持续运动
            twist = Twist()
            twist.linear.x = x * speed
            twist.linear.y = 0
            twist.linear.z = 0
            twist.angular.x = 0
            twist.angular.y = 0
            twist.angular.z = th * turn
            
            pub.publish(twist)
            rate.sleep()

    except Exception as e:
        rospy.logerr("错误: %s", str(e))

    except KeyboardInterrupt:
        pass
    finally:
        # 恢复终端设置
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        
        # 发送停止命令
        twist = Twist()
        twist.linear.x = 0
        twist.linear.y = 0
        twist.linear.z = 0
        twist.angular.x = 0
        twist.angular.y = 0
        twist.angular.z = 0
        pub.publish(twist)
        rospy.loginfo("已停止")
