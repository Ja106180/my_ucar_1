#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Wi-Fi命令接收服务器
功能：接收其他小车通过Wi-Fi发送的命令，执行相应动作并播放语音反馈
"""

import rospy
import socket
import threading
import json
import subprocess
import os
from std_msgs.msg import String, Int8, Int32
from geometry_msgs.msg import Twist
from xf_mic_asr_offline.srv import Get_Awake_Angle_srv

class WiFiCommandServer:
    def __init__(self):
        # 初始化ROS节点
        rospy.init_node("wifi_command_server", anonymous=True)
        
        # 获取参数
        self.host = rospy.get_param("~host", "0.0.0.0")  # 监听所有网络接口
        self.port = rospy.get_param("~port", 8888)  # 默认端口8888
        
        # 运动控制参数
        self.line_vel_x = rospy.get_param("~line_vel_x", 0.2)  # 线速度
        self.ang_vel_z = rospy.get_param("~ang_vel_z", 0.5)  # 角速度
        self.turn_line_vel_x = rospy.get_param("~turn_line_vel_x", 0.1)  # 转向时的线速度
        
        # 创建ROS发布者
        self.vel_pub = rospy.Publisher("ori_vel", Twist, queue_size=1)
        self.cmd_vel_pub = rospy.Publisher("cmd_vel", Twist, queue_size=1)
        self.audio_play_pub = rospy.Publisher("audio_play", String, queue_size=1)
        self.cmd_vel_flag_pub = rospy.Publisher("cmd_vel_flag", Int8, queue_size=1)
        self.follow_flag_pub = rospy.Publisher("follow_flag", Int8, queue_size=1)
        self.awake_flag_pub = rospy.Publisher("awake_flag", Int8, queue_size=1)
        
        # 订阅唤醒角度话题（用于实时方位检测）
        self.latest_angle = None
        self.angle_received = False
        rospy.Subscriber("/mic/awake/angle", Int32, self.angle_callback)
        
        # roslaunch 进程管理
        self.roslaunch_process = None
        
        
        # 自定义命令到动作与语音的映射（支持多种命令变体）
        self.command_map = {
            # 基础运动命令
            "前进": {"action": self.move_forward, "audio": "前进.wav"},
            "后退": {"action": self.move_backward, "audio": "后退.wav"},
            "停止": {"action": self.stop, "audio": "停止.wav"},
            
            # 导航相关命令
            "导航模式": {"action": self.navigation_mode, "audio": "导航模式.wav"},
            "开启导航模式": {"action": self.navigation_mode, "audio": "导航模式.wav"},
            
            # 目标点命令
            "目标点一": {"action": self.target_point_one, "audio": "目标点一.wav"},
            "前往目标点一": {"action": self.target_point_one, "audio": "目标点一.wav"},
            "目标点二": {"action": self.target_point_two, "audio": "目标点二.wav"},
            "前往目标点二": {"action": self.target_point_two, "audio": "目标点二.wav"},
            
            # 模式命令
            "巡逻模式": {"action": self.patrol_mode, "audio": "巡逻模式.wav"},
            "开启巡逻模式": {"action": self.patrol_mode, "audio": "巡逻模式.wav"},
            "表演模式": {"action": self.performance_mode, "audio": "表演模式.wav"},
            "开启表演模式": {"action": self.performance_mode, "audio": "表演模式.wav"},
            
            # 检测和跟随命令
            "方位检测": {"action": self.get_direction, "audio": "方位检测.wav"},
            "开启方位检测": {"action": self.get_direction, "audio": "方位检测.wav"},
            "视觉跟随": {"action": self.visual_follow_mode, "audio": "视觉跟随.wav"},
            "开启视觉跟踪模式": {"action": self.visual_follow_mode, "audio": "视觉跟随.wav"},
            "开启视觉跟随模式": {"action": self.visual_follow_mode, "audio": "视觉跟随.wav"},
            "雷达跟随": {"action": self.radar_follow_mode, "audio": "雷达跟随.wav"},
            "开启雷达跟踪模式": {"action": self.radar_follow_mode, "audio": "雷达跟随.wav"},
            "开启雷达跟随模式": {"action": self.radar_follow_mode, "audio": "雷达跟随.wav"},
            
            # 其他命令
            "朱雀收到": {"action": self.zhique_ack, "audio": "朱雀收到.wav"},
        }
        
        # 创建TCP服务器socket
        self.server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server_socket.bind((self.host, self.port))
        self.server_socket.listen(5)  # 最多5个连接
        
        rospy.loginfo("Wi-Fi命令服务器已启动，监听地址: %s:%d", self.host, self.port)
        
        # 启动服务器线程
        self.running = True
        self.server_thread = threading.Thread(target=self._server_loop)
        self.server_thread.daemon = True
        self.server_thread.start()
        
    def move_forward(self):
        """前进"""
        cmd_msg = Twist()
        cmd_msg.linear.x = self.line_vel_x
        cmd_msg.angular.z = 0
        self.vel_pub.publish(cmd_msg)
        
        flag_msg = Int8()
        flag_msg.data = 1
        self.cmd_vel_flag_pub.publish(flag_msg)
        rospy.loginfo("执行命令: 前进")
        
    def move_backward(self):
        """后退"""
        cmd_msg = Twist()
        cmd_msg.linear.x = -self.line_vel_x
        cmd_msg.angular.z = 0
        self.vel_pub.publish(cmd_msg)
        
        flag_msg = Int8()
        flag_msg.data = 1
        self.cmd_vel_flag_pub.publish(flag_msg)
        rospy.loginfo("执行命令: 后退")
        
    def turn_left(self):
        """左转"""
        cmd_msg = Twist()
        cmd_msg.linear.x = self.turn_line_vel_x
        cmd_msg.angular.z = self.ang_vel_z
        self.vel_pub.publish(cmd_msg)
        
        flag_msg = Int8()
        flag_msg.data = 1
        self.cmd_vel_flag_pub.publish(flag_msg)
        rospy.loginfo("执行命令: 左转")
        
    def turn_right(self):
        """右转"""
        cmd_msg = Twist()
        cmd_msg.linear.x = self.turn_line_vel_x
        cmd_msg.angular.z = -self.ang_vel_z
        self.vel_pub.publish(cmd_msg)
        
        flag_msg = Int8()
        flag_msg.data = 1
        self.cmd_vel_flag_pub.publish(flag_msg)
        rospy.loginfo("执行命令: 右转")
        
    def stop(self):
        """停止"""
        cmd_msg = Twist()
        cmd_msg.linear.x = 0
        cmd_msg.angular.z = 0
        self.vel_pub.publish(cmd_msg)
        
        flag_msg = Int8()
        flag_msg.data = 1
        self.cmd_vel_flag_pub.publish(flag_msg)
        rospy.loginfo("执行命令: 停止")
        
    def navigation_mode(self):
        """导航模式占位动作"""
        rospy.loginfo("执行命令: 导航模式（等待上层业务处理）")
        return {"status": "success", "message": "导航模式指令已发送"}
        
    def patrol_mode(self):
        """巡逻模式占位动作"""
        rospy.loginfo("执行命令: 巡逻模式（等待上层业务处理）")
        return {"status": "success", "message": "巡逻模式指令已发送"}
        
    def zhique_ack(self):
        """朱雀收到占位动作"""
        rospy.loginfo("执行命令: 朱雀收到")
        return {"status": "success", "message": "朱雀收到指令已确认"}
        
    def _execute_roslaunch(self, package, launch_file, delay=3.0):
        """在延迟后执行 roslaunch 命令（等待音频播放完成）"""
        def run_launch():
            rospy.sleep(delay)  # 等待音频播放完成
            try:
                # 如果已有进程在运行，先关闭它
                if self.roslaunch_process and self.roslaunch_process.poll() is None:
                    rospy.logwarn("检测到已有 roslaunch 进程在运行，先关闭它")
                    self.roslaunch_process.terminate()
                    try:
                        self.roslaunch_process.wait(timeout=2.0)
                    except subprocess.TimeoutExpired:
                        self.roslaunch_process.kill()
            except:
                pass
            
            try:
                rospy.loginfo("开始执行 roslaunch: %s %s", package, launch_file)
                # 设置环境变量，确保能找到 ROS 命令
                env = os.environ.copy()
                # 执行 roslaunch 命令：roslaunch package launch_file
                self.roslaunch_process = subprocess.Popen(
                    ["roslaunch", package, launch_file],
                    env=env,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE
                )
                rospy.loginfo("roslaunch 进程已启动，PID: %d", self.roslaunch_process.pid)
            except Exception as e:
                rospy.logerr("执行 roslaunch 失败: %s", str(e))
        
        # 在新线程中执行，避免阻塞
        launch_thread = threading.Thread(target=run_launch)
        launch_thread.daemon = True
        launch_thread.start()
    
    def target_point_one(self):
        """目标点一：播放语音后执行导航"""
        rospy.loginfo("执行命令: 目标点一（将在音频播放后启动导航）")
        # 启动 roslaunch，延迟3秒等待音频播放完成
        self._execute_roslaunch("ucar_waypoint_nav", "auto_route.launch", delay=3.0)
        return {"status": "success", "message": "目标点一指令已发送，正在启动导航"}
        
    def target_point_two(self):
        """目标点二占位动作"""
        rospy.loginfo("执行命令: 目标点二（等待导航节点处理）")
        return {"status": "success", "message": "目标点二指令已发送"}
        
    def performance_mode(self):
        """表演模式占位动作"""
        rospy.loginfo("执行命令: 表演模式（等待上层业务处理）")
        return {"status": "success", "message": "表演模式指令已发送"}
        
    def visual_follow_mode(self):
        """视觉跟随占位动作"""
        rospy.loginfo("执行命令: 视觉跟随（等待视觉跟随节点处理）")
        return {"status": "success", "message": "视觉跟随指令已发送"}
        
    def radar_follow_mode(self):
        """雷达跟随占位动作"""
        rospy.loginfo("执行命令: 雷达跟随（等待雷达跟随节点处理）")
        return {"status": "success", "message": "雷达跟随指令已发送"}
        
    def angle_callback(self, msg):
        """唤醒角度回调函数（实时监听）"""
        self.latest_angle = msg.data
        self.angle_received = True
        rospy.loginfo("收到唤醒角度: %d度", self.latest_angle)
        
    def get_direction(self):
        """获取方位（使用六麦克风矩阵）"""
        # 方法1：如果有最新的唤醒角度，直接返回
        if self.angle_received and self.latest_angle is not None:
            angle = self.latest_angle
            self.angle_received = False  # 重置标志
            rospy.loginfo("使用最新唤醒角度: %d度", angle)
            return {"status": "success", "angle": int(angle), "message": "检测到声源方位: {}度".format(angle)}
        
        # 方法2：尝试调用服务获取（需要等待唤醒）
        try:
            rospy.wait_for_service("get_awake_angle_srv", timeout=1.0)
            get_angle_service = rospy.ServiceProxy("get_awake_angle_srv", Get_Awake_Angle_srv)
            req = Get_Awake_Angle_srv.Request()
            req.get_awake_angle = 1
            
            # 设置超时，避免长时间等待
            rospy.loginfo("等待唤醒事件以获取方位...")
            resp = get_angle_service(req)
            
            if resp.result == "ok" or resp.result == "success":
                angle = resp.awake_angle
                rospy.loginfo("通过服务获取到方位: %d度", angle)
                return {"status": "success", "angle": int(angle), "message": "检测到声源方位: {}度".format(angle)}
            else:
                rospy.logwarn("方位检测失败: %s", resp.fail_reason)
                return {"status": "failed", "message": resp.fail_reason}
        except rospy.ROSException as e:
            rospy.logwarn("方位检测服务不可用或超时: %s", str(e))
            return {"status": "error", "message": "请先说唤醒词（如：你好，小微）来触发方位检测，然后再次查询"}
        except Exception as e:
            rospy.logerr("方位检测出错: %s", str(e))
            return {"status": "error", "message": "方位检测出错: {}".format(str(e))}
        
    def play_audio(self, audio_file):
        """播放语音反馈"""
        if audio_file:
            audio_msg = String()
            audio_msg.data = audio_file
            self.audio_play_pub.publish(audio_msg)
            rospy.loginfo("播放语音: %s", audio_file)
            
    def _find_command(self, command):
        """查找匹配的命令（支持精确匹配和部分匹配）"""
        command = command.strip()
        
        # 首先尝试精确匹配
        if command in self.command_map:
            return command
        
        # 如果精确匹配失败，尝试部分匹配（命令包含映射中的关键字）
        # 按长度从长到短排序，优先匹配更长的命令
        sorted_keys = sorted(self.command_map.keys(), key=len, reverse=True)
        for key in sorted_keys:
            if key in command or command in key:
                rospy.loginfo("命令 '%s' 匹配到 '%s'", command, key)
                return key
        
        return None
    
    def handle_command(self, command, client_addr):
        """处理接收到的命令"""
        command = command.strip()
        rospy.loginfo("收到来自 %s 的命令: %s", client_addr, command)
        
        # 查找匹配的命令
        matched_command = self._find_command(command)
        if matched_command is None:
            rospy.logwarn("未知命令: %s", command)
            return {"status": "error", "message": "未知命令: {}".format(command)}
        
        cmd_info = self.command_map[matched_command]
        
        try:
            result = cmd_info["action"]() if cmd_info["action"] else None
        except Exception as exc:
            rospy.logerr("执行命令 %s (匹配到: %s) 时出错: %s", command, matched_command, exc)
            return {"status": "error", "command": command, "matched_command": matched_command, "message": str(exc)}
        
        # 播放语音反馈
        if cmd_info.get("audio"):
            self.play_audio(cmd_info["audio"])
        
        response = {"status": "success", "command": command, "matched_command": matched_command}
        if isinstance(result, dict):
            response.update(result)
        else:
            response["message"] = "命令执行成功" if result is None else str(result)
        return response
            
    def handle_client(self, client_socket, client_addr):
        """处理客户端连接"""
        rospy.loginfo("客户端连接: %s", client_addr)
        
        try:
            while self.running and not rospy.is_shutdown():
                # 接收数据
                data = client_socket.recv(1024).decode('utf-8')
                if not data:
                    break
                
                # 解析JSON命令（如果格式正确）
                try:
                    json_data = json.loads(data)
                    command = json_data.get("command", "")
                except json.JSONDecodeError:
                    # 如果不是JSON，直接作为命令字符串处理
                    command = data
                
                # 处理命令
                result = self.handle_command(command, client_addr)
                
                # 发送响应
                response = json.dumps(result, ensure_ascii=False)
                client_socket.send(response.encode('utf-8'))
                
        except Exception as e:
            rospy.logerr("处理客户端 %s 时出错: %s", client_addr, str(e))
        finally:
            client_socket.close()
            rospy.loginfo("客户端断开连接: %s", client_addr)
            
    def _server_loop(self):
        """服务器主循环"""
        while self.running and not rospy.is_shutdown():
            try:
                client_socket, client_addr = self.server_socket.accept()
                # 为每个客户端创建新线程
                client_thread = threading.Thread(
                    target=self.handle_client,
                    args=(client_socket, client_addr)
                )
                client_thread.daemon = True
                client_thread.start()
            except socket.error as e:
                if self.running:
                    rospy.logerr("服务器socket错误: %s", str(e))
                    
    def shutdown(self):
        """关闭服务器"""
        rospy.loginfo("正在关闭Wi-Fi命令服务器...")
        self.running = False
        try:
            self.server_socket.close()
        except:
            pass

if __name__ == "__main__":
    try:
        server = WiFiCommandServer()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
    finally:
        if 'server' in locals():
            server.shutdown()
