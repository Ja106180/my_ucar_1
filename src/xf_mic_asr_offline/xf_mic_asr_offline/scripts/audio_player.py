#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
音频播放节点
功能：接收文本命令，播放对应的音频文件
"""

import rospy
import subprocess
import os
import yaml
from std_msgs.msg import String
from roslib import packages

class AudioPlayer:
    def __init__(self):
        # 初始化 ROS 节点
        rospy.init_node("audio_player", anonymous=True)
        
        # 获取包路径
        pkg_path = packages.get_pkg_dir("xf_mic_asr_offline")
        self.voice_dir = os.path.join(pkg_path, "feedback_voice")
        config_path = os.path.join(pkg_path, "config", "audio_config.yaml")
        
        # 播放设备（尝试多个设备，按优先级）
        # 如果 plughw:CARD=Device,DEV=0 不存在，会尝试其他设备
        self.play_devices = [
            "plughw:CARD=Device,DEV=0",  # 原始设备（可能是USB音频设备）
            "default",  # 默认设备
            "plughw:0,0",  # card 0, device 0
            "plughw:1,0",  # card 1, device 0
        ]
        self.play_device = None  # 将在第一次播放时自动检测
        
        # 加载命令到音频文件的映射（从配置文件）
        self.audio_map = self.load_audio_config(config_path)
        
        # 订阅话题，接收播放命令
        rospy.Subscriber("audio_play", String, self.play_callback)
        
        rospy.loginfo("音频播放节点已启动，等待播放命令...")
        rospy.loginfo("音频文件目录: %s", self.voice_dir)
        rospy.loginfo("已加载 %d 个音频映射", len(self.audio_map))
    
    def load_audio_config(self, config_path):
        """从配置文件加载音频映射"""
        default_map = {
            "前进": "前进.wav",
            "后退": "后退.wav",
            "停止": "停止.wav",
            "导航模式": "导航模式.wav",
            "巡逻模式": "巡逻模式.wav",
            "方位检测": "方位检测.wav",
            "朱雀收到": "朱雀收到.wav",
            "目标点一": "目标点一.wav",
            "目标点二": "目标点二.wav",
	    "表演模式": "表演模式.wav",
	    "视觉跟随": "视觉跟随.wav",
	    "雷达跟随": "雷达跟随.wav",
        }

        # 尝试加载配置文件
        if os.path.exists(config_path):
            try:
                with open(config_path, 'r', encoding='utf-8') as f:
                    config = yaml.safe_load(f)
                    if config and 'audio_map' in config:
                        audio_map = config['audio_map']
                        rospy.loginfo("从配置文件加载音频映射: %s", config_path)
                        return audio_map
            except Exception as e:
                rospy.logwarn("加载配置文件失败: %s，使用默认配置", str(e))
        else:
            rospy.logwarn("配置文件不存在: %s，使用默认配置", config_path)
        
        return default_map
    
    def find_working_device(self, audio_path):
        """自动检测可用的音频设备"""
        if self.play_device is not None:
            return self.play_device
        
        rospy.loginfo("正在检测可用的音频设备...")
        for device in self.play_devices:
            # 尝试使用 aplay 的 --dump-hw-params 来检测设备是否可用（不实际播放）
            cmd = ["aplay", "-D", device, "--dump-hw-params", audio_path]
            try:
                process = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
                stdout, stderr = process.communicate(timeout=1)
                if process.returncode == 0 or b"HW Params" in stdout:
                    self.play_device = device
                    rospy.loginfo("找到可用音频设备: %s", device)
                    return device
            except subprocess.TimeoutExpired:
                process.kill()
                continue
            except:
                continue
        
        # 如果所有设备都失败，尝试不使用 -D 参数（使用默认设备）
        rospy.logwarn("所有指定设备都不可用，尝试使用系统默认设备")
        self.play_device = ""  # 空字符串表示不使用 -D 参数
        return self.play_device
    
    def play_audio(self, filename):
        """播放音频文件"""
        audio_path = os.path.join(self.voice_dir, filename)
        
        if not os.path.exists(audio_path):
            rospy.logwarn("音频文件不存在: %s", audio_path)
            return False
        
        # 自动检测可用设备
        device = self.find_working_device(audio_path)
        
        # 构建 aplay 命令
        if device:
            cmd = ["aplay", "-D", device, audio_path]
        else:
            cmd = ["aplay", audio_path]  # 使用默认设备
        
        try:
            rospy.loginfo("开始播放音频: %s (路径: %s)", filename, audio_path)
            rospy.loginfo("使用设备: %s", device if device else "默认设备")
            rospy.loginfo("执行命令: %s", " ".join(cmd))
            
            # 不隐藏错误输出，方便调试
            result = subprocess.call(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            if result == 0:
                rospy.loginfo("音频播放成功: %s", filename)
                return True
            else:
                rospy.logerr("音频播放失败，返回码: %d", result)
                # 尝试获取错误信息
                try:
                    process = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
                    _, stderr = process.communicate()
                    error_msg = stderr.decode('utf-8', errors='ignore').strip()
                    if error_msg:
                        rospy.logerr("错误信息: %s", error_msg)
                except:
                    pass
                
                # 如果当前设备失败，重置设备选择，下次会重新检测
                if self.play_device:
                    rospy.logwarn("当前设备 %s 播放失败，下次将重新检测设备", self.play_device)
                    self.play_device = None
                return False
        except FileNotFoundError:
            rospy.logerr("aplay 命令未找到，请确保已安装 alsa-utils")
            return False
        except Exception as e:
            rospy.logerr("播放音频失败: %s", str(e))
            return False
    
    def play_callback(self, msg):
        """接收播放命令的回调函数"""
        command = msg.data.strip()
        rospy.loginfo("收到播放请求: %s", command)
        
        # 查找对应的音频文件
        if command in self.audio_map:
            filename = self.audio_map[command]
            rospy.loginfo("在映射中找到命令 '%s'，对应文件: %s", command, filename)
            self.play_audio(filename)
        else:
            # 如果命令不在映射中，尝试直接作为文件名
            if command.endswith(".wav"):
                rospy.loginfo("直接作为文件名播放: %s", command)
                self.play_audio(command)
            else:
                rospy.logwarn("未知的播放命令: %s (不在映射中，也不是.wav文件)", command)

if __name__ == "__main__":
    try:
        player = AudioPlayer()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
