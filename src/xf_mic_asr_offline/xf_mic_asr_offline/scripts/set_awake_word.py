#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
设置唤醒词脚本
功能：修改六麦克风矩阵的唤醒词
要求：唤醒词必须是4-6个汉字（12-18个字节）
"""

import rospy
import sys
from xf_mic_asr_offline.srv import Set_Awake_Word_srv

def set_awake_word(awake_word):
    """设置唤醒词"""
    try:
        # 等待服务可用
        rospy.loginfo("等待唤醒词设置服务...")
        rospy.wait_for_service("xf_asr_offline_node/set_awake_word_srv", timeout=5.0)
        
        # 创建服务客户端
        set_awake_word_service = rospy.ServiceProxy("xf_asr_offline_node/set_awake_word_srv", Set_Awake_Word_srv)
        
        # 检查长度（4-6个汉字，12-18个字节）
        word_bytes = len(awake_word.encode('utf-8'))
        if word_bytes < 12 or word_bytes > 18:
            print("错误：唤醒词必须是4-6个汉字（12-18个字节）")
            print("当前唤醒词长度: {} 字节".format(word_bytes))
            return False
        
        # 调用服务（使用字典方式传递参数）
        print("正在设置唤醒词: {}".format(awake_word))
        resp = set_awake_word_service(awake_word=awake_word)
        
        # 检查结果
        if resp.result == "ok" or resp.result == "success":
            print("=" * 50)
            print("✓ 唤醒词设置成功！")
            print("新唤醒词: {}".format(awake_word))
            print("=" * 50)
            return True
        else:
            print("=" * 50)
            print("✗ 唤醒词设置失败")
            print("失败原因: {}".format(resp.fail_reason))
            print("=" * 50)
            return False
            
    except rospy.ROSException as e:
        print("错误：无法连接到服务")
        print("请确保 voice_control 节点正在运行")
        print("启动命令: roslaunch xf_mic_asr_offline mic_init.launch")
        return False
    except Exception as e:
        print("错误: {}".format(str(e)))
        import traceback
        traceback.print_exc()
        return False

def main():
    if len(sys.argv) < 2:
        print("=" * 60)
        print("唤醒词设置工具")
        print("=" * 60)
        print("用法: python3 set_awake_word.py <唤醒词>")
        print("示例: python3 set_awake_word.py 你好小智")
        print("")
        print("要求：")
        print("  - 唤醒词必须是4-6个汉字")
        print("  - 例如：你好小智、小车小车、小智小智、你好朱雀")
        print("=" * 60)
        sys.exit(1)
    
    awake_word = sys.argv[1]
    
    # 初始化ROS节点
    rospy.init_node("set_awake_word_client", anonymous=True)
    
    # 设置唤醒词
    success = set_awake_word(awake_word)
    
    if success:
        print("\n提示：设置成功后，请使用新的唤醒词来唤醒系统")
        sys.exit(0)
    else:
        sys.exit(1)

if __name__ == "__main__":
    main()
