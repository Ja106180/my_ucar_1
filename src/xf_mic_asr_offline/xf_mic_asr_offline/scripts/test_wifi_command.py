#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Wi-Fi命令测试客户端
功能：测试向UCAR发送命令
"""

import socket
import json
import sys
import time

def send_command(host, port, command):
    """发送命令到UCAR"""
    try:
        # 创建socket连接
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(5)  # 5秒超时
        sock.connect((host, port))
        
        print("已连接到UCAR: {}:{}".format(host, port))
        
        # 发送命令（JSON格式）
        message = json.dumps({"command": command}, ensure_ascii=False)
        sock.send(message.encode('utf-8'))
        print("发送命令: {}".format(command))
        
        # 接收响应
        response = sock.recv(1024).decode('utf-8')
        result = json.loads(response)
        
        # 关闭连接
        sock.close()
        
        return result
    except socket.timeout:
        print("连接超时！")
        return None
    except ConnectionRefusedError:
        print("连接被拒绝！请确保UCAR上的服务器正在运行。")
        return None    except Exception as e:
        print("错误: {}".format(str(e)))
        return None

def main():
    if len(sys.argv) < 2:
        print("用法: python3 test_wifi_command.py <命令> [UCAR_IP]")
        print("示例: python3 test_wifi_command.py 前进")
        print("      python3 test_wifi_command.py 前进 192.168.31.27")
        print("\n支持的命令:")
        print("  前进, 后退, 停止, 导航模式, 巡逻模式, 方位检测, 朱雀收到, 目标点一, 目标点二, 表演模式, 视觉跟随, 雷达跟随")
        sys.exit(1)
    
    command = sys.argv[1]
    ucar_ip = sys.argv[2] if len(sys.argv) > 2 else "192.168.31.27"  # 默认使用你小车的IP
    port = 8888
    
    print("=" * 50)
    print("Wi-Fi命令测试客户端")
    print("=" * 50)
    print("UCAR IP: {}".format(ucar_ip))
    print("端口: {}".format(port))
    print("命令: {}".format(command))
    print("=" * 50)
    
    result = send_command(ucar_ip, port, command)
    
    if result:
        print("\n服务器响应:")
        print(json.dumps(result, ensure_ascii=False, indent=2))
    else:
        print("\n未收到响应或连接失败")

if __name__ == "__main__":
    main()
