#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Wi-Fi 命令客户端示例
功能：向 UCAR 发送命令的参考实现
"""

import json
import socket
import sys


SUPPORTED_COMMANDS = [
    "前进",
    "后退",
    "停止",
    "导航模式",
    "巡逻模式",
    "方位检测",
    "朱雀收到",
    "目标点一",
    "目标点二",
    "表演模式",
    "视觉跟随",
    "雷达跟随",
]


class WiFiCommandClient:
    def __init__(self, host="192.168.1.100", port=8888):
        self.host = host
        self.port = port
        self.socket = None

    def connect(self):
        """连接到 UCAR"""
        try:
            self.socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.socket.connect((self.host, self.port))
            print("已连接到 UCAR: {}:{}".format(self.host, self.port))
            return True
        except Exception as exc:
            print("连接失败: {}".format(exc))
            return False

    def send_command(self, command):
        """发送命令到 UCAR"""
        if not self.socket:
            print("未连接到 UCAR，请先调用 connect()")
            return None

        try:
            payload = json.dumps({"command": command}, ensure_ascii=False)
            self.socket.send(payload.encode("utf-8"))

            response = self.socket.recv(1024).decode("utf-8")
            return json.loads(response)
        except Exception as exc:
            print("发送命令失败: {}".format(exc))
            return None

    def close(self):
        """关闭连接"""
        if self.socket:
            self.socket.close()
            self.socket = None
            print("已断开连接")


def main():
    if len(sys.argv) < 3:
        print("用法: python3 wifi_command_client_example.py <UCAR_IP> <命令>")
        print("示例: python3 wifi_command_client_example.py 192.168.1.100 前进")
        print("\n支持的命令:")
        print("  " + ", ".join(SUPPORTED_COMMANDS))
        sys.exit(1)

    ucar_ip = sys.argv[1]
    command = sys.argv[2]

    client = WiFiCommandClient(host=ucar_ip, port=8888)
    if not client.connect():
        sys.exit(1)

    try:
        print("发送命令: {}".format(command))
        result = client.send_command(command)
        if result:
            print("服务器响应: {}".format(json.dumps(result, ensure_ascii=False, indent=2)))
        else:
            print("未收到响应")
    finally:
        client.close()


if __name__ == "__main__":
    main()
