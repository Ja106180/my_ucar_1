#!/bin/bash
echo "检查串口设备..."
echo ""

# 检查常见的串口设备
echo "=== 检查 /dev/ttyUSB* ==="
ls -l /dev/ttyUSB* 2>/dev/null || echo "未找到 /dev/ttyUSB*"

echo ""
echo "=== 检查 /dev/ttyACM* ==="
ls -l /dev/ttyACM* 2>/dev/null || echo "未找到 /dev/ttyACM*"

echo ""
echo "=== 检查 /dev/BASE_Serial_port ==="
if [ -e /dev/BASE_Serial_port ]; then
    ls -l /dev/BASE_Serial_port
    echo "设备存在！"
else
    echo "设备不存在！"
    echo ""
    echo "提示：/dev/BASE_Serial_port 可能是一个符号链接"
    echo "检查是否有符号链接："
    ls -l /dev/ | grep BASE
fi

echo ""
echo "=== 检查串口权限 ==="
if [ -e /dev/BASE_Serial_port ]; then
    if [ -r /dev/BASE_Serial_port ] && [ -w /dev/BASE_Serial_port ]; then
        echo "权限正常（可读写）"
    else
        echo "权限不足！需要添加用户到 dialout 组："
        echo "sudo usermod -a -G dialout $USER"
        echo "然后重新登录"
    fi
fi
