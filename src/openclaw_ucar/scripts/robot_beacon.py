#!/usr/bin/env python
import socket
import time
import json
import threading

def get_machine_ip():
    """Get the active local IP address of the machine."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        # Doesn't even have to be reachable
        s.connect(('10.255.255.255', 1))
        IP = s.getsockname()[0]
    except Exception:
        IP = '127.0.0.1'
    finally:
        s.close()
    return IP

def start_beacon(device_id="ucar_01", device_type="car", port=9090, broadcast_port=12345):
    """
    Continuously broadcast the device's identity and IP address over UDP.
    """
    my_ip = get_machine_ip()
    print("Starting beacon for [{}] as type [{}] on IP: {}:{}".format(device_id, device_type, my_ip, port))
    
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)

    payload = {
        "device_id": device_id,
        "device_type": device_type,
        "ip": my_ip,
        "port": port,
        "capabilities": ["move", "lidar"]
    }

    message = json.dumps(payload).encode('utf-8')

    print("Broadcasting to subnet via UDP port {} every 3 seconds...".format(broadcast_port))
    try:
        while True:
            # Broadcast to the standard local subnet broadcast address
            sock.sendto(message, ('<broadcast>', broadcast_port))
            time.sleep(3.0)
    except KeyboardInterrupt:
        print("\nBeacon stopped.")
    finally:
        sock.close()

if __name__ == '__main__':
    # You can change the device_id if you deploy this to a second robot!
    start_beacon(device_id="ucar_01", device_type="car", port=9090)
