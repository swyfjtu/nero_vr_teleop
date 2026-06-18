#!/usr/bin/env python3
"""
PC Discovery Broadcaster for Nero VR Teleop
Run this BEFORE starting the ROS2 node on Ubuntu:

    python3 pc_discovery_broadcaster.py &
    ros2 launch nero_vr_teleop vr_teleop.launch.py

Sends UDP broadcast with PC's Wi-Fi IP so Quest 3 can auto-discover it.
"""

import socket
import time


def get_wifi_ip():
    """Get the non-loopback IPv4 address of this machine."""
    try:
        # Method 1: connect to a dummy address to determine outbound interface
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.settimeout(0.5)
        # 223.5.5.5 is Alibaba DNS, won't actually send packets
        s.connect(("223.5.5.5", 80))
        ip = s.getsockname()[0]
        s.close()
        if not ip.startswith("127."):
            return ip
    except Exception:
        pass

    # Method 2: parse /proc/net/route to find default gateway interface
    try:
        with open("/proc/net/route") as f:
            for line in f.readlines()[1:]:
                parts = line.strip().split()
                iface, dest = parts[0], parts[1]
                if dest == "00000000":  # default route
                    # Get IP of this interface
                    import fcntl
                    import struct
                    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                    ip = socket.inet_ntoa(
                        fcntl.ioctl(
                            sock.fileno(),
                            0x8915,  # SIOCGIFADDR
                            struct.pack("256s", iface[:15].encode("utf-8"))
                        )[20:24]
                    )
                    if not ip.startswith("127."):
                        return ip
    except Exception:
        pass

    # Method 3: fallback to hostname resolution
    try:
        ip = socket.gethostbyname(socket.gethostname())
        if not ip.startswith("127."):
            return ip
    except Exception:
        pass

    return None


def broadcast_ip(port=9999, count=5, interval=1.0):
    ip = get_wifi_ip()
    if not ip:
        print("[Discovery] ERROR: Could not find Wi-Fi IP. Check network connection.")
        return

    msg = f"NERO_PC_IP|{ip}".encode("utf-8")
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)

    print(f"[Discovery] PC IP: {ip}")
    for i in range(count):
        try:
            sock.sendto(msg, ("255.255.255.255", port))
            print(f"[Discovery] Broadcast {i+1}/{count}: {ip} -> 255.255.255.255:{port}")
        except Exception as e:
            print(f"[Discovery] Broadcast failed: {e}")
        time.sleep(interval)

    sock.close()
    print("[Discovery] Done. Quest 3 should have received the IP.")


if __name__ == "__main__":
    broadcast_ip()
