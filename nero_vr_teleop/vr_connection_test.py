"""
UDP connection test for Quest 3 VR teleop.
Listens on the ports used by NeroVR.apk and prints raw data.

Usage:
    cd /home/chamber/agx_arm_ws && source install/setup.bash
    ros2 run nero_vr_teleop test_vr_connection

Ports (from NeroVR Unity App):
    8087: Right hand pose
    8110: Left hand pose
    8095: Button state / events
"""
import socket
import threading
import time


def listen_udp(name, port):
    """Listen on a UDP port and print whatever arrives."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", port))
    sock.settimeout(1.0)  # 1s timeout so we can check for shutdown

    print(f"[{name}] Listening on UDP port {port}...")
    while True:
        try:
            data, addr = sock.recvfrom(1024)
            timestamp = time.strftime("%H:%M:%S")
            try:
                text = data.decode("utf-8")
                print(f"[{timestamp}] [{name}:{port}] ({len(data)}B from {addr[0]}): {text[:200]}")
            except UnicodeDecodeError:
                print(f"[{timestamp}] [{name}:{port}] ({len(data)}B from {addr[0]}): BINARY {data[:50].hex()}")
        except socket.timeout:
            continue
        except OSError:
            break
    sock.close()


def main():
    import rclpy
    rclpy.init()

    # Print PC IP for user reference
    hostname = socket.gethostname()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
    except Exception:
        ip = "unknown"

    print("=" * 60)
    print("Quest 3 VR UDP Connection Test")
    print("=" * 60)
    print(f"PC Hostname: {hostname}")
    print(f"PC IP: {ip}")
    print("")
    print("Make sure Quest 3 is on the SAME Wi-Fi network as this PC.")
    print("In the NeroVR Unity App, the target IP should be set to this PC's IP.")
    print("=" * 60)
    print("")

    # Start listeners for all relevant ports
    ports = [
        ("RightHand", 8087),
        ("LeftHand", 8110),
        ("Buttons", 8095),
    ]

    threads = []
    for name, port in ports:
        t = threading.Thread(
            target=listen_udp,
            args=(name, port),
            daemon=True,
        )
        t.start()
        threads.append(t)
        time.sleep(0.1)

    print("All listeners started. Waiting for UDP data from Quest 3...")
    print("Press Ctrl+C to stop.\n")

    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        print("\nShutting down...")

    rclpy.shutdown()


if __name__ == "__main__":
    main()
