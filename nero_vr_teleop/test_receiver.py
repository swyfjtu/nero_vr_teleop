#!/usr/bin/env python3
"""
Standalone UDP receiver test for NeroVR Quest 3 app.
No ROS2 required. Just run: python3 test_receiver.py

Listens on ports 8087 (right), 8110 (left), 8095 (buttons).
Prints parsed pose data in real time.
"""
import socket
import time
import sys


def main():
    ports = {
        "RightHand": 8087,
        "LeftHand": 8110,
        "Buttons": 8095,
    }

    sockets = {}
    for name, port in ports.items():
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("0.0.0.0", port))
        sock.setblocking(False)
        sockets[name] = sock
        print(f"[OK] Bound UDP {name} on port {port}")

    print("\nWaiting for data from Quest 3 NeroVR app...")
    print("Make sure Quest 3 is on the same Wi-Fi and the app target IP is this PC.\n")

    last_print = {name: 0 for name in ports}
    print_interval = 0.5  # seconds

    try:
        while True:
            for name, sock in sockets.items():
                latest = None
                while True:
                    try:
                        data, addr = sock.recvfrom(1024)
                        latest = data.decode("utf-8", errors="replace").strip()
                    except BlockingIOError:
                        break

                if latest and time.time() - last_print[name] > print_interval:
                    last_print[name] = time.time()
                    if latest.startswith("right:") or latest.startswith("left:"):
                        try:
                            side, vals = latest.split(":", 1)
                            px, py, pz, qx, qy, qz, qw = map(float, vals.split(","))
                            print(
                                f"[{name}] {side}: pos=({px:+.3f}, {py:+.3f}, {pz:+.3f})  "
                                f"quat=({qx:+.3f}, {qy:+.3f}, {qz:+.3f}, {qw:+.3f})"
                            )
                        except Exception as e:
                            print(f"[{name}] Parse error: {e} | raw: {latest[:60]}")
                    elif latest.startswith("btn:"):
                        print(f"[{name}] Buttons: {latest}")
                    elif latest.startswith("event:"):
                        print(f"[{name}] Event: {latest}")
                    else:
                        print(f"[{name}] Raw: {latest[:100]}")

            time.sleep(0.005)

    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        for sock in sockets.values():
            sock.close()


if __name__ == "__main__":
    main()
