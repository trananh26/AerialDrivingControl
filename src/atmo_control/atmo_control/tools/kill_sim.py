#!/usr/bin/env python3
"""Tắt sạch mô phỏng robot bay–chạy, kể cả tiến trình còn sót của các lần trước.

    ros2 run atmo_control kill_sim

Ctrl+C launch thường tắt hết, nhưng nếu terminal bị đóng ngang hoặc launch bị treo thì
Gazebo, ArduPilot SITL, MAVProxy, MAVROS, bridge, relay TF… có thể còn chạy ngầm, làm lần
chạy sau lỗi (trùng cổng, trùng TF, MAVROS nhận tin lẫn lộn). Gửi SIGINT, chờ 3 s,
còn thì SIGKILL.
"""
import os
import signal
import subprocess
import time

PATTERNS = [
    "gz sim", "arducopter", "mavproxy.py", "mavros_node", "ros_gz_bridge/parameter_bridge",
    "ros_gz_sim/create", "topic_tools/relay", "topic_tools/throttle",
    "robot_state_publisher", "atmo_morph_drive", "atmo_mission", "atmo_viz", "atmo_rviz",
    "ros2 launch atmo_robot", "ros2 launch atmo_control", "ros2 launch ardupilot_gz_bringup",
]


def find():
    me = {os.getpid(), os.getppid()}
    out = {}
    for pat in PATTERNS:
        r = subprocess.run(["pgrep", "-f", "--", pat], capture_output=True, text=True)
        for s in r.stdout.split():
            pid = int(s)
            if pid in me:
                continue
            try:
                with open(f"/proc/{pid}/cmdline", "rb") as f:
                    cmd = f.read().replace(b"\0", b" ").decode(errors="replace").strip()
            except OSError:
                continue
            if "kill_sim" in cmd or cmd.startswith(("pgrep", "bash -c", "/bin/bash -c")):
                continue
            out[pid] = cmd
    return out


def send(pids, sig):
    for pid in pids:
        try:
            os.kill(pid, sig)
        except ProcessLookupError:
            pass


def main():
    procs = find()
    if not procs:
        print("Không có tiến trình mô phỏng nào đang chạy.")
        return
    print(f"Tắt {len(procs)} tiến trình:")
    for pid, cmd in sorted(procs.items()):
        print(f"  {pid:>7}  {cmd[:100]}")
    send(procs, signal.SIGINT)
    for _ in range(30):
        time.sleep(0.1)
        if not find():
            break
    left = find()
    if left:
        send(left, signal.SIGKILL)
        time.sleep(0.5)
    left = find()
    print("Đã tắt sạch." if not left else f"Còn {len(left)} tiến trình, chạy lại lệnh này.")


if __name__ == "__main__":
    main()
