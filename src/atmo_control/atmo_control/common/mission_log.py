"""Ghi log nhiệm vụ: log.csv (mỗi chu kỳ một dòng) + info.txt, vào log_dir.

Node nhiệm vụ chỉ gọi MissionLog.append(...) và MissionLog.save(); cột do CỘT quy định
nên thứ tự cột luôn khớp giữa dòng dữ liệu và tiêu đề.
"""
from __future__ import annotations

import csv
import os
from datetime import datetime

# Thứ tự cột của log.csv (thứ tự dòng dữ liệu do append() nhận)
COT = ["t", "phase", "x", "y", "z", "vx", "vy", "vz", "x_ref", "y_ref", "z_ref",
       "roll", "pitch", "yaw", "roll_d", "pitch_d", "yaw_d", "p", "q", "r", "phi",
       "u1", "u2", "u3", "u4", "v_cmd", "w_cmd", "xg_ref", "yg_ref", "yawg_ref"]


class MissionLog:
    def __init__(self, log_dir: str, ctrl_name: str, z_ground: float = 0.0):
        self.dir = os.path.join(log_dir, f"{ctrl_name}_{datetime.now():%Y%m%d_%H%M%S}")
        self.ctrl_name = ctrl_name
        self.z_ground = z_ground
        self.abort_reason = ""
        self.max_gap = 0.0
        self.rows = []

    def append(self, t: float, phase: str, pos, vel, ref, euler, att_d, omega,
               phi: float, u, cmd, tracker_ref) -> None:
        self.rows.append([round(t, 3), phase, *pos, *vel, *ref, *euler, *att_d,
                          *omega, phi, *u, *cmd, *tracker_ref])

    def save(self) -> str | None:
        if not self.rows:
            return None
        os.makedirs(self.dir, exist_ok=True)
        with open(os.path.join(self.dir, "log.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(COT)
            w.writerows(self.rows)
        with open(os.path.join(self.dir, "info.txt"), "w") as f:
            f.write(f"controller={self.ctrl_name}\nz_ground={self.z_ground}\n"
                    f"abort={self.abort_reason}\nmax_pose_gap={self.max_gap:.3f}\n")
        return self.dir
