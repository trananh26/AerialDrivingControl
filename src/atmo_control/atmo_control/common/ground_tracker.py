"""Bộ bám quỹ đạo mặt đất: Kanayama + khâu tích phân (báo cáo mục 4.1.12).

Tư thế tham chiếu tích phân từ lịch (v_r, ω_r):
    Ẋ_r = v_r cos ψ_r,  Ẏ_r = v_r sin ψ_r,  ψ̇_r = ω_r
Sai số trong hệ xe:
    [e_x; e_y] = R(−ψ)·[X_r − X; Y_r − Y],   e_ψ = ψ_r − ψ
Luật:
    v_cmd = v_r cos e_ψ + k_x e_x + k_ix ∫e_x
    ω_cmd = ω_r + v_r (k_y e_y + k_ψ sin e_ψ) + k_iy ∫e_y
Tích phân chỉ chạy khi v_r ≠ 0, chặn ±0,05 m·s, đặt lại mỗi lần vào chế độ chạy.

Vòng trong tốc độ quay (thêm so với báo cáo), khi có gyro r đo được:
    ω_out = ω_cmd + k_r (ω_cmd − r) + k_ir ∫(ω_cmd − r)
Kiểu lái skid-steer quay theo lệnh có quán tính (đo trên Gazebo: bậc 1, τ ≈ 0,3–0,4 s,
độ lợi ≈ 0,95, thay đổi theo ma sát). Không có vòng trong, vòng Kanayama phải đợi sai số
vị trí tích lũy mới phản ứng nên lượn sóng quanh quỹ đạo: SITL lệch ngang ~37 mm RMS
trên vòng tròn R = 1 m. Vòng trong bù ngay phần ω thiếu/thừa (offline: 22 → 4 mm, xem
doc/atmo_control.md mục 7). Đồng thời giảm k_iy 4 → 2 (k_iy lớn cùng quán tính gây dao động).

Đổi sang tốc độ bánh (kèm hệ số giãn vết χ) do node atmo_morph_drive làm.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .geometry import wrap_pi


@dataclass
class GroundGains:
    kx: float = 2.0
    kix: float = 1.0
    ky: float = 6.0
    kpsi: float = 4.0
    kiy: float = 2.0            # báo cáo: 4 (dao động khi có quán tính quay)
    i_max: float = 0.05
    kr: float = 1.0             # vòng trong tốc độ quay (0 = tắt)
    kir: float = 2.0
    ir_max: float = 0.5         # rad, chặn tích phân vòng trong
    v_max: float = 1.5
    w_max: float = 3.0


class GroundTracker:
    def __init__(self, gains: GroundGains | None = None):
        self.g = gains or GroundGains()
        self.ref = np.zeros(3)      # X_r, Y_r, ψ_r
        self.ix = self.iy = 0.0
        self.ir = 0.0
        self.err = np.zeros(3)

    def reset(self, x: float, y: float, yaw: float):
        self.ref = np.array([x, y, yaw], dtype=float)
        self.ix = self.iy = self.ir = 0.0

    def update(self, x: float, y: float, yaw: float, v_r: float, w_r: float, dt: float,
               r_meas: float | None = None):
        """r_meas: tốc độ quay đo từ gyro (rad/s); None = không dùng vòng trong."""
        g = self.g
        Xr, Yr, pr = self.ref
        self.ref = np.array([Xr + dt * v_r * math.cos(pr), Yr + dt * v_r * math.sin(pr),
                             wrap_pi(pr + dt * w_r)])
        Xr, Yr, pr = self.ref
        c, s = math.cos(yaw), math.sin(yaw)
        ex = c * (Xr - x) + s * (Yr - y)
        ey = -s * (Xr - x) + c * (Yr - y)
        ep = wrap_pi(pr - yaw)
        if abs(v_r) > 1e-6:
            self.ix = float(np.clip(self.ix + ex * dt, -g.i_max, g.i_max))
            self.iy = float(np.clip(self.iy + ey * dt, -g.i_max, g.i_max))
        v = v_r * math.cos(ep) + g.kx * ex + g.kix * self.ix
        w = w_r + v_r * (g.ky * ey + g.kpsi * math.sin(ep)) + g.kiy * self.iy
        if r_meas is not None and (g.kr > 0 or g.kir > 0):
            e_r = w - r_meas
            if abs(v_r) > 1e-6:
                self.ir = float(np.clip(self.ir + e_r * dt, -g.ir_max, g.ir_max))
            w = w + g.kr * e_r + g.kir * self.ir
        self.err = np.array([ex, ey, ep])
        return float(np.clip(v, -g.v_max, g.v_max)), float(np.clip(w, -g.w_max, g.w_max))
