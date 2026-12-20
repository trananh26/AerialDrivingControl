"""Phân bổ [T_Σ; τ] → lệnh 4 cánh u ∈ [0, 1] theo B_u(φ), và u → PWM.

Khi không đủ lực: giữ lực đẩy tổng, rồi roll/pitch; yaw bị cắt trước
(giống thứ tự ưu tiên của ArduPilot). Trả về cờ bão hòa để dừng tích phân.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .model import Config


@dataclass
class AllocResult:
    u: np.ndarray                 # 4 lệnh chuẩn hóa u_i = Ω_i²/Ω_max²
    thrust_limited: bool = False  # không giữ được lực đẩy tổng
    att_limited: bool = False     # phải cắt roll/pitch
    yaw_limited: bool = False     # phải cắt yaw


def _max_scale(base: np.ndarray, d: np.ndarray, lo=0.0, hi=1.0) -> float:
    """α lớn nhất trong [0, 1] sao cho lo ≤ base + α·d ≤ hi."""
    a = 1.0
    for b, di in zip(base, d):
        if di > 1e-12:
            a = min(a, (hi - b) / di)
        elif di < -1e-12:
            a = min(a, (lo - b) / di)
    return max(0.0, a)


def allocate(cfg: Config, thrust: float, tau) -> AllocResult:
    Binv = np.linalg.inv(cfg.B)
    tau = np.asarray(tau, dtype=float)
    u_T = Binv @ np.array([thrust, 0.0, 0.0, 0.0])
    u_rp = Binv @ np.array([0.0, tau[0], tau[1], 0.0])
    u_y = Binv @ np.array([0.0, 0.0, 0.0, tau[2]])
    res = AllocResult(np.zeros(4))
    if u_T.min() < 0 or u_T.max() > 1:
        res.thrust_limited = True
        u_T = np.clip(u_T, 0.0, 1.0)
    a_rp = _max_scale(u_T, u_rp)
    res.att_limited = a_rp < 1.0
    base = u_T + a_rp * u_rp
    a_y = _max_scale(base, u_y)
    res.yaw_limited = a_y < 1.0
    res.u = np.clip(base + a_y * u_y, 0.0, 1.0)
    return res


def u_to_pwm(u, pwm_min: float = 1100.0, pwm_max: float = 1900.0, kT_scale: float = 1.0):
    """ArduPilotPlugin / ESC: Ω tuyến tính theo PWM, lực đẩy ∝ Ω² ⇒ PWM ∝ √u.

    kT_scale = lực đẩy thật / lực đẩy mô hình (hiệu chỉnh khi treo)."""
    u = np.clip(np.asarray(u, dtype=float) / kT_scale, 0.0, 1.0)
    return pwm_min + (pwm_max - pwm_min) * np.sqrt(u)
