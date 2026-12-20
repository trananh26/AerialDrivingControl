"""Bộ quan sát trạng thái mở rộng (ESO) bậc 2, dùng cho họ ADRC.

Mỗi trục là hệ bậc một có nhiễu tổng:  ẏ = u + f,  đo được y
(y = vận tốc cho vòng vị trí, y = tốc độ góc thân cho vòng tư thế).

    ż₁ = z₂ + u + β₁(y − z₁)        β₁ = 2ω_o
    ż₂ = β₂(y − z₁)                 β₂ = ω_o²

z₂ ≈ f. Rời rạc Euler: cần β₁·dt < 1. freeze[i] = True giữ nguyên ẑ₂ trục i
(khi lệnh bị bão hòa, tránh ẑ₂ trôi).
"""
from __future__ import annotations

import numpy as np


class ESO2:
    def __init__(self, n: int, omega_o, f_max=np.inf):
        wo = np.broadcast_to(np.asarray(omega_o, dtype=float), (n,)).copy()
        self.b1, self.b2 = 2 * wo, wo**2
        self.f_max = np.broadcast_to(np.asarray(f_max, dtype=float), (n,)).copy()
        self.z1 = np.zeros(n)
        self.z2 = np.zeros(n)
        self.ready = False

    def reset(self, y=None):
        self.z1[:] = 0.0 if y is None else np.asarray(y, dtype=float)
        self.z2[:] = 0.0
        self.ready = y is not None

    def update(self, y, u, dt: float, freeze=None, enable: bool = True):
        y = np.asarray(y, dtype=float)
        if not self.ready:
            self.reset(y)
        e = y - self.z1
        self.z1 = self.z1 + dt * (self.z2 + np.asarray(u, dtype=float) + self.b1 * e)
        if enable:
            dz2 = dt * self.b2 * e
            if freeze is not None:
                dz2 = np.where(freeze, 0.0, dz2)
            self.z2 = np.clip(self.z2 + dz2, -self.f_max, self.f_max)
        return self.z2

    @property
    def f_hat(self):
        return self.z2
