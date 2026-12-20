"""Mạng RBF thích nghi xấp xỉ nhiễu theo từng trục (dùng cho RBF-SMC, RBF-ADRC).

Mỗi trục:  f̂ = Ŵᵀ h(ξ),  ξ = (e / e_n, ė / ė_n),  h_j = exp(−‖ξ − c_j‖² / 2b²)
với lưới tâm c_j đều trên [−1, 1]².

Luật cập nhật từ hàm Lyapunov V = s²/2 + W̃ᵀΓ⁻¹W̃/2 cho hệ ṡ = −k s − (f − f̂) − …:
    Ŵ̇ = −Γ·h·s − σ·Γ·Ŵ          (σ-modification giữ Ŵ bị chặn)
Ŵ còn bị chặn |Ŵ_j| ≤ w_max. Chỉ học khi đang bay và lệnh không bão hòa.
"""
from __future__ import annotations

import numpy as np


class AdaptiveRBF:
    def __init__(self, n_axes: int, e_n, de_n, grid: int = 5, width: float = 0.5,
                 gamma=1.0, sigma: float = 0.01, w_max: float = 5.0):
        self.n = n_axes
        g = np.linspace(-1.0, 1.0, grid)
        cx, cy = np.meshgrid(g, g)
        self.c = np.stack([cx.ravel(), cy.ravel()], axis=1)    # m×2
        self.b2 = 2.0 * width**2
        self.e_n = np.broadcast_to(np.asarray(e_n, dtype=float), (n_axes,)).copy()
        self.de_n = np.broadcast_to(np.asarray(de_n, dtype=float), (n_axes,)).copy()
        self.gamma = np.broadcast_to(np.asarray(gamma, dtype=float), (n_axes,)).copy()
        self.sigma, self.w_max = sigma, w_max
        self.W = np.zeros((n_axes, len(self.c)))
        self.h = np.zeros((n_axes, len(self.c)))

    def reset(self):
        self.W[:] = 0.0

    def output(self, e, de):
        xi = np.stack([np.clip(np.asarray(e) / self.e_n, -1.5, 1.5),
                       np.clip(np.asarray(de) / self.de_n, -1.5, 1.5)], axis=1)   # n×2
        d2 = ((xi[:, None, :] - self.c[None, :, :]) ** 2).sum(axis=2)
        self.h = np.exp(-d2 / self.b2)
        return (self.W * self.h).sum(axis=1)

    def adapt(self, s, dt: float, enable: bool = True, freeze=None):
        if not enable:
            return
        g = self.gamma[:, None]
        dW = dt * (-g * self.h * np.asarray(s)[:, None] - self.sigma * g * self.W)
        if freeze is not None:
            dW = np.where(np.asarray(freeze)[:, None], 0.0, dW)
        self.W = np.clip(self.W + dW, -self.w_max, self.w_max)
