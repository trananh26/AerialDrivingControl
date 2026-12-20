"""Điều khiển trượt tầng (báo cáo mục 4.4.3).

    s   = e_v + Λ e_p,         a_des = a_r + Λ e_v + k s + η sat(s/Φ) − f̂
    s_a = −ω + Λ_a e_Θ,        ω̇_d   = −Λ_a ω + k_a s_a + η_a sat(s_a/Φ_a) − f̂_a

sat(·) thay sign(·) trong lớp biên Φ để tránh rung lệnh. SMC gốc: f̂ = 0 và η cố định.
Các biến thể chỉ ghi đè điểm móc:
    switch_gain_*  : η theo thời gian (fuzzy_smc/)
    disturbance_*  : f̂ (rbf_smc/)
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from ..common.flight import CascadeController, FlightLimits
from ..common.geometry import sat
from ..common.model import AtmoModel


@dataclass
class SMCGains:
    lam: np.ndarray = field(default_factory=lambda: np.array([1.5, 1.5, 2.0]))     # 1/s
    k: np.ndarray = field(default_factory=lambda: np.array([2.0, 2.0, 3.0]))       # 1/s
    eta: np.ndarray = field(default_factory=lambda: np.array([0.5, 0.5, 0.8]))     # m/s²
    phi_b: float = 0.1                                                             # m/s
    lam_a: np.ndarray = field(default_factory=lambda: np.array([6.0, 6.0, 3.0]))   # 1/s
    k_a: np.ndarray = field(default_factory=lambda: np.array([8.0, 8.0, 4.0]))     # 1/s
    eta_a: np.ndarray = field(default_factory=lambda: np.array([3.0, 3.0, 1.0]))   # rad/s²
    phi_a: float = 0.05                                                            # rad/s


class SMCController(CascadeController):
    NAME = "smc"

    def __init__(self, model: AtmoModel, gains: SMCGains | None = None,
                 limits: FlightLimits | None = None):
        super().__init__(model, limits)
        self.g = gains or SMCGains()
        self.s_pos = np.zeros(3)
        self.s_att = np.zeros(3)

    def reset(self):
        self.s_pos[:] = 0.0
        self.s_att[:] = 0.0

    # ── điểm móc cho biến thể ──
    def switch_gain_pos(self, s, dt):
        return self.g.eta

    def switch_gain_att(self, s, dt):
        return self.g.eta_a

    def disturbance_pos(self, e_p, e_v, s, dt, freeze):
        return 0.0

    def disturbance_att(self, e_att, omega, s, dt, freeze):
        return 0.0

    # ── luật ──
    def position_law(self, e_p, e_v, a_r, dt, freeze, x=None):
        g = self.g
        s = e_v + g.lam * e_p
        self.s_pos = s
        eta = self.switch_gain_pos(s, dt)
        f_hat = self.disturbance_pos(e_p, e_v, s, dt, freeze)
        return a_r + g.lam * e_v + g.k * s + eta * sat(s / g.phi_b) - f_hat

    def attitude_law(self, e_att, omega, dt, freeze, x=None):
        g = self.g
        s = -omega + g.lam_a * e_att
        self.s_att = s
        eta = self.switch_gain_att(s, dt)
        f_hat = self.disturbance_att(e_att, omega, s, dt, freeze)
        return -g.lam_a * omega + g.k_a * s + eta * sat(s / g.phi_a) - f_hat
