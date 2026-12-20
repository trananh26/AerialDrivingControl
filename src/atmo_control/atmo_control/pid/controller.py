"""PID tầng (báo cáo mục 4.4.2).

    a_des = a_r + K_p e_p + K_d e_v + K_i ∫e_p,   K_d = 3ω_n, K_p = 3ω_n², K_i = ω_n³
    ω̇_d   = ω_a² e_Θ − 2ζω_a ω + 0,2 ω_a² ∫e_Θ

Mỗi trục vị trí có đa thức đặc trưng (s + ω_n)³.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from ..common.flight import CascadeController, FlightLimits, Integrator
from ..common.model import AtmoModel


@dataclass
class PIDGains:
    wn: np.ndarray = field(default_factory=lambda: np.array([1.5, 1.5, 2.0]))   # rad/s (x, y, z)
    wa: np.ndarray = field(default_factory=lambda: np.array([8.0, 8.0, 4.0]))   # rad/s (roll, pitch, yaw)
    zeta: float = 0.9
    ki_att_ratio: float = 0.2
    i_pos_max: float = 0.5      # m·s
    i_att_max: float = 0.2      # rad·s


class PIDController(CascadeController):
    NAME = "pid"

    def __init__(self, model: AtmoModel, gains: PIDGains | None = None,
                 limits: FlightLimits | None = None):
        super().__init__(model, limits)
        self.g = gains or PIDGains()
        wn = self.g.wn
        self.kp, self.kd, self.ki = 3 * wn**2, 3 * wn, wn**3
        self.i_pos = Integrator(3, self.g.i_pos_max)
        self.i_att = Integrator(3, self.g.i_att_max)

    def reset(self):
        self.i_pos.reset()
        self.i_att.reset()

    def position_law(self, e_p, e_v, a_r, dt, freeze, x=None):
        i = self.i_pos.step(e_p, dt, self.integrate, freeze)
        return a_r + self.kp * e_p + self.kd * e_v + self.ki * i

    def attitude_law(self, e_att, omega, dt, freeze, x=None):
        wa, z = self.g.wa, self.g.zeta
        i = self.i_att.step(e_att, dt, self.integrate, freeze)
        return wa**2 * e_att - 2 * z * wa * omega + self.g.ki_att_ratio * wa**2 * i
