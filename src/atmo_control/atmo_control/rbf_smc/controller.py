"""RBF-SMC: SMC + mạng RBF thích nghi xấp xỉ nhiễu f.

Với v̇ = a + f và s = e_v + Λe_p:
    a_des = a_r + Λe_v + k s + η sat(s/Φ) − f̂,     f̂ = Ŵᵀh(e_p, e_v)
    ⇒ ṡ = −k s − η sat(s/Φ) − W̃ᵀh
    V = s²/2 + W̃ᵀΓ⁻¹W̃/2  ⇒  chọn Ŵ̇ = −Γ h s  thì  V̇ = −k s² − η|s|·… ≤ 0.
Vì f̂ gánh phần nhiễu lớn, η có thể đặt nhỏ hơn SMC gốc → ít rung lệnh hơn.
Vòng tư thế tương tự với s_a = −ω + Λ_a e_Θ.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from ..common.flight import FlightLimits
from ..common.model import AtmoModel
from ..common.rbf import AdaptiveRBF
from ..smc.controller import SMCController, SMCGains


@dataclass
class RBFSMCGains(SMCGains):
    eta: np.ndarray = field(default_factory=lambda: np.array([0.25, 0.25, 0.4]))
    eta_a: np.ndarray = field(default_factory=lambda: np.array([1.5, 1.5, 0.5]))
    gamma: float = 2.0
    gamma_a: float = 20.0


class RBFSMCController(SMCController):
    NAME = "rbf_smc"

    def __init__(self, model: AtmoModel, gains: RBFSMCGains | None = None,
                 limits: FlightLimits | None = None):
        super().__init__(model, gains or RBFSMCGains(), limits)
        g = self.g
        self.nn_p = AdaptiveRBF(3, e_n=0.5, de_n=1.0, gamma=g.gamma, w_max=3.0)
        self.nn_a = AdaptiveRBF(3, e_n=0.2, de_n=1.0, gamma=g.gamma_a, w_max=15.0)

    def reset(self):
        super().reset()
        self.nn_p.reset()
        self.nn_a.reset()

    def disturbance_pos(self, e_p, e_v, s, dt, freeze):
        f = self.nn_p.output(e_p, e_v)
        self.nn_p.adapt(s, dt, self.integrate, freeze)
        return f

    def disturbance_att(self, e_att, omega, s, dt, freeze):
        f = self.nn_a.output(e_att, -omega)
        self.nn_a.adapt(s, dt, self.integrate, freeze)
        return f
