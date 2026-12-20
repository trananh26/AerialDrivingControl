"""RBF-ADRC: ADRC + mạng RBF thích nghi bù phần nhiễu ESO còn ước lượng sót.

ESO chỉ theo kịp nhiễu có tần số dưới ω_o; phần dư (nhiễu nhanh, sai lệch mô hình phụ
thuộc trạng thái) làm sai số bám còn lại. Mạng RBF học phần dư đó theo mặt trượt:
    a_des = (luật ADRC) − f̂_RBF,        f̂_RBF = Ŵᵀh(e_p, e_v)
    s = e_v + λ e_p,                     Ŵ̇ = −Γ h s − σΓŴ
Vòng tư thế tương tự với s_a = −ω + λ_a e_Θ.

Hệ số quên σ lớn (0,5, so với 0,01 của RBF-SMC): phần nhiễu chậm đã có ESO gánh, RBF
chỉ nên giữ phần thay đổi nhanh; σ nhỏ hoặc Γ lớn làm Ŵ trôi dần và tranh với ESO.
Offline (lý tưởng / có nhiễu, RMS mm): Γ 0,5 σ 0,01 → 25,0 / 37,7; Γ 0,2 σ 0,5 → 7,0 / 44,2.
Đã thử và bỏ: dạy RBF bằng sai số dự báo ESO (y − z₁): cùng tích phân một tín hiệu
với z₂ nên dao động (offline RMS 46–190 mm so với 8 mm của ADRC).
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from ..adrc.controller import ADRCController, ADRCGains
from ..common.flight import FlightLimits
from ..common.model import AtmoModel
from ..common.rbf import AdaptiveRBF


@dataclass
class RBFADRCGains(ADRCGains):
    lam: np.ndarray = field(default_factory=lambda: np.array([1.0, 1.0, 1.5]))
    lam_a: np.ndarray = field(default_factory=lambda: np.array([6.0, 6.0, 3.0]))
    gamma: float = 0.2
    gamma_a: float = 5.0
    sigma: float = 0.5


class RBFADRCController(ADRCController):
    NAME = "rbf_adrc"

    def __init__(self, model: AtmoModel, gains: RBFADRCGains | None = None,
                 limits: FlightLimits | None = None):
        super().__init__(model, gains or RBFADRCGains(), limits)
        g = self.g
        self.nn_p = AdaptiveRBF(3, e_n=0.5, de_n=1.0, gamma=g.gamma, sigma=g.sigma, w_max=2.0)
        self.nn_a = AdaptiveRBF(3, e_n=0.2, de_n=1.0, gamma=g.gamma_a, sigma=g.sigma, w_max=10.0)

    def reset(self):
        super().reset()
        self.nn_p.reset()
        self.nn_a.reset()

    def extra_comp_pos(self, e_p, e_v, dt, freeze):
        f = self.nn_p.output(e_p, e_v)
        self.nn_p.adapt(e_v + self.g.lam * e_p, dt, self.integrate, freeze)
        return f

    def extra_comp_att(self, e_att, omega, dt, freeze):
        f = self.nn_a.output(e_att, -omega)
        self.nn_a.adapt(-omega + self.g.lam_a * e_att, dt, self.integrate, freeze)
        return f
