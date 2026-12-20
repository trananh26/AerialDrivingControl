"""ADRC tuyến tính tầng (bộ quan sát ESO + luật PD bù nhiễu tổng).

Vòng vị trí, mỗi trục:   v̇ = a + f        ESO trên vận tốc đo v, đầu vào a_des đã chặn
    a_des = a_r + k_p e_p + k_d e_v − f̂,       k_p = ω_c², k_d = 2ω_c
Vòng tư thế, mỗi trục:   ω̇ = ω̇_d + f      ESO trên tốc độ góc thân ω
    ω̇_d  = k_pa e_Θ − k_da ω − f̂_a,           k_pa = ω_a², k_da = 2ζω_a

f̂ thay khâu tích phân: bù sai lệch khối lượng, lực đẩy, quán tính, gió, hiệu ứng
mặt đất và cả lực ngang do cánh nghiêng khi φ ≠ 0.
Các biến thể ghi đè điểm móc:
    gains_*        : k_p, k_d theo thời gian (fuzzy_adrc/)
    extra_comp_*   : bù thêm ngoài ESO (rbf_adrc/)
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from ..common.eso import ESO2
from ..common.flight import CascadeController, FlightLimits
from ..common.model import AtmoModel


@dataclass
class ADRCGains:
    wc: np.ndarray = field(default_factory=lambda: np.array([1.5, 1.5, 2.0]))     # rad/s
    wo: np.ndarray = field(default_factory=lambda: np.array([6.0, 6.0, 8.0]))     # rad/s
    wa: np.ndarray = field(default_factory=lambda: np.array([8.0, 8.0, 4.0]))     # rad/s
    zeta: float = 0.9
    wo_a: np.ndarray = field(default_factory=lambda: np.array([25.0, 25.0, 15.0]))
    f_max: float = 5.0           # m/s², chặn f̂ vị trí
    f_max_a: float = 30.0        # rad/s², chặn f̂ tư thế


class ADRCController(CascadeController):
    NAME = "adrc"

    def __init__(self, model: AtmoModel, gains: ADRCGains | None = None,
                 limits: FlightLimits | None = None):
        super().__init__(model, limits)
        self.g = gains or ADRCGains()
        self.eso_p = ESO2(3, self.g.wo, self.g.f_max)
        self.eso_a = ESO2(3, self.g.wo_a, self.g.f_max_a)
        self.kp, self.kd = self.g.wc**2, 2 * self.g.wc
        self.kpa, self.kda = self.g.wa**2, 2 * self.g.zeta * self.g.wa
        self._x = None
        self._freeze_p = np.zeros(3, bool)
        self._freeze_a = np.zeros(3, bool)

    def reset(self):
        self.eso_p.ready = False
        self.eso_a.ready = False

    # ── điểm móc ──
    def gains_pos(self, e_p, e_v):
        return self.kp, self.kd

    def gains_att(self, e_att, omega):
        return self.kpa, self.kda

    def extra_comp_pos(self, e_p, e_v, dt, freeze):
        return 0.0

    def extra_comp_att(self, e_att, omega, dt, freeze):
        return 0.0

    # ── luật ──
    def position_law(self, e_p, e_v, a_r, dt, freeze, x=None):
        self._x, self._freeze_p = x, freeze
        if not self.eso_p.ready and x is not None:
            self.eso_p.reset(x.v)
        kp, kd = self.gains_pos(e_p, e_v)
        return (a_r + kp * e_p + kd * e_v - self.eso_p.f_hat
                - self.extra_comp_pos(e_p, e_v, dt, freeze))

    def attitude_law(self, e_att, omega, dt, freeze, x=None):
        self._freeze_a = freeze
        if not self.eso_a.ready:
            self.eso_a.reset(omega)
        kpa, kda = self.gains_att(e_att, omega)
        return (kpa * e_att - kda * omega - self.eso_a.f_hat
                - self.extra_comp_att(e_att, omega, dt, freeze))

    def applied(self, a_des, wdot, alloc, dt):
        if self._x is None:
            return
        self.eso_p.update(self._x.v, a_des, dt, self._freeze_p, self.integrate)
        self.eso_a.update(self._x.omega, wdot, dt, self._freeze_a, self.integrate)
