"""Fuzzy-SMC: SMC có độ lợi chuyển mạch η chỉnh bằng luật mờ theo |s| và |ṡ|.

    η = η₀ · F(|s|, |ṡ|)

Xa mặt trượt (|s| lớn) hoặc đang rời xa nhanh (|ṡ| lớn) → η lớn để kéo về;
gần mặt trượt → η nhỏ, giảm rung lệnh (chattering) mà không phải nới lớp biên Φ.
ṡ ước lượng bằng sai phân có lọc thông thấp.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from ..common.flight import FlightLimits
from ..common.fuzzy import FuzzyGain
from ..common.model import AtmoModel
from ..smc.controller import SMCController, SMCGains

ETA_TABLE = [[0.2, 0.4, 0.6],
             [0.6, 0.8, 1.0],
             [1.0, 1.3, 1.6]]


@dataclass
class FuzzySMCGains(SMCGains):
    s_n: np.ndarray = field(default_factory=lambda: np.array([0.5, 0.5, 0.4]))     # m/s
    ds_n: np.ndarray = field(default_factory=lambda: np.array([2.0, 2.0, 2.0]))    # m/s²
    sa_n: np.ndarray = field(default_factory=lambda: np.array([1.0, 1.0, 0.5]))    # rad/s
    dsa_n: np.ndarray = field(default_factory=lambda: np.array([10.0, 10.0, 5.0]))  # rad/s²
    tau_ds: float = 0.03        # s, hằng số lọc ṡ


class _Deriv:
    def __init__(self, tau):
        self.tau, self.prev, self.d = tau, None, 0.0

    def __call__(self, s, dt):
        s = np.asarray(s, dtype=float)
        if self.prev is None or dt <= 0:
            self.prev, self.d = s.copy(), np.zeros_like(s)
            return self.d
        raw = (s - self.prev) / dt
        self.prev = s.copy()
        a = dt / (self.tau + dt)
        self.d = self.d + a * (raw - self.d)
        return self.d


class FuzzySMCController(SMCController):
    NAME = "fuzzy_smc"

    def __init__(self, model: AtmoModel, gains: FuzzySMCGains | None = None,
                 limits: FlightLimits | None = None):
        super().__init__(model, gains or FuzzySMCGains(), limits)
        g = self.g
        self.f_pos = FuzzyGain(ETA_TABLE, g.s_n, g.ds_n)
        self.f_att = FuzzyGain(ETA_TABLE, g.sa_n, g.dsa_n)
        self.ds_pos = _Deriv(g.tau_ds)
        self.ds_att = _Deriv(g.tau_ds)

    def reset(self):
        super().reset()
        self.ds_pos = _Deriv(self.g.tau_ds)
        self.ds_att = _Deriv(self.g.tau_ds)

    def switch_gain_pos(self, s, dt):
        return self.g.eta * self.f_pos(s, self.ds_pos(s, dt))

    def switch_gain_att(self, s, dt):
        return self.g.eta_a * self.f_att(s, self.ds_att(s, dt))
