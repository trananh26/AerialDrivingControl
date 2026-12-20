"""Fuzzy-ADRC: ADRC có k_p, k_d chỉnh trực tuyến bằng luật mờ theo |e| và |ė|.

    k_p = k_p0 · F_p(|e|, |ė|),   k_d = k_d0 · F_d(|e|, |ė|)

Luật (hàng |e| Nhỏ/Vừa/Lớn, cột |ė| Nhỏ/Vừa/Lớn):
    F_p: sai số lớn → tăng k_p để kéo về nhanh; đang lao nhanh → giảm k_p chống vọt lố.
    F_d: sai số nhỏ mà ė lớn → tăng k_d để hãm; sai số lớn → giảm k_d cho phản ứng nhanh.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from ..adrc.controller import ADRCController, ADRCGains
from ..common.flight import FlightLimits
from ..common.fuzzy import FuzzyGain
from ..common.model import AtmoModel

KP_TABLE = [[1.0, 0.9, 0.8],
            [1.2, 1.1, 1.0],
            [1.5, 1.4, 1.2]]
KD_TABLE = [[1.0, 1.15, 1.3],
            [0.9, 1.0, 1.15],
            [0.8, 0.9, 1.0]]


@dataclass
class FuzzyADRCGains(ADRCGains):
    e_n: np.ndarray = field(default_factory=lambda: np.array([0.5, 0.5, 0.3]))     # m
    de_n: np.ndarray = field(default_factory=lambda: np.array([1.0, 1.0, 0.6]))    # m/s
    ea_n: np.ndarray = field(default_factory=lambda: np.array([0.2, 0.2, 0.3]))    # rad
    dea_n: np.ndarray = field(default_factory=lambda: np.array([1.5, 1.5, 1.0]))   # rad/s


class FuzzyADRCController(ADRCController):
    NAME = "fuzzy_adrc"

    def __init__(self, model: AtmoModel, gains: FuzzyADRCGains | None = None,
                 limits: FlightLimits | None = None):
        super().__init__(model, gains or FuzzyADRCGains(), limits)
        g = self.g
        self.fp_p, self.fd_p = FuzzyGain(KP_TABLE, g.e_n, g.de_n), FuzzyGain(KD_TABLE, g.e_n, g.de_n)
        self.fp_a, self.fd_a = FuzzyGain(KP_TABLE, g.ea_n, g.dea_n), FuzzyGain(KD_TABLE, g.ea_n, g.dea_n)

    def gains_pos(self, e_p, e_v):
        return self.kp * self.fp_p(e_p, e_v), self.kd * self.fd_p(e_p, e_v)

    def gains_att(self, e_att, omega):
        return self.kpa * self.fp_a(e_att, omega), self.kda * self.fd_a(e_att, omega)
