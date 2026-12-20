"""Quỹ đạo tham chiếu: đa thức bậc 5, hình số 8 (Gerono), tốc độ chạy đất.

Mọi quỹ đạo trả về (p, v, a) trong hệ thế giới ENU theo thời gian tương đối t.
"""
from __future__ import annotations

import math

import numpy as np


def quintic(t: float, T: float):
    """s(t), ṡ, s̈ của đa thức bậc 5 từ 0 tới 1 trong T giây (vận tốc, gia tốc 0 ở hai đầu)."""
    if T <= 0 or t >= T:
        return 1.0, 0.0, 0.0
    if t <= 0:
        return 0.0, 0.0, 0.0
    x = t / T
    s = 10 * x**3 - 15 * x**4 + 6 * x**5
    ds = (30 * x**2 - 60 * x**3 + 30 * x**4) / T
    dds = (60 * x - 180 * x**2 + 120 * x**3) / T**2
    return s, ds, dds


class Quintic:
    """Đoạn thẳng p0 → p1 (vector hoặc vô hướng) theo đa thức bậc 5."""

    def __init__(self, p0, p1, T: float):
        self.p0 = np.asarray(p0, dtype=float)
        self.d = np.asarray(p1, dtype=float) - self.p0
        self.T = T

    def __call__(self, t: float):
        s, ds, dds = quintic(t, self.T)
        return self.p0 + s * self.d, ds * self.d, dds * self.d


def peak_rate_time(delta: float, rate_max: float, T_min: float = 0.5) -> float:
    """T nhỏ nhất để đa thức bậc 5 đi Δ với tốc độ đỉnh (1,875·Δ/T) ≤ rate_max."""
    return max(T_min, 1.875 * abs(delta) / rate_max)


class Hold:
    def __init__(self, p, T: float):
        self.p = np.asarray(p, dtype=float)
        self.T = T

    def __call__(self, t: float):
        return self.p.copy(), np.zeros(3), np.zeros(3)


class Lemniscate:
    """Hình số 8 Gerono quanh tâm c ở độ cao c[2]:
        x = c_x + A sin ϑ,   y = c_y + B sin ϑ cos ϑ,   ϑ: 0 → 2π trong T giây.
    ϑ̇ tăng/giảm mượt trong T_ramp ở hai đầu nên vận tốc nối liền với đoạn treo."""

    def __init__(self, c, A: float, B: float, T: float, T_ramp: float = 3.0):
        self.c = np.asarray(c, dtype=float)
        self.A, self.B, self.T, self.Tr = A, B, T, T_ramp
        # ϑ̇ = w·g(t) với g hình thang mượt; chọn w để ∫ = 2π
        self.w = 2 * math.pi / (T - T_ramp)

    def _theta(self, t):
        T, Tr, w = self.T, self.Tr, self.w
        t = min(max(t, 0.0), T)

        def ramp_int(tau):      # ∫₀^τ s(x/Tr)dx với s là quintic
            x = tau / Tr
            return Tr * (2.5 * x**4 - 3 * x**5 + x**6)

        if t < Tr:
            s, ds, _ = quintic(t, Tr)
            return w * ramp_int(t), w * s, w * ds
        if t <= T - Tr:
            return w * (ramp_int(Tr) + (t - Tr)), w, 0.0
        s, ds, _ = quintic(T - t, Tr)
        th = 2 * math.pi - w * ramp_int(T - t)
        return th, w * s, -w * ds

    def __call__(self, t: float):
        th, dth, ddth = self._theta(t)
        A, B = self.A, self.B
        s, c = math.sin(th), math.cos(th)
        s2, c2 = math.sin(2 * th), math.cos(2 * th)
        p = self.c + np.array([A * s, 0.5 * B * s2, 0.0])
        dp_dth = np.array([A * c, B * c2, 0.0])
        d2p_dth2 = np.array([-A * s, -2 * B * s2, 0.0])
        return p, dp_dth * dth, d2p_dth2 * dth**2 + dp_dth * ddth


class Sequence:
    """Chuỗi đoạn nối tiếp; mỗi đoạn là callable(t) và có thuộc tính T."""

    def __init__(self, segments):
        self.segs = list(segments)
        self.T = sum(s.T for s in self.segs)

    def __call__(self, t: float):
        for s in self.segs:
            if t < s.T:
                return s(t)
            t -= s.T
        last = self.segs[-1]
        p, _, _ = last(last.T)
        return p, np.zeros(3), np.zeros(3)


class SpeedProfile:
    """Lịch tốc độ chạy đất hình thang (tăng tốc – đều – giảm tốc) cho quãng đường L.

    yaw_rate = v / R nếu R hữu hạn (chạy vòng tròn, R > 0 rẽ trái)."""

    def __init__(self, L: float, v_max: float, a_max: float, R: float = math.inf):
        self.R = R
        t_a = v_max / a_max
        if a_max * t_a**2 > L:          # không kịp đạt v_max
            t_a = math.sqrt(L / a_max)
            v_max = a_max * t_a
        self.v_max, self.t_a = v_max, t_a
        self.t_c = (L - v_max * t_a) / v_max
        self.T = 2 * t_a + self.t_c

    def __call__(self, t: float):
        if t <= 0 or t >= self.T:
            v = 0.0
        elif t < self.t_a:
            v = self.v_max * quintic(t, self.t_a)[0]
        elif t < self.t_a + self.t_c:
            v = self.v_max
        else:
            v = self.v_max * quintic(self.T - t, self.t_a)[0]
        w = v / self.R if math.isfinite(self.R) else 0.0
        return v, w
