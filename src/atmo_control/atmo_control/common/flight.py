"""Khung điều khiển bay tầng vị trí – tư thế, dùng chung cho mọi luật (báo cáo 4.4.1).

    vòng ngoài (luật riêng) : e_p, e_v           → a_des        (hệ thế giới)
    a_des → T_Σ, Θ_d        : f = a_des + g·e₃,  T_Σ = m·f·(R e₃)
                              ϕ_d = asin((f_x sinψ − f_y cosψ)/|f|)
                              θ_d = atan2(f_x cosψ + f_y sinψ, f_z)
    vòng trong (luật riêng) : e_Θ = Θ_d − Θ, ω  → ω̇_d
    mô-men                  : τ_d = I_G(φ)·ω̇_d + ω × I_G(φ)·ω
    phân bổ theo φ          : B_u(φ)·u = [T_Σ; τ_d]

Mỗi bộ điều khiển (pid/, smc/, adrc/, …) chỉ cài position_law(), attitude_law()
và nếu cần applied() (cập nhật bộ quan sát bằng lệnh đã chặn).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .allocation import AllocResult, allocate
from .geometry import wrap_pi
from .model import AtmoModel

G = 9.81


@dataclass
class State:
    p: np.ndarray        # vị trí gốc O (ENU)
    v: np.ndarray        # vận tốc (ENU)
    R: np.ndarray        # thân → thế giới
    euler: np.ndarray    # (roll, pitch, yaw)
    omega: np.ndarray    # vận tốc góc thân (FLU)
    phi: float           # góc gập đo được


@dataclass
class Reference:
    p: np.ndarray
    v: np.ndarray = field(default_factory=lambda: np.zeros(3))
    a: np.ndarray = field(default_factory=lambda: np.zeros(3))
    yaw: float = 0.0


@dataclass
class FlightLimits:
    a_xy: float = 4.0        # m/s², chặn a_des ngang
    a_z: float = 6.0         # m/s², chặn a_des đứng
    tilt: float = 0.44       # rad, chặn ϕ_d, θ_d


@dataclass
class FlightOutput:
    thrust: float
    tau: np.ndarray
    att_d: np.ndarray        # (ϕ_d, θ_d, ψ_d)
    a_des: np.ndarray
    alloc: AllocResult


class CascadeController:
    NAME = "base"

    def __init__(self, model: AtmoModel, limits: FlightLimits | None = None):
        self.model = model
        self.lim = limits or FlightLimits()
        self.integrate = False      # chỉ tích phân khi đang bay
        self._last_alloc = AllocResult(np.zeros(4))

    # ── luật riêng của từng bộ điều khiển ──
    def reset(self) -> None:
        raise NotImplementedError

    def position_law(self, e_p, e_v, a_r, dt: float, freeze, x: State) -> np.ndarray:
        """→ a_des (hệ thế giới). x: trạng thái đo (cho bộ quan sát)."""
        raise NotImplementedError

    def attitude_law(self, e_att, omega, dt: float, freeze, x: State) -> np.ndarray:
        """→ ω̇_d (hệ thân)."""
        raise NotImplementedError

    def applied(self, a_des: np.ndarray, wdot: np.ndarray, alloc: AllocResult, dt: float) -> None:
        """Gọi sau mỗi chu kỳ với lệnh đã chặn thực sự áp dụng (cho ESO, mạng thích nghi)."""

    # ── phần dùng chung ──
    def update(self, x: State, r: Reference, dt: float) -> FlightOutput:
        lim, prev = self.lim, self._last_alloc
        e_p = r.p - x.p
        e_v = r.v - x.v
        freeze_p = np.array([prev.att_limited, prev.att_limited, prev.thrust_limited])
        a_des = self.position_law(e_p, e_v, r.a, dt, freeze_p, x)
        a_des = np.array([np.clip(a_des[0], -lim.a_xy, lim.a_xy),
                          np.clip(a_des[1], -lim.a_xy, lim.a_xy),
                          np.clip(a_des[2], -lim.a_z, lim.a_z)])
        f = a_des + np.array([0.0, 0.0, G])
        cfg = self.model.config(x.phi)
        thrust = cfg.m * max(float(f @ x.R[:, 2]), 0.0)
        psi = r.yaw
        fn = float(np.linalg.norm(f))
        roll_d = math.asin(np.clip((f[0] * math.sin(psi) - f[1] * math.cos(psi)) / fn, -1, 1))
        pitch_d = math.atan2(f[0] * math.cos(psi) + f[1] * math.sin(psi), f[2])
        att_d = np.array([np.clip(roll_d, -lim.tilt, lim.tilt),
                          np.clip(pitch_d, -lim.tilt, lim.tilt), psi])
        e_att = att_d - x.euler
        e_att[2] = wrap_pi(e_att[2])
        freeze_a = np.array([prev.att_limited, prev.att_limited, prev.yaw_limited])
        wdot = self.attitude_law(e_att, x.omega, dt, freeze_a, x)
        I = cfg.inertia
        tau = I @ wdot + np.cross(x.omega, I @ x.omega)
        alloc = allocate(cfg, thrust, tau)
        self._last_alloc = alloc
        self.applied(a_des, wdot, alloc, dt)
        return FlightOutput(thrust, tau, att_d, a_des, alloc)


class Integrator:
    """Tích phân có chặn, dừng theo trục khi bị bão hòa hoặc khi không bay."""

    def __init__(self, n: int, limit):
        self.x = np.zeros(n)
        self.limit = np.broadcast_to(np.asarray(limit, dtype=float), (n,)).copy()

    def reset(self):
        self.x[:] = 0.0

    def step(self, e, dt: float, enable: bool, freeze=None):
        if enable:
            de = np.asarray(e, dtype=float) * dt
            if freeze is not None:
                de = np.where(freeze, 0.0, de)
            self.x = np.clip(self.x + de, -self.limit, self.limit)
        return self.x
