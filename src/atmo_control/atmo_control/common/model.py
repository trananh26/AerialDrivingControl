"""Mô hình robot bay–chạy phụ thuộc góc gập φ, đọc từ URDF của gói atmo_robot.

Đọc URDF nên bộ điều khiển luôn khớp với mô hình Gazebo (cùng sinh từ
gen_atmo_model.py) và với robot thật (URDF là mô tả robot). Tính theo φ:

- khối lượng m, tâm khối c(φ), quán tính I_G(φ) quanh tâm khối, trong hệ thân;
- vị trí r_i và trục lực đẩy n_i của 4 cánh;
- ma trận phân bổ B_u(φ) (báo cáo mục 4.4.1): cột i là [F_z; τ] do cánh i tạo ra
  khi u_i = 1, τ lấy quanh tâm khối:  F_i = k_T·n_i,
  τ_i = (r_i − c) × F_i − σ_i·k_M·k_T·n_i   (σ = +1 cánh quay CCW nhìn từ trên).

Hệ thân: gốc O ở tâm thân, x trước, y trái, z lên. φ = 0 bay, φ = π/2 chạy.
"""
from __future__ import annotations

import math
import os
import xml.etree.ElementTree as ET
from dataclasses import dataclass

import numpy as np

from .geometry import axis_angle, rpy_to_rot

FOLD_JOINTS = ("fold_left_joint", "fold_right_joint")
# Chiều quay cánh (+1 = CCW nhìn từ trên), trùng Quad-X của ArduPilot
SPIN = {1: +1, 2: +1, 3: -1, 4: -1}


def default_urdf_path() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("atmo_robot"), "urdf", "atmo.urdf")
    except Exception:  # chạy test ngoài ROS: lấy trong cây mã nguồn
        here = os.path.dirname(os.path.abspath(__file__))
        return os.path.normpath(os.path.join(here, "..", "..", "..", "atmo_robot", "urdf", "atmo.urdf"))


@dataclass
class Config:
    """Đại lượng của robot tại một góc gập φ (hệ thân)."""
    phi: float
    m: float
    com: np.ndarray            # c(φ)
    inertia: np.ndarray        # I_G(φ) quanh tâm khối
    rotor_pos: np.ndarray      # 4×3, r_i
    rotor_axis: np.ndarray     # 4×3, n_i (đơn vị)
    B: np.ndarray              # 4×4, [F_z; τx; τy; τz] theo u

    @property
    def u_hover(self) -> float:
        """Lệnh đều 4 cánh để treo: Σ F_z = m g."""
        return self.m * 9.81 / float(self.B[0].sum())


class AtmoModel:
    def __init__(self, urdf_path: str | None = None, kT: float = 13.0, kM: float = 0.013,
                 spin: dict | None = None):
        self.kT, self.kM = kT, kM
        self.spin = spin or SPIN
        root = ET.parse(urdf_path or default_urdf_path()).getroot()
        self.links = {}
        for L in root.findall("link"):
            ine = L.find("inertial")
            if ine is None:
                continue
            o = ine.find("origin")
            xyz = np.fromstring(o.get("xyz", "0 0 0"), sep=" ") if o is not None else np.zeros(3)
            rpy = np.fromstring(o.get("rpy", "0 0 0"), sep=" ") if o is not None else np.zeros(3)
            I = ine.find("inertia").attrib
            Im = np.array([[float(I["ixx"]), float(I["ixy"]), float(I["ixz"])],
                           [float(I["ixy"]), float(I["iyy"]), float(I["iyz"])],
                           [float(I["ixz"]), float(I["iyz"]), float(I["izz"])]])
            R = rpy_to_rot(*rpy)
            self.links[L.get("name")] = (float(ine.find("mass").get("value")), xyz, R @ Im @ R.T)
        self.joints = {}
        for J in root.findall("joint"):
            o = J.find("origin")
            a = J.find("axis")
            self.joints[J.find("child").get("link")] = dict(
                name=J.get("name"), type=J.get("type"), parent=J.find("parent").get("link"),
                xyz=np.fromstring(o.get("xyz", "0 0 0"), sep=" ") if o is not None else np.zeros(3),
                R=rpy_to_rot(*np.fromstring(o.get("rpy", "0 0 0"), sep=" ")) if o is not None else np.eye(3),
                axis=np.fromstring(a.get("xyz"), sep=" ") if a is not None else np.array([1.0, 0, 0]))
        self.m = sum(v[0] for v in self.links.values())
        self._cache = {}

    # ── động học thuận ──
    def _pose(self, link: str, q: dict):
        """(R, p) của khâu trong hệ base_link, khớp đặt theo q (tên khớp → góc)."""
        if link == "base_link":
            return np.eye(3), np.zeros(3)
        j = self.joints[link]
        Rp, pp = self._pose(j["parent"], q)
        R = Rp @ j["R"]
        p = pp + Rp @ j["xyz"]
        if j["type"] in ("revolute", "continuous") and j["name"] in q:
            R = R @ axis_angle(j["axis"], q[j["name"]])
        return R, p

    def config(self, phi: float) -> Config:
        key = round(float(phi), 4)
        if key in self._cache:
            return self._cache[key]
        q = {n: phi for n in FOLD_JOINTS}
        mass, mc, parts = 0.0, np.zeros(3), []
        for name, (m, xyz, Ic) in self.links.items():
            R, p = self._pose(name, q)
            c = p + R @ xyz
            parts.append((m, c, R @ Ic @ R.T))
            mass += m
            mc += m * c
        com = mc / mass
        I = np.zeros((3, 3))
        for m, c, Iw in parts:
            d = c - com
            I += Iw + m * (d @ d * np.eye(3) - np.outer(d, d))
        pos, ax = np.zeros((4, 3)), np.zeros((4, 3))
        B = np.zeros((4, 4))
        for i in range(1, 5):
            R, p = self._pose(f"rotor_{i}", q)
            n = R @ self.joints[f"rotor_{i}"]["axis"]
            n = n / np.linalg.norm(n)
            pos[i - 1], ax[i - 1] = p, n
            F = self.kT * n
            tau = np.cross(p - com, F) - self.spin[i] * self.kM * self.kT * n
            B[:, i - 1] = [F[2], *tau]
        cfg = Config(float(phi), mass, com, I, pos, ax, B)
        if len(self._cache) < 4096:
            self._cache[key] = cfg
        return cfg


def half_track(phi: float, a: float = 0.100, b: float = 0.090, Rw: float = 0.090) -> float:
    """Nửa vết bánh l_b(φ) = a + (b + R_w)·cos φ."""
    return a + (b + Rw) * math.cos(phi)


def ground_height(phi: float, b: float = 0.090, Rw: float = 0.090) -> float:
    """Độ cao gốc O khi đứng trên bánh: z_g(φ) = (b + R_w)·sin φ."""
    return (b + Rw) * math.sin(phi)
