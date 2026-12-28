"""Mô hình robot bay–chạy phụ thuộc góc gập φ, đọc từ SDF của gói atmo_robot.

Đọc SDF (models/atmo_base/model.sdf) nên bộ điều khiển luôn khớp với mô hình
Gazebo và với robot thật (SDF là mô tả hình học/khối lượng dùng cho mô phỏng;
URDF chỉ còn cho TF/RViz/MATLAB). Tính theo φ:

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

G = 9.81                      # m/s², dùng chung cho cả gói (mô hình, điều khiển, mô phỏng)

FOLD_JOINTS = ("fold_left_joint", "fold_right_joint")
# Chiều quay cánh (+1 = CCW nhìn từ trên), trùng Quad-X của ArduPilot
SPIN = {1: +1, 2: +1, 3: -1, 4: -1}
N_ROTORS = 4
CACHE_MAX = 4096              # số cấu hình φ được nhớ


def default_model_path() -> str:
    """SDF cơ khí (atmo_base) — tầng không có <include> nên đọc trực tiếp được."""
    rel = os.path.join("models", "atmo_base", "model.sdf")
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("atmo_robot"), rel)
    except Exception:  # chạy test ngoài ROS: lấy trong cây mã nguồn
        here = os.path.dirname(os.path.abspath(__file__))
        return os.path.normpath(os.path.join(here, "..", "..", "..", "atmo_robot", rel))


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
        return self.m * G / float(self.B[0].sum())


# ── đọc mô hình (SDF của atmo_base) ─────────────────────────────────────────
def _vec(text, default="0 0 0") -> np.ndarray:
    """Vector số từ text; <pose> SDF có 6 phần tử nên lấy 3 phần đầu cho xyz."""
    return np.fromstring(text or default, sep=" ")[:3]



def _origin(parent) -> tuple[np.ndarray, np.ndarray]:
    """(xyz, R) của thẻ <origin> (URDF) hoặc <pose> (SDF), hoặc gốc tọa độ nếu thiếu."""
    o = parent.find("origin")
    if o is not None:
        return _vec(o.get("xyz")), rpy_to_rot(*_vec(o.get("rpy")))
    o = parent.find("pose")
    if o is None:
        return np.zeros(3), np.eye(3)
    v = np.fromstring(o.text or "", sep=" ")
    v = np.concatenate([v, np.zeros(6)])[:6] if v.size else np.zeros(6)
    return v[:3], rpy_to_rot(*v[3:])



def _inertia(el) -> np.ndarray:
    """Ma trận quán tính: thuộc tính (URDF) hoặc phần tử con (SDF)."""
    def val(k):
        return float(el.get(k) if el.get(k) is not None else el.find(k).text)
    I = {k: val(k) for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")}
    return np.array([[I["ixx"], I["ixy"], I["ixz"]],
                     [I["ixy"], I["iyy"], I["iyz"]],
                     [I["ixz"], I["iyz"], I["izz"]]])


def _parse_links(root) -> dict:
    """tên khâu → (khối lượng, tâm khối trong khâu, quán tính tại tâm khối)."""
    links = {}
    for L in root.findall("link"):
        ine = L.find("inertial")
        if ine is None:
            continue
        xyz, R = _origin(ine)
        Im = R @ _inertia(ine.find("inertia")) @ R.T
        mass_el = ine.find("mass")
        mass = float(mass_el.get("value") if mass_el.get("value") is not None else mass_el.text)
        links[L.get("name")] = (mass, xyz, Im)
    return links


def _child_name(J) -> str:
    """Tên khâu (con hoặc cha) của khớp: URDF <child link=…> hoặc SDF <child>text</child>."""
    c = J.get("link")
    return c if c is not None else (J.text or "").strip()


def _axis(a) -> np.ndarray:
    """Trục khớp: URDF <axis xyz="…"> hoặc SDF <axis><xyz>…</xyz></axis>."""
    if a is None:
        return np.array([1.0, 0, 0])
    return _vec(a.get("xyz") if a.get("xyz") is not None else a.findtext("xyz"), "1 0 0")



def _parse_joints(root, link_pose=None) -> dict:
    """tên khâu con → thông số khớp nối (cha, vị trí, hướng, trục).

    URDF ghi vị trí khớp ở <joint><origin>; SDF ghi ở <link><pose> (khớp không có
    pose riêng), nên khi khớp thiếu pose thì lấy pose của khâu con.
    """
    link_pose = link_pose or {}
    joints = {}
    for J in root.findall("joint"):
        child = _child_name(J.find("child"))
        if J.find("origin") is not None or J.find("pose") is not None:
            xyz, R = _origin(J)
        else:
            xyz, R = link_pose.get(child, (np.zeros(3), np.eye(3)))
        a = J.find("axis")
        joints[child] = dict(
            name=J.get("name"), type=J.get("type"), parent=_child_name(J.find("parent")),
            xyz=xyz, R=R, axis=_axis(a))
    return joints


def _combine(parts) -> tuple[float, np.ndarray, np.ndarray]:
    """Tổng (m, c, I) của các khâu (m, c, I_world) quanh tâm khối chung (định lý Steiner)."""
    mass = sum(m for m, _, _ in parts)
    com = sum((m * c for m, c, _ in parts), np.zeros(3)) / mass
    I = np.zeros((3, 3))
    for m, c, Iw in parts:
        d = c - com
        I += Iw + m * (d @ d * np.eye(3) - np.outer(d, d))
    return mass, com, I


class AtmoModel:
    def __init__(self, sdf_path: str | None = None, kT: float = 13.0, kM: float = 0.013,
                 spin: dict | None = None):
        self.kT, self.kM = kT, kM
        self.spin = spin or SPIN
        root = ET.parse(sdf_path or default_model_path()).getroot().find("model")
        self.links = _parse_links(root)
        self.joints = _parse_joints(root, {L.get("name"): _origin(L) for L in root.findall("link")})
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

    def _mass_properties(self, q: dict):
        """(m, c, I_G) của cả robot ở cấu hình q, trong hệ base_link."""
        parts = []
        for name, (m, xyz, Ic) in self.links.items():
            R, p = self._pose(name, q)
            parts.append((m, p + R @ xyz, R @ Ic @ R.T))
        return _combine(parts)

    def _rotors(self, q: dict, com: np.ndarray, mass: float):
        """(r_i, n_i, B_u) của 4 cánh ở cấu hình q quanh tâm khối com."""
        pos, ax = np.zeros((N_ROTORS, 3)), np.zeros((N_ROTORS, 3))
        B = np.zeros((4, 4))
        for i in range(1, N_ROTORS + 1):
            R, p = self._pose(f"rotor_{i}", q)
            n = R @ self.joints[f"rotor_{i}"]["axis"]
            n = n / np.linalg.norm(n)
            pos[i - 1], ax[i - 1] = p, n
            F = self.kT * n
            tau = np.cross(p - com, F) - self.spin[i] * self.kM * self.kT * n
            B[:, i - 1] = [F[2], *tau]
        return pos, ax, B

    def config(self, phi: float) -> Config:
        key = round(float(phi), 4)
        if key in self._cache:
            return self._cache[key]
        q = {n: phi for n in FOLD_JOINTS}
        mass, com, I = self._mass_properties(q)
        pos, ax, B = self._rotors(q, com, mass)
        cfg = Config(float(phi), mass, com, I, pos, ax, B)
        if len(self._cache) < CACHE_MAX:
            self._cache[key] = cfg
        return cfg


def half_track(phi: float, a: float = 0.100, b: float = 0.090, Rw: float = 0.090) -> float:
    """Nửa vết bánh l_b(φ) = a + (b + R_w)·cos φ."""
    return a + (b + Rw) * math.cos(phi)


def ground_height(phi: float, b: float = 0.090, Rw: float = 0.090) -> float:
    """Độ cao gốc O khi đứng trên bánh: z_g(φ) = (b + R_w)·sin φ."""
    return (b + Rw) * math.sin(phi)
