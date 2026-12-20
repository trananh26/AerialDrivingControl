"""Tiện ích hình học dùng chung (hệ thế giới ENU, hệ thân FLU, giống MAVROS)."""
from __future__ import annotations

import math

import numpy as np


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def sat(x, lim=1.0):
    return np.clip(x, -lim, lim)


def quat_to_rot(w: float, x: float, y: float, z: float) -> np.ndarray:
    """Quaternion (thân → thế giới) → ma trận quay R."""
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def rot_to_euler(R: np.ndarray) -> np.ndarray:
    """R = Rz(ψ)·Ry(θ)·Rx(ϕ) → (ϕ roll, θ pitch, ψ yaw)."""
    roll = math.atan2(R[2, 1], R[2, 2])
    pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    yaw = math.atan2(R[1, 0], R[0, 0])
    return np.array([roll, pitch, yaw])


def euler_to_rot(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def axis_angle(axis, angle: float) -> np.ndarray:
    """Ma trận quay quanh trục đơn vị `axis` một góc `angle` (Rodrigues)."""
    k = np.asarray(axis, dtype=float)
    k = k / np.linalg.norm(k)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(angle) * K + (1 - math.cos(angle)) * K @ K


def rpy_to_rot(r: float, p: float, y: float) -> np.ndarray:
    """rpy của URDF (quay cố định X, rồi Y, rồi Z) → R."""
    return euler_to_rot(r, p, y)
