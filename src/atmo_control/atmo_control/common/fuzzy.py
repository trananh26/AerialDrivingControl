"""Suy luận mờ Sugeno bậc 0, hai đầu vào, dùng để chỉnh độ lợi (fuzzy-ADRC, fuzzy-SMC).

Đầu vào là độ lớn đã chuẩn hóa x₁ = |a|/a_n, x₂ = |b|/b_n ∈ [0, ∞).
Ba tập mờ tam giác Nhỏ (S), Vừa (M), Lớn (B) đặt tại 0; 0,5; 1 (B bão hòa khi x ≥ 1).
Bảng luật 3×3 cho hệ số nhân (singleton); đầu ra là trung bình có trọng số
    k = Σ μ_i(x₁)·μ_j(x₂)·K_ij / Σ μ_i(x₁)·μ_j(x₂).
"""
from __future__ import annotations

import numpy as np


def memberships(x):
    """μ_S, μ_M, μ_B của mảng x ≥ 0 (theo từng phần tử) → mảng (..., 3)."""
    x = np.clip(np.asarray(x, dtype=float), 0.0, 1.0)
    s = np.clip(1.0 - 2.0 * x, 0.0, 1.0)
    m = np.clip(1.0 - np.abs(2.0 * x - 1.0), 0.0, 1.0)
    b = np.clip(2.0 * x - 1.0, 0.0, 1.0)
    return np.stack([s, m, b], axis=-1)


class FuzzyGain:
    def __init__(self, table, a_n, b_n):
        self.K = np.asarray(table, dtype=float)       # 3×3: hàng |a| S,M,B; cột |b| S,M,B
        self.a_n = np.asarray(a_n, dtype=float)
        self.b_n = np.asarray(b_n, dtype=float)

    def __call__(self, a, b):
        ma = memberships(np.abs(a) / self.a_n)        # (n, 3)
        mb = memberships(np.abs(b) / self.b_n)
        w = ma[..., :, None] * mb[..., None, :]       # (n, 3, 3)
        return (w * self.K).sum(axis=(-2, -1)) / np.maximum(w.sum(axis=(-2, -1)), 1e-9)
