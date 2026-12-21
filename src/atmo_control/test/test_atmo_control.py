"""Kiểm tra mô hình, phân bổ, quỹ đạo, bộ bám mặt đất và cả 7 bộ điều khiển (mô phỏng offline)."""
import math

import numpy as np
import pytest

from atmo_control.common.allocation import allocate, u_to_pwm
from atmo_control.common.fuzzy import FuzzyGain, memberships
from atmo_control.common.ground_tracker import GroundTracker
from atmo_control.common.model import AtmoModel, ground_height, half_track
from atmo_control.common.trajectory import Lemniscate, Quintic, SpeedProfile
from atmo_control.registry import CONTROLLERS
from atmo_control.tools.offline_sim import simulate


@pytest.fixture(scope="module")
def model():
    return AtmoModel()


def test_mass_and_hover(model):
    assert model.m == pytest.approx(2.022, abs=1e-3)
    assert model.config(0.0).u_hover == pytest.approx(0.381, abs=2e-3)
    # báo cáo 4.1.11: ở π/4 mức treo u ≈ 0,54
    assert model.config(math.pi / 4).u_hover == pytest.approx(0.54, abs=5e-3)


def test_rotor_geometry_matches_report(model):
    for deg in (0, 45, 70, 90):
        phi = math.radians(deg)
        c = model.config(phi)
        # cánh 3 (trước-trái), tay quay R_x(−φ) quanh khớp (0, a, 0), tay gập xuống:
        # tâm cánh = (c, a + b cos φ, −b sin φ) + z_prop·n,  n = (0, sin φ, cos φ)
        n = [0, math.sin(phi), math.cos(phi)]
        y = 0.1 + 0.09 * math.cos(phi) + 0.008 * n[1]
        z = -0.09 * math.sin(phi) + 0.008 * n[2]
        assert c.rotor_pos[2] == pytest.approx([0.14, y, z], abs=1e-6)
        assert c.rotor_axis[2] == pytest.approx(n, abs=1e-9)
        # cánh 1 (trước-phải) đối xứng qua mặt xz
        assert c.rotor_pos[0] == pytest.approx([0.14, -y, z], abs=1e-6)
    assert half_track(math.pi / 2) == pytest.approx(0.1)
    assert ground_height(math.pi / 2) == pytest.approx(0.18)


def test_allocation_exact_and_saturated(model):
    cfg = model.config(0.3)
    tau = np.array([0.05, -0.03, 0.01])
    T = cfg.m * 9.81
    r = allocate(cfg, T, tau)
    assert not (r.thrust_limited or r.att_limited or r.yaw_limited)
    assert cfg.B @ r.u == pytest.approx([T, *tau], abs=1e-9)
    big = allocate(cfg, T, [0.0, 0.0, 5.0])         # yaw quá lớn → cắt yaw, giữ lực đẩy
    assert big.yaw_limited and not big.thrust_limited
    assert (cfg.B @ big.u)[0] == pytest.approx(T, rel=1e-6)
    assert 0 <= big.u.min() and big.u.max() <= 1


def test_pwm_map():
    assert u_to_pwm([0, 1, 0.25, 0.0])[:3] == pytest.approx([1100, 1900, 1500])


def test_quintic_and_lemniscate():
    q = Quintic([0, 0, 0], [0, 0, 1], 2.0)
    assert q(1.0)[0][2] == pytest.approx(0.5)
    assert np.allclose(q(2.0)[1], 0)
    L = Lemniscate([1, 2, 3], 2.0, 2.0, 20.0)
    p_end, v_end, _ = L(20.0)
    assert p_end == pytest.approx([1, 2, 3], abs=1e-9)
    assert np.allclose(v_end, 0, atol=1e-9)
    # đạo hàm số khớp vận tốc giải tích
    t, h = 7.3, 1e-5
    assert (L(t + h)[0] - L(t - h)[0]) / (2 * h) == pytest.approx(L(t)[1], abs=1e-5)


def test_fuzzy_partition():
    for x in (0.0, 0.2, 0.5, 0.8, 1.0, 3.0):
        assert memberships(x).sum() == pytest.approx(1.0)
    f = FuzzyGain([[1, 1, 1], [1, 1, 1], [1, 1, 1]], 1.0, 1.0)
    assert f(np.array([0.3]), np.array([2.0])) == pytest.approx([1.0])


def test_ground_tracker_follows_circle():
    tr = GroundTracker()
    prof = SpeedProfile(2 * math.pi * 1.0, 0.5, 0.5, R=1.0)
    x = y = yaw = 0.0
    tr.reset(x, y, yaw)
    dt = 0.01
    lat = []
    for k in range(int((prof.T + 1) / dt)):
        v_r, w_r = prof(k * dt)
        v, w = tr.update(x, y, yaw, v_r, w_r, dt)
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += w * dt
        lat.append(abs(tr.err[1]))
    assert max(lat) < 0.01
    assert math.hypot(x, y) < 0.05          # về lại điểm đầu


@pytest.mark.parametrize("name", sorted(CONTROLLERS))
def test_controller_tracks_offline(name, model):
    r = simulate(name, model, ideal=True, T_end=20.0)
    assert not r["diverged"]
    assert r["rms"] < 0.05, r


def test_ground_tracker_inner_loop_with_yaw_lag():
    """Robot quay theo lệnh có quán tính (τ = 0,35 s, độ lợi 0,9, như đo trên Gazebo):
    vòng trong tốc độ quay (gyro) phải giữ lệch ngang trên vòng tròn nhỏ hơn hẳn khi không có."""
    from atmo_control.common.trajectory import SpeedProfile

    def run(use_gyro):
        tr = GroundTracker()
        prof = SpeedProfile(2 * math.pi, 0.5, 0.5, 1.0)
        x = y = psi = v = w = 0.0
        tr.reset(0.0, 0.0, 0.0)
        dt, lat = 0.01, []
        for k in range(int(prof.T / dt)):
            vr, wr = prof(k * dt)
            vc, wc = tr.update(x, y, psi, vr, wr, dt, r_meas=w if use_gyro else None)
            v += dt / 0.15 * (vc - v)
            w += dt / 0.35 * (0.9 * wc - w)
            x += dt * v * math.cos(psi)
            y += dt * v * math.sin(psi)
            psi += dt * w
            Xr, Yr, _ = tr.ref
            lat.append(-math.sin(psi) * (Xr - x) + math.cos(psi) * (Yr - y))
        return max(abs(e) for e in lat)

    with_gyro, without = run(True), run(False)
    assert with_gyro < 0.02
    assert with_gyro < 0.5 * without
