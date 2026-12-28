#!/usr/bin/env python3
"""Test logic chuyển hình thái (drone ↔ xe) của atmo_morph_drive, không cần chạy ROS.

Chạy: pytest src/atmo_robot/test
"""
import importlib.util
import math
import os

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("mavros_msgs")

_SCRIPT = os.path.join(os.path.dirname(__file__), "..", "scripts", "atmo_morph_drive.py")
_spec = importlib.util.spec_from_file_location("atmo_morph_drive", _SCRIPT)
md = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(md)

IN_AIR = md.IN_AIR


def _state(connected=True, armed=True):
    from mavros_msgs.msg import State
    st = State()
    st.connected, st.armed = connected, armed
    return st


def _node():
    return md.MorphDrive()


def _close(n):
    n.destroy_node()


@pytest.fixture(autouse=True, scope="session")
def _rclpy_context():
    import rclpy
    if not rclpy.ok():
        rclpy.init()
    yield


# ── confirmed_ground: chỉ gập khi thật sự ở đất ─────────────────────────────
@pytest.mark.parametrize("landed_state", [IN_AIR, md.TAKEOFF, md.LANDING])
def test_confirmed_ground_false_in_air_even_if_contact_says_ground(landed_state):
    n = _node()
    try:
        n.contact, n.t_contact = True, n.now()   # bộ điều khiển nói đã chạm
        n.fcu_state, n.landed = _state(), landed_state
        assert n.on_ground() is True            # on_ground vẫn tin contact
        assert n.confirmed_ground() is False    # nhưng chưa đáp hẳn
    finally:
        _close(n)


def test_confirmed_ground_true_on_ground():
    n = _node()
    try:
        n.contact, n.t_contact = True, n.now()
        n.fcu_state, n.landed = _state(armed=False), md.ON_GROUND
        assert n.confirmed_ground() is True
    finally:
        _close(n)


def test_confirmed_ground_false_when_armed_without_state():
    n = _node()
    try:
        n.contact, n.t_contact = None, -1e9
        n.fcu_state, n.landed = _state(armed=True), None
        assert n.confirmed_ground() is False
    finally:
        _close(n)


# ── on_phi_ref: chặn gập khi còn trên không, vẫn cho mở ─────────────────────
def test_fold_blocked_in_air():
    n = _node()
    try:
        n.fold.seg = (0.0, 0.0, -1e9, 1.0)
        n.unfold.seg = (0.0, 0.0, -1e9, 1.0)
        n.fcu_state, n.landed = _state(), IN_AIR
        n.contact, n.t_contact = None, -1e9
        n.on_phi_ref(md.Float64(data=math.pi / 2))   # lệnh gập khi đang bay
        assert n.fold.t0 == -1e9                     # không bắt đầu gập
    finally:
        _close(n)


def test_unfold_allowed_in_air():
    n = _node()
    try:
        n.fold.seg = (math.pi / 2, math.pi / 2, -1e9, 1.0)
        n.unfold.seg = (math.pi / 2, math.pi / 2, -1e9, 1.0)
        n.fcu_state, n.landed = _state(), IN_AIR
        n.on_phi_ref(md.Float64(data=0.0))           # mở bánh khi bay: luôn cho
        assert n.traj is n.unfold
        assert n.unfold.t0 != -1e9                   # đã khởi động quỹ đạo mở
    finally:
        _close(n)


def test_fold_allowed_on_ground():
    n = _node()
    try:
        n.fcu_state, n.landed = _state(armed=False), md.ON_GROUND
        n.contact, n.t_contact = True, n.now()
        n.on_phi_ref(md.Float64(data=math.pi / 2))
        assert n.traj is n.fold
        assert n.fold.goal == pytest.approx(math.pi / 2)
    finally:
        _close(n)


# ── FoldTrajectory: giữ đích khi gập, không giữ khi mở ──────────────────────
def test_fold_holds_unfold_releases():
    t = md.FoldTrajectory(0.0, math.pi / 4, hold=True)
    t.start(math.pi / 2, 0.0, None, False)
    T = t.seg[3]
    assert t(T + 1.0) == pytest.approx(math.pi / 2)   # gập: giữ đích

    u = md.FoldTrajectory(math.pi / 2, math.pi / 4, hold=False)
    u.start(0.0, 0.0, None, False)
    assert u(u.seg[3] + 1.0) == pytest.approx(0.0)    # mở: về đích rồi buông
