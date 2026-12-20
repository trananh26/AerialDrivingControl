#!/usr/bin/env python3
"""Mô phỏng offline pha bay (thân cứng 6 bậc tự do, không cần ROS/Gazebo) để thử và
so sánh nhanh các bộ điều khiển trên cùng kịch bản.

    ros2 run atmo_control offline_sim                       # cả 7 bộ, có nhiễu
    ros2 run atmo_control offline_sim -c pid smc --ideal    # mô hình đúng, không nhiễu
    ros2 run atmo_control offline_sim --plot                # lưu hình vào ~/AtmoLogs/offline/

Kịch bản: treo ở 3 m, φ = 0 → bay hình số 8 (A = B = 2 m, 20 s) → hạ còn 1 m
đồng thời gập φ 0 → 0,87 rad. Nhiễu mặc định: khối lượng +10 %, lực đẩy −5 %,
gió 1 m/s² ngang kèm giật, trễ motor 30 ms, nhiễu đo, điều khiển 100 Hz trễ một chu kỳ.
Lực ngang do cánh nghiêng khi φ ≠ 0 được tính đủ (bộ điều khiển coi là nhiễu).
"""
from __future__ import annotations

import argparse
import math
import os

import numpy as np

from ..common.flight import Reference, State
from ..common.geometry import rot_to_euler
from ..common.model import AtmoModel
from ..common.trajectory import Hold, Lemniscate, Quintic, Sequence
from ..registry import CONTROLLERS, make_controller

G = 9.81


def scenario(h=3.0, A=2.0, T8=20.0):
    p0 = np.array([0.0, 0.0, h])
    pos = Sequence([Hold(p0, 3.0), Lemniscate(p0, A, A, T8), Hold(p0, 2.0),
                    Quintic(p0, [0.0, 0.0, 1.0], 8.0), Hold([0.0, 0.0, 1.0], 3.0)])
    t_fold = 3.0 + T8 + 2.0

    def phi_ref(t):
        return 0.87 * min(max((t - t_fold) / 8.0, 0.0), 1.0)
    return pos, phi_ref


def simulate(name: str, model: AtmoModel, ideal=False, T_end=None, seed=0, log=False):
    rng = np.random.default_rng(seed)
    pos, phi_ref = scenario()
    T_end = T_end or pos.T
    ctrl = make_controller(name, model)
    ctrl.integrate = True
    m_scale, kT_scale = (1.0, 1.0) if ideal else (1.10, 0.95)
    tau_m = 0.0 if ideal else 0.03
    dt_sim, dt_c = 0.001, 0.01
    m = model.m * m_scale
    p, v = np.array([0.0, 0.0, 3.0]), np.zeros(3)
    R, w = np.eye(3), np.zeros(3)
    phi = 0.0
    u_act = np.full(4, model.config(0).u_hover * m_scale / kT_scale)
    u_cmd = u_act.copy()
    u_next = u_cmd.copy()
    rows, errs = [], []
    n_c = int(round(dt_c / dt_sim))
    for k in range(int(T_end / dt_sim)):
        t = k * dt_sim
        if k % n_c == 0:
            u_cmd = u_next                         # trễ một chu kỳ điều khiển
            noise = 0.0 if ideal else 1.0
            x = State(p + noise * rng.normal(0, 0.01, 3), v + noise * rng.normal(0, 0.02, 3),
                      R, rot_to_euler(R), w + noise * rng.normal(0, 0.01, 3), phi)
            pr, vr, ar = pos(t)
            out = ctrl.update(x, Reference(pr, vr, ar, 0.0), dt_c)
            u_next = out.alloc.u
            errs.append(pr - p)
            if log:
                rows.append([t, *p, *pr, *rot_to_euler(R), phi, *out.alloc.u])
        # động học cơ cấu chấp hành
        u_act = u_act + (u_cmd - u_act) * (1.0 if tau_m == 0 else dt_sim / tau_m)
        phi += np.clip(phi_ref(t) - phi, -math.pi / 4 * dt_sim, math.pi / 4 * dt_sim)
        cfg = model.config(round(phi, 3))
        F = np.zeros(3)
        tau = np.zeros(3)
        for i in range(4):
            Fi = model.kT * kT_scale * u_act[i] * cfg.rotor_axis[i]
            F += Fi
            tau += np.cross(cfg.rotor_pos[i] - cfg.com, Fi) \
                - model.spin[i + 1] * model.kM * np.linalg.norm(Fi) * cfg.rotor_axis[i]
        wind = np.zeros(3) if ideal else np.array(
            [1.0 + 0.5 * math.sin(0.7 * t), 0.5 * math.sin(0.3 * t + 1), 0.0])
        acc = (R @ F) / m - np.array([0, 0, G]) + wind - 0.1 * v
        I = cfg.inertia * m_scale
        wdot = np.linalg.solve(I, tau - np.cross(w, I @ w))
        v = v + acc * dt_sim
        p = p + v * dt_sim
        w = w + wdot * dt_sim
        W = np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])
        R = R @ (np.eye(3) + W * dt_sim + 0.5 * W @ W * dt_sim**2)
        U, _, Vt = np.linalg.svd(R)
        R = U @ Vt
        if not np.all(np.isfinite(p)) or abs(p[2]) > 50:
            return dict(name=name, diverged=True, t=t)
    e = np.array(errs)
    n8 = (int(3.0 / dt_c), int(23.0 / dt_c))
    res = dict(name=name, diverged=False,
               rms=float(np.sqrt((e**2).sum(1).mean())), max=float(np.linalg.norm(e, axis=1).max()),
               rms8=float(np.sqrt((e[n8[0]:n8[1]]**2).sum(1).mean())),
               max_fold=float(np.linalg.norm(e[n8[1]:], axis=1).max()) if len(e) > n8[1] else math.nan)
    if log:
        res["log"] = np.array(rows)
    return res


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-c", "--controllers", nargs="+", default=list(CONTROLLERS))
    ap.add_argument("--ideal", action="store_true", help="mô hình đúng, không nhiễu")
    ap.add_argument("--plot", action="store_true")
    a = ap.parse_args(argv)
    model = AtmoModel()
    results = []
    print(f"{'bộ điều khiển':<12} {'RMS':>8} {'max':>8} {'RMS số 8':>9} {'max lúc gập':>12}   (mm)")
    for n in a.controllers:
        r = simulate(n, model, ideal=a.ideal, log=a.plot)
        results.append(r)
        if r["diverged"]:
            print(f"{n:<12} PHÂN KỲ ở t = {r['t']:.1f} s")
        else:
            print(f"{n:<12} {1e3 * r['rms']:8.1f} {1e3 * r['max']:8.1f} {1e3 * r['rms8']:9.1f} "
                  f"{1e3 * r['max_fold']:12.1f}")
    if a.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        out = os.path.expanduser("~/AtmoLogs/offline")
        os.makedirs(out, exist_ok=True)
        fig, ax = plt.subplots(2, 1, figsize=(9, 8))
        for r in results:
            if r["diverged"]:
                continue
            L = r["log"]
            ax[0].plot(L[:, 1], L[:, 2], label=r["name"])
            ax[1].plot(L[:, 0], 1e3 * np.linalg.norm(L[:, 1:4] - L[:, 4:7], axis=1), label=r["name"])
        L = results[0]["log"]
        ax[0].plot(L[:, 4], L[:, 5], "k:", label="tham chiếu")
        ax[0].set_aspect("equal")
        ax[0].set_xlabel("x [m]")
        ax[0].set_ylabel("y [m]")
        ax[1].set_xlabel("t [s]")
        ax[1].set_ylabel("|e_p| [mm]")
        for x in ax:
            x.grid(True)
            x.legend(fontsize=8)
        fn = os.path.join(out, "so_sanh.png")
        fig.tight_layout()
        fig.savefig(fn, dpi=120)
        print("Đã lưu", fn)


if __name__ == "__main__":
    main()
