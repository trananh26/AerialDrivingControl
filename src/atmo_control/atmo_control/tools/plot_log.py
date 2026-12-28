#!/usr/bin/env python3
"""Vẽ log của atmo_mission và in chỉ tiêu từng pha.

    ros2 run atmo_control plot_log                      # lần chạy mới nhất trong ~/AtmoLogs
    ros2 run atmo_control plot_log ~/AtmoLogs/pid_2026… # thư mục cụ thể
    ros2 run atmo_control plot_log --compare A B C      # so sánh nhiều lần chạy (pha bay)
    ros2 run atmo_control plot_log --list

Hình lưu cạnh log.csv (mission.png) hoặc ~/AtmoLogs/compare.png.
"""
from __future__ import annotations

import argparse
import csv
import glob
import math
import os

import numpy as np

LOG_ROOT = os.path.expanduser("~/AtmoLogs")
PHASE_COL = "phase"


def runs():
    return sorted(glob.glob(os.path.join(LOG_ROOT, "*", "log.csv")), key=os.path.getmtime)


def load(path):
    if os.path.isdir(path):
        path = os.path.join(path, "log.csv")
    with open(path) as f:
        r = csv.reader(f)
        hdr = next(r)
        rows = list(r)
    d = {h: np.array([row[i] for row in rows]) for i, h in enumerate(hdr)}
    for h in hdr:
        if h != PHASE_COL:
            d[h] = d[h].astype(float)
    d["_dir"] = os.path.dirname(path)
    d["_name"] = os.path.basename(os.path.dirname(path))
    for k in ("t", "x", "y", "z"):
        if k not in d:
            raise SystemExit(f"{path}: log thiếu cột '{k}' (log từ bản atmo_mission cũ?)")
    return d


def metrics(d):
    out = {}
    fly = d["phase"] == "FLY"
    if fly.any():
        e = np.stack([d["x_ref"] - d["x"], d["y_ref"] - d["y"], d["z_ref"] - d["z"]], 1)[fly]
        en = np.linalg.norm(e, axis=1)
        en = en[np.isfinite(en)]
        out["bay: RMS / max |e_p| [mm]"] = f"{1e3 * math.sqrt((en**2).mean()):.1f} / {1e3 * en.max():.1f}"
        # trên không: bỏ 1 s cuối (bánh đã chạm đất, tham chiếu vẫn đi xuống điểm ảo)
        tf = d["t"][fly]
        air = np.isfinite(e).all(1) & (tf < tf[-1] - 1.0)
        ea = np.linalg.norm(e[air], axis=1)
        out["trên không: RMS / max [mm]"] = f"{1e3 * math.sqrt((ea**2).mean()):.1f} / {1e3 * ea.max():.1f}"
        out["bay: roll / pitch max [°]"] = (f"{math.degrees(np.abs(d['roll'][fly]).max()):.1f} / "
                                           f"{math.degrees(np.abs(d['pitch'][fly]).max()):.1f}")
        u = np.stack([d[f"u{i}"] for i in range(1, 5)], 1)[fly]
        out["bay: u trung bình; bão hòa"] = f"{u.mean():.3f}; {100 * (u > 0.99).any(1).mean():.1f} %"
    for ph in ("DRIVE1", "DRIVE2"):
        m = d["phase"] == ph
        if m.any():
            ex = d["xg_ref"][m] - d["x"][m]
            ey = d["yg_ref"][m] - d["y"][m]
            yaw = d["yaw"][m]
            lat = -np.sin(yaw) * ex + np.cos(yaw) * ey
            out[f"{ph}: lệch ngang RMS / max [mm]"] = (f"{1e3 * math.sqrt((lat**2).mean()):.1f} / "
                                                     f"{1e3 * np.abs(lat).max():.1f}")
    return out


def plot_one(d):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    t = d["t"]
    fig, ax = plt.subplots(3, 2, figsize=(13, 11))
    ax[0, 0].plot(d["x"], d["y"], label="thực")
    ax[0, 0].plot(d["x_ref"], d["y_ref"], "k:", label="tham chiếu bay")
    ax[0, 0].plot(d["xg_ref"], d["yg_ref"], "g:", label="tham chiếu đất")
    ax[0, 0].set_aspect("equal")
    ax[0, 0].set_title("Quỹ đạo XY")
    ax[0, 1].plot(t, d["z"], label="z")
    ax[0, 1].plot(t, d["z_ref"], "k:", label="z_ref")
    ax[0, 1].set_title("Độ cao")
    for k, c in (("roll", "C0"), ("pitch", "C1")):
        ax[1, 0].plot(t, np.degrees(d[k]), c, label=k)
        ax[1, 0].plot(t, np.degrees(d[k + "_d"]), c + ":", label=k + "_d")
    ax[1, 0].set_title("Tư thế [°]")
    ax[1, 1].plot(t, np.degrees(d["phi"]))
    ax[1, 1].set_title("Góc gập φ [°]")
    for i in range(1, 5):
        ax[2, 0].plot(t, d[f"u{i}"], label=f"u{i}")
    ax[2, 0].set_title("Lệnh cánh u")
    ax[2, 1].plot(t, d["v_cmd"], label="v_cmd [m/s]")
    ax[2, 1].plot(t, d["w_cmd"], label="ω_cmd [rad/s]")
    ax[2, 1].set_title("Lệnh chạy đất")
    # tô nền theo pha
    colors = {"DRIVE1": "#d8f0d8", "DRIVE2": "#d8f0d8", "UNFOLD": "#eee", "FOLD": "#eee",
              "SPINUP": "#ead8f0", "FLY": "#d8e4f0", "LAND": "#f5e1cc"}
    ph = d["phase"]
    edges = [0] + [i for i in range(1, len(ph)) if ph[i] != ph[i - 1]] + [len(ph) - 1]
    for a in ax.flat[1:]:
        for i0, i1 in zip(edges[:-1], edges[1:]):
            a.axvspan(t[i0], t[i1], color=colors.get(ph[i0], "white"), lw=0)
    for a in ax.flat:
        a.grid(True)
        a.legend(fontsize=7)
    fig.suptitle(d["_name"])
    fig.tight_layout()
    fn = os.path.join(d["_dir"], "mission.png")
    fig.savefig(fn, dpi=110)
    return fn


def plot_compare(ds):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(13, 5))
    for d in ds:
        m = d["phase"] == "FLY"
        t = d["t"][m] - d["t"][m][0]
        e = np.linalg.norm(np.stack([d["x_ref"] - d["x"], d["y_ref"] - d["y"],
                                     d["z_ref"] - d["z"]], 1)[m], axis=1)
        ax[0].plot(d["x"][m], d["y"][m], label=d["_name"])
        ax[1].plot(t, 1e3 * e, label=d["_name"])
    d = ds[0]
    m = d["phase"] == "FLY"
    ax[0].plot(d["x_ref"][m], d["y_ref"][m], "k:", label="tham chiếu")
    ax[0].set_aspect("equal")
    ax[1].set_xlabel("t từ lúc rời đất [s]")
    ax[1].set_ylabel("|e_p| [mm]")
    for a in ax:
        a.grid(True)
        a.legend(fontsize=7)
    fig.tight_layout()
    fn = os.path.join(LOG_ROOT, "compare.png")
    fig.savefig(fn, dpi=110)
    return fn


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", nargs="?")
    ap.add_argument("--compare", nargs="+")
    ap.add_argument("--list", action="store_true")
    a = ap.parse_args(argv)
    if a.list:
        for i, r in enumerate(reversed(runs()), 1):
            print(i, os.path.dirname(r))
        return
    if a.compare:
        ds = [load(os.path.expanduser(p)) for p in a.compare]
        for d in ds:
            print(d["_name"])
            for k, v in metrics(d).items():
                print(f"   {k:<36} {v}")
        print("Đã lưu", plot_compare(ds))
        return
    path = os.path.expanduser(a.run) if a.run else (runs()[-1] if runs() else None)
    if not path:
        print("Không có log trong", LOG_ROOT)
        return
    d = load(path)
    print(d["_name"])
    for k, v in metrics(d).items():
        print(f"   {k:<36} {v}")
    print("Đã lưu", plot_one(d))


if __name__ == "__main__":
    main()
