#!/usr/bin/env python3
"""
Błąd odometrii (z prędkości kół i z enkoderów) względem odometrii robota
traktowanej jako wzorzec oraz jego zmiana w czasie.

Wejście: CSV z odometry.py. Wyjście: <plik>_error.csv oraz <plik>_error.png.
Użycie: python3 odometry_error.py plik.csv [okno_drogi_m]
"""
import csv
import sys
from pathlib import Path
import matplotlib.pyplot as plt

import numpy as np

SOURCES = {"vel": "prędkość kół", "enc": "enkodery"}


def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))


def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def align_to_reference(x, y, th, x0, y0, th0):
    c, s = np.cos(th0), np.sin(th0)
    dx, dy = x - x0, y - y0
    return c * dx + s * dy, -s * dx + c * dy, wrap(th - th0)


def errors(d, src, window_m):
    ref = align_to_reference(d["robot_x"], d["robot_y"], d["robot_theta"],
                             d["robot_x"][0], d["robot_y"][0], d["robot_theta"][0])
    est = align_to_reference(d[f"{src}_x"], d[f"{src}_y"], d[f"{src}_theta"],
                             d[f"{src}_x"][0], d[f"{src}_y"][0], d[f"{src}_theta"][0])
    t = d["time"] - d["time"][0]
    e_x, e_y = est[0] - ref[0], est[1] - ref[1]
    e_pos = np.hypot(e_x, e_y)
    e_th = wrap(est[2] - ref[2])

    s = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(ref[0]), np.diff(ref[1])))])
    rel = np.divide(e_pos, s, out=np.full_like(e_pos, np.nan), where=s > 0.05)
    drift = np.gradient(e_pos, t)  # tempo narastania błędu [m/s]

    win = np.full_like(e_pos, np.nan)
    for i in range(len(t)):
        j = np.searchsorted(s, s[i] - window_m, side="right") - 1
        if j >= 0 and s[i] - s[j] > 0:
            win[i] = np.hypot(e_x[i] - e_x[j], e_y[i] - e_y[j]) / (s[i] - s[j])
    return dict(t=t, s=s, e_x=e_x, e_y=e_y, e_pos=e_pos, e_th=e_th,
                rel=rel, drift=drift, win=win)


def summary(name, e):
    print(f"{name}: RMSE pozycji {np.sqrt(np.mean(e['e_pos']**2)):.3f} m, "
          f"max {e['e_pos'].max():.3f} m, końcowy {e['e_pos'][-1]:.3f} m | "
          f"kąt: RMSE {np.degrees(np.sqrt(np.mean(e['e_th']**2))):.2f}°, "
          f"końcowy {np.degrees(e['e_th'][-1]):.2f}° | "
          f"droga {e['s'][-1]:.2f} m, błąd końcowy/droga {100*e['e_pos'][-1]/e['s'][-1]:.1f}%")


def main():
    if len(sys.argv) < 2:
        sys.exit(f"Użycie: python3 {sys.argv[0]} plik.csv [okno_drogi_m]")
    path = Path(sys.argv[1])
    window_m = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0
    d = load(path)

    res = {src: errors(d, src, window_m) for src in SOURCES}
    for src, name in SOURCES.items():
        summary(name, res[src])

    out = path.with_name(path.stem + "_error.csv")
    cols = ["e_x", "e_y", "e_pos", "e_th", "rel", "drift", "win"]
    with open(out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["time", "path"] + [f"{src}_{c}" for src in SOURCES for c in cols])
        e0 = res["vel"]
        for i in range(len(e0["t"])):
            w.writerow([f"{e0['t'][i]:.3f}", f"{e0['s'][i]:.4f}"] +
                       [f"{res[src][c][i]:.5f}" for src in SOURCES for c in cols])
    print(f"Zapisano: {out}")

    fig, ax = plt.subplots(3, 1, figsize=(9, 11), sharex=True)
    for src, name in SOURCES.items():
        e = res[src]
        ax[0].plot(e["t"], e["e_pos"], label=name)
        ax[1].plot(e["t"], np.degrees(e["e_th"]), label=name)
        ax[2].plot(e["t"], e["drift"], label=name)
    ax[0].set_ylabel("błąd pozycji [m]")
    ax[1].set_ylabel("błąd kąta [°]")
    ax[2].set_ylabel("tempo dryftu [m/s]")
    for a in ax:
        a.grid(alpha=0.3)
        a.legend()
    fig.tight_layout()
    png = out.with_suffix(".png")
    fig.savefig(png, dpi=110)
    print(f"Zapisano: {png}")


if __name__ == "__main__":
    main()
