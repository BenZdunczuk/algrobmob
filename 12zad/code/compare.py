#!/usr/bin/env python3
"""
Porównanie 6 estymat pozycji robota zapisanych w rosbagu (offline):

  vel       - odometria z prędkości kół        (odometry_vel.py)
  enc       - odometria z enkoderów            (odometry_encoder.py)
  lm        - lokalizacja z kotwic, LM         (levenberg_marquadt.py + lls_localization.py)
  lls       - lokalizacja z kotwic, LLS        (lls_localization.py)
  odom      - odometria robota, topic /odom
  tag_pose  - lokalizacja robota, topic /tag_pose

Użycie:
    source /opt/ros/jazzy/setup.bash
    source ~/ros2/install/setup.bash      # decawave_msgs
    python3 compare.py plik.db3 [plik2.db3 ...] [--robot 2] [--ref tag_pose]
                       [--anchor-ref 1419] [--window 5] [--out katalog]

Odometrie startują w (0,0,0) we własnym układzie, a lokalizacje ze znaczników
w układzie kotwic, więc przed liczeniem błędów bezwzględnych trajektorie są
dopasowywane do trajektorii referencyjnej transformacją sztywną SE(2)
(Kabsch/Umeyama bez skali). Metryki:

  ATE_rmse / ATE_max [m]  błąd bezwzględny po dopasowaniu SE(2) do referencji
                          (kształt trajektorii, bez dryfu układu)
  end_err [m]             błąd w ostatniej próbce po tym samym dopasowaniu
                          (duży względem ATE_rmse => dryf narasta w czasie)
  RPE_trans [m]           RMSE różnicy przesunięcia względnego w oknie --window s
                          (niezależne od dopasowania; błąd lokalny)
  RPE_rot [deg]           RMSE różnicy zmiany kąta w oknie względem referencji;
                          tylko gdy referencja ma kąt (vel/enc/odom), więc
                          przy --ref tag_pose jest policzone osobno względem /odom
  len_ratio               długość drogi (po wygładzeniu średnią kroczącą 1 s,
                          żeby szum nie wydłużał drogi) / długość drogi referencji
  jitter [m]              RMS drugiej różnicy surowej pozycji (szum / gładkość)
  scale                   skala dopasowania Umeyamy - wskazuje błąd kalibracji
                          (np. TICKS_PER_MM, WHEEL_DISTANCE)
"""
import argparse
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from odometry_vel import VelocityOdometry, wheel_velocities, yaw_from_quaternion
from odometry_encoder import EncoderOdometry
from levenberg_marquadt import LavenbergMarquadtLocalization
from lls_localization import LLS_localization

NAMES = ["vel", "enc", "odom", "tag_pose", "lm", "lls"]
HAS_YAW = {"vel", "enc", "odom"}
QF_MIN = 0.9


# ---------------------------------------------------------------- wczytanie
def stamp(msg, bag_t):
    s = msg.header.stamp
    t = s.sec + s.nanosec * 1e-9
    return t if t > 0 else bag_t * 1e-9


def read_bag(path, robot):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = {f"/pioneer{robot}/{n}": n for n in
              ("joint_states", "odom", "tag_pose", "tag_status")}
    for topic in wanted:
        if topic not in types:
            sys.exit(f"{path}: brak topicu {topic}")
    msg_types = {t: get_message(types[t]) for t in wanted}

    data = {n: [] for n in wanted.values()}
    while reader.has_next():
        topic, raw, bag_t = reader.read_next()
        if topic in wanted:
            msg = deserialize_message(raw, msg_types[topic])
            data[wanted[topic]].append((stamp(msg, bag_t), msg))
    return data


# ---------------------------------------------------------- trajektorie
def traj_array(rows):
    """rows: lista (t, x, y[, theta]) -> ndarray, posortowane po czasie."""
    a = np.array(rows, dtype=float)
    return a[np.argsort(a[:, 0])]


def build_trajectories(data, anchor_ref):
    tr = {}

    vel = VelocityOdometry()
    enc = EncoderOdometry(0.0, 0.0, 0.0)
    v_rows, e_rows = [], []
    for t, m in data["joint_states"]:
        x, y, th = vel.get_pos(*wheel_velocities(m), t)
        v_rows.append((t, x, y, th))
        x_mm, y_mm, th = enc.get_pos(m.position[0], m.position[1])
        e_rows.append((t, x_mm / 1000.0, y_mm / 1000.0, th))
    tr["vel"], tr["enc"] = traj_array(v_rows), traj_array(e_rows)

    tr["odom"] = traj_array([
        (t, m.pose.pose.position.x, m.pose.pose.position.y,
         yaw_from_quaternion(m.pose.pose.orientation))
        for t, m in data["odom"]])

    tr["tag_pose"] = traj_array([(t, m.x, m.y) for t, m in data["tag_pose"]])

    lm_loc = LavenbergMarquadtLocalization(anchor_ref)
    lls_loc = LLS_localization(anchor_ref)
    lm_rows, lls_rows, skipped = [], [], 0
    for t, m in data["tag_status"]:
        anchors = [{"frame_id": a.header.frame_id, "x": a.x, "y": a.y, "z": a.z,
                    "distance": a.distance, "qf": a.qf}
                   for a in m.anchors if a.qf > QF_MIN]
        # LLS potrzebuje kotwicy referencyjnej i >=4 kotwic (3 niewiadome po
        # odjęciu referencji), LM >=3.
        if len(anchors) < 4 or all(a["frame_id"] != anchor_ref for a in anchors):
            skipped += 1
            continue
        try:
            p_lls = np.asarray(lls_loc.get_position(anchors)).flatten()
            p_lm = np.asarray(lm_loc.get_position(anchors)).flatten()
        except Exception:
            skipped += 1
            continue
        lls_rows.append((t, p_lls[0], p_lls[1]))
        lm_rows.append((t, p_lm[0], p_lm[1]))
    tr["lm"], tr["lls"] = traj_array(lm_rows), traj_array(lls_rows)
    return tr, skipped


# ------------------------------------------------------------ geometria
def unwrap_resample(traj, grid):
    """Interpolacja (x, y[, theta]) na siatkę czasu; kąt po unwrap."""
    t = traj[:, 0]
    cols = [np.interp(grid, t, traj[:, 1]), np.interp(grid, t, traj[:, 2])]
    if traj.shape[1] > 3:
        cols.append(np.interp(grid, t, np.unwrap(traj[:, 3])))
    return np.column_stack(cols)


def umeyama(src, dst, with_scale=False):
    """Dopasowanie src -> dst: dst ~ s*R*src + t (2D)."""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    S, D = src - mu_s, dst - mu_d
    U, sig, Vt = np.linalg.svd(D.T @ S / len(src))
    d = np.sign(np.linalg.det(U @ Vt))
    E = np.diag([1.0, d])
    R = U @ E @ Vt
    s = (sig * np.diag(E)).sum() / S.var(0).sum() if with_scale else 1.0
    t = mu_d - s * R @ mu_s
    return s, R, t


def apply(s, R, t, p):
    return s * p @ R.T + t


def path_length(p):
    return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum())


def smooth(p, rate, seconds=1.0):
    k = max(int(round(rate * seconds)), 1)
    ker = np.ones(k) / k
    return np.column_stack([np.convolve(np.pad(c, (k // 2, k - 1 - k // 2), mode="edge"),
                                        ker, mode="valid") for c in p.T])


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


# --------------------------------------------------------------- metryki
def compare_to_ref(est, ref, grid, window, ref_has_yaw):
    rate = 1.0 / (grid[1] - grid[0])
    """est, ref: ndarray (N, 2|3) na wspólnej siatce."""
    p, q = est[:, :2], ref[:, :2]
    dt = grid[1] - grid[0]
    n = len(grid)

    s, R, t = umeyama(p, q)
    err = np.linalg.norm(apply(1.0, R, t, p) - q, axis=1)

    end_err = float(err[-1])

    w = max(int(round(window / dt)), 1)
    if n > w:
        # przesunięcie względne w oknie, wyrażone w lokalnym układzie startu okna
        # wymaga kąta; bez kąta porównujemy długość wektora przesunięcia.
        dp = np.linalg.norm(p[w:] - p[:-w], axis=1)
        dq = np.linalg.norm(q[w:] - q[:-w], axis=1)
        rpe_t = float(np.sqrt(np.mean((dp - dq) ** 2)))
    else:
        rpe_t = float("nan")

    rpe_r = float("nan")
    if est.shape[1] > 2 and ref_has_yaw and n > w:
        de = wrap(est[w:, 2] - est[:-w, 2])
        dr = wrap(ref[w:, 2] - ref[:-w, 2])
        rpe_r = float(np.degrees(np.sqrt(np.mean(wrap(de - dr) ** 2))))

    d2 = np.diff(p, 2, axis=0)
    scale_fit = umeyama(p, q, True)[0]
    return {
        "ATE_rmse": float(np.sqrt(np.mean(err ** 2))),
        "ATE_max": float(err.max()),
        "end_err": end_err,
        "RPE_trans": rpe_t,
        "RPE_rot": rpe_r,
        "len_ratio": path_length(smooth(p, rate)) / max(path_length(smooth(q, rate)), 1e-9),
        "jitter": float(np.sqrt(np.mean(np.sum(d2 ** 2, axis=1)))),
        "scale": float(scale_fit),
    }


def pairwise_ate(res, grid):
    n = len(NAMES)
    M = np.full((n, n), np.nan)
    for i, a in enumerate(NAMES):
        for j, b in enumerate(NAMES):
            p, q = res[a][:, :2], res[b][:, :2]
            _, R, t = umeyama(p, q)
            M[i, j] = np.sqrt(np.mean(np.sum((apply(1, R, t, p) - q) ** 2, axis=1)))
    return M


# ----------------------------------------------------------------- wykres
def plot(path, res, ref_name, grid, metrics, title):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(1, 2, figsize=(14, 6))
    q = res[ref_name][:, :2]
    colors = dict(zip(NAMES, plt.cm.tab10.colors))
    for name in NAMES:
        p = res[name][:, :2]
        _, R, t = umeyama(p, q)
        pa = apply(1, R, t, p)
        ax[0].plot(pa[:, 0], pa[:, 1], label=name, color=colors[name],
                   lw=2.5 if name == ref_name else 1.2)
        ax[1].plot(grid - grid[0], np.linalg.norm(pa - q, axis=1), label=name,
                   color=colors[name])
    ax[0].set_aspect("equal")
    ax[0].set(title=f"{title}: trajektorie po dopasowaniu SE(2) do '{ref_name}'",
              xlabel="x [m]", ylabel="y [m]")
    ax[1].set(title="Błąd względem referencji po dopasowaniu", xlabel="t [s]",
              ylabel="[m]")
    for a in ax:
        a.grid(alpha=.3)
        a.legend()
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


# ------------------------------------------------------------------- main
def process(path, args):
    data = read_bag(path, args.robot)
    tr, skipped = build_trajectories(data, args.anchor_ref)

    t0 = max(v[0, 0] for v in tr.values())
    t1 = min(v[-1, 0] for v in tr.values())
    if t1 <= t0:
        sys.exit(f"{path}: brak wspólnego przedziału czasu")
    grid = np.arange(t0, t1, 1.0 / args.rate)
    res = {n: unwrap_resample(tr[n], grid) for n in NAMES}

    name = os.path.basename(path)
    print(f"\n{'=' * 100}\n{name}  (wspólny przedział {t1 - t0:.1f} s, "
          f"{len(grid)} próbek @ {args.rate:g} Hz, referencja: {args.ref})")
    print("liczba próbek: " + ", ".join(f"{n}={len(tr[n])}" for n in NAMES)
          + f"  (tag_status pominięte: {skipped})")

    ref = res[args.ref]
    cols = ["ATE_rmse", "ATE_max", "end_err", "RPE_trans", "RPE_rot",
            "len_ratio", "jitter", "scale"]
    print(f"\n{'':10}" + "".join(f"{c:>11}" for c in cols))
    metrics = {}
    for n in NAMES:
        m = compare_to_ref(res[n], ref, grid, args.window, args.ref in HAS_YAW)
        metrics[n] = m
        tag = " (ref)" if n == args.ref else ""
        print(f"{n + tag:10}" + "".join(f"{m[c]:11.3f}" for c in cols))

    M = pairwise_ate(res, grid)
    print("\nATE RMSE parami [m] (wiersz dopasowany do kolumny, SE(2)):")
    print(f"{'':10}" + "".join(f"{n:>10}" for n in NAMES))
    for i, n in enumerate(NAMES):
        print(f"{n:10}" + "".join(f"{M[i, j]:10.3f}" for j in range(len(NAMES))))

    # RPE kąta względem /odom (referencja z kątem), gdy --ref nie ma kąta
    if args.ref not in HAS_YAW:
        print("\nRPE_rot względem /odom [deg]: " + ", ".join(
            f"{n}={compare_to_ref(res[n], res['odom'], grid, args.window, True)['RPE_rot']:.2f}"
            for n in ("vel", "enc")))

    # kąt końcowy / całkowita zmiana kąta (tylko estymaty z kątem)
    print("\nZmiana kąta od startu do końca [deg]: " + ", ".join(
        f"{n}={np.degrees(wrap(res[n][-1, 2] - res[n][0, 2])):.1f}"
        for n in NAMES if n in HAS_YAW))

    os.makedirs(args.out, exist_ok=True)
    png = os.path.join(args.out, os.path.splitext(name)[0] + "_compare.png")
    plot(png, res, args.ref, grid, metrics, name)
    print(f"wykres: {png}")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bags", nargs="+")
    ap.add_argument("--robot", default="2")
    ap.add_argument("--ref", default="tag_pose", choices=NAMES,
                    help="estymata referencyjna (domyślnie tag_pose)")
    ap.add_argument("--anchor-ref", default="1419", help="frame_id kotwicy referencyjnej LLS")
    ap.add_argument("--window", type=float, default=5.0, help="okno RPE [s]")
    ap.add_argument("--rate", type=float, default=10.0, help="częstotliwość siatki [Hz]")
    ap.add_argument("--out", default=os.path.join(HERE, "compare_out"))
    args = ap.parse_args()
    for b in args.bags:
        process(os.path.expanduser(b), args)


if __name__ == "__main__":
    main()
