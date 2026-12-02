"""Fusion benchmark: how far does each estimator drift from ground truth?

Writes PNG figures + docs-ready markdown tables into ``out``.
"""
from __future__ import annotations

import os

import numpy as np

from . import quat as Q
from . import sim as S
from .pipeline import errors_deg, fuse_all, rmse, segments_from_sensors

# Categorical palette (fixed order) - see docs/benchmark.md
C = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2"]
INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"

METHODS = [
    ("Gyro only (raw)", dict(method="gyro", still_bias=False)),
    ("Gyro + boot bias", dict(method="gyro", still_bias=True)),
    ("Mahony 6-DoF", dict(method="mahony", still_bias=True, kp=1.0, ki=0.05)),
    ("Madgwick 6-DoF", dict(method="madgwick", still_bias=True, beta=0.05)),
    ("Madgwick 9-DoF", dict(method="madgwick", still_bias=True, use_mag=True, beta=0.05)),
    ("VQF 6-DoF", dict(method="vqf", still_bias=True)),
    ("VQF 9-DoF", dict(method="vqf", still_bias=True, use_mag=True)),
]


def _style(ax, title, xlabel, ylabel):
    ax.set_title(title, loc="left", color=INK, fontsize=12, fontweight="bold", pad=10)
    ax.set_xlabel(xlabel, color=INK2)
    ax.set_ylabel(ylabel, color=INK2)
    ax.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color("#bbbbbb")
    ax.tick_params(colors=INK2)


def evaluate(duration: float = 120.0, seed: int = 7):
    s = S.simulate(duration=duration, seed=seed)
    results = {}
    for label, cfg in METHODS:
        cfg = dict(cfg)
        m = cfg.pop("method")
        q = fuse_all(s, m, **cfg)
        est = segments_from_sensors(q, s.cal_index, s.nodes)
        results[label] = (est, errors_deg(est, s.truth_seg, s.cal_index))
    return s, results


def run(out: str = "docs/img", duration: float = 120.0) -> str:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    os.makedirs(out, exist_ok=True)
    s, res = evaluate(duration)
    t = s.t[s.cal_index:]
    keys = [n.key for n in s.nodes]

    # 1) Drift over time, mean error across all nodes
    fig, ax = plt.subplots(figsize=(10, 4.8), dpi=150)
    ends = []
    for i, (label, (_, err)) in enumerate(res.items()):
        mean = np.mean([err[k] for k in keys], axis=0)
        ax.plot(t, mean, color=C[i], linewidth=1.6, label=label)
        ends.append([np.log10(max(np.mean(mean[-50:]), 0.11)), label])
    ends.sort()
    for j in range(1, len(ends)):  # keep end labels >= 0.09 decades apart
        ends[j][0] = max(ends[j][0], ends[j - 1][0] + 0.09)
    for y, label in ends:
        if y < 2:
            ax.annotate(label, (t[-1], 10 ** y), xytext=(6, 0), textcoords="offset points",
                        va="center", fontsize=8, color=INK2)
    ax.set_yscale("log")
    ax.set_ylim(0.1, 100)
    ax.set_xlim(t[0], t[-1] * 1.18)
    _style(ax, f"Orientation error vs. time, mean of {len(keys)} nodes ({duration:.0f} s session)",
           "time (s)", "error (deg, log scale)")
    ax.legend(frameon=False, fontsize=8, loc="upper left", labelcolor=INK2)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "fusion_drift.png"))
    plt.close(fig)

    # 2) RMSE per node, grouped bars
    fig, ax = plt.subplots(figsize=(10, 4.4), dpi=150)
    w = 0.12
    x = np.arange(len(keys))
    for i, (label, (_, err)) in enumerate(res.items()):
        vals = [rmse(err[k]) for k in keys]
        ax.bar(x + (i - 3) * w, vals, width=w - 0.02, color=C[i], label=label)
    ax.set_xticks(x, keys, fontsize=9)
    ax.set_yscale("log")
    _style(ax, "RMS orientation error per body node", "", "RMSE (deg, log scale)")
    ax.legend(frameon=False, fontsize=8, ncol=4, loc="upper center", bbox_to_anchor=(0.5, -0.1), labelcolor=INK2)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "fusion_rmse_by_node.png"))
    plt.close(fig)

    # 3) Raw sensor vs truth (the problem) - right forearm, first 14 s
    n = int(S.PERIOD / s.dt)
    key = "RightForeArm"
    dq = Q.mul(Q.conj(s.truth_sensor[key][:-1]), s.truth_sensor[key][1:])
    w_true = np.vstack([np.zeros((1, 3)), Q.to_rotvec(dq) / s.dt])
    fig, axes = plt.subplots(2, 1, figsize=(10, 5.6), dpi=150, sharex=True)
    axes[0].plot(s.t[:n], s.gyr[key][:n, 1], color=C[1], linewidth=1.0, label="Raw gyro (noise + bias)")
    axes[0].plot(s.t[:n], w_true[:n, 1], color=C[0], linewidth=1.8, label="Ground truth")
    _style(axes[0], "Right forearm gyroscope, Y axis", "", "rad/s")
    axes[0].legend(frameon=False, fontsize=8, labelcolor=INK2)
    up = Q.rotate(Q.conj(s.truth_sensor[key][:n]), np.broadcast_to([0, 0, 9.81], (n, 3)))
    axes[1].plot(s.t[:n], s.acc[key][:n, 2], color=C[1], linewidth=1.0, label="Raw accel (noise + motion)")
    axes[1].plot(s.t[:n], up[:, 2], color=C[0], linewidth=1.8, label="Gravity component only")
    _style(axes[1], "Right forearm accelerometer, Z axis", "time (s)", "m/s²")
    axes[1].legend(frameon=False, fontsize=8, labelcolor=INK2)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "raw_sensor_vs_truth.png"))
    plt.close(fig)

    # 4) Wave tracking - forearm elbow angle (truth vs Madgwick vs gyro only)
    est_m = res["Madgwick 6-DoF"][0][key]
    est_g = res["Gyro only (raw)"][0][key]
    sl = slice(s.cal_index, n)

    def elbow(q):  # rotation about forward axis (-Y) relative to the upper arm
        rel = Q.mul(Q.conj(s.truth_seg["RightUpperArm"]), q)
        return np.degrees(Q.to_euler_zyx(rel)[..., 1])

    fig, ax = plt.subplots(figsize=(10, 4.2), dpi=150)
    ax.plot(s.t[sl], elbow(s.truth_seg[key])[sl], color=C[0], linewidth=2.2, label="Ground truth")
    ax.plot(s.t[sl], elbow(est_m)[sl], color=C[3], linewidth=1.4, linestyle="--", label="Kinesis (Madgwick)")
    ax.plot(s.t[sl], elbow(est_g)[sl], color=C[1], linewidth=1.2, label="Gyro only (raw)")
    _style(ax, "Right forearm wave: elbow pitch", "time (s)", "deg")
    ax.legend(frameon=False, fontsize=8, labelcolor=INK2)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "wave_tracking.png"))
    plt.close(fig)

    # Markdown table
    lines = ["| Estimator | " + " | ".join(keys) + " | Mean | Final (deg) |",
             "|---|" + "---:|" * (len(keys) + 2)]
    for label, (_, err) in res.items():
        vals = [rmse(err[k]) for k in keys]
        final = np.mean([err[k][-int(1 / s.dt):].mean() for k in keys])
        lines.append(f"| {label} | " + " | ".join(f"{v:.2f}" for v in vals) + f" | {np.mean(vals):.2f} | {final:.2f} |")
    table = "\n".join(lines)
    with open(os.path.join(out, "benchmark_table.md"), "w") as fh:
        fh.write(table + "\n")
    print(table)
    return table
