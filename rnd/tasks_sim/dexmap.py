"""Dexterity map per task (W23b): which hand orientations each task needs at its key hand positions, against the
approach directions the arm can reach there (IK on the twin, joint limits − 3°, self-collision; the task furniture is
NOT included here: furniture limits are reported by the task runs themselves).

For each key pose (robot frame, from the task scripts): approach axes on a sphere grid (elevation −90° = pointing
straight down … +90° = straight up, 22.5° steps; azimuth 45° steps, 0° = forward, −90° = to the robot's right), any wrist
roll (jaw axis free), right hand (left-hand poses are mirrored). A cell is reachable if the IK puts the grasp point within
6 mm and the axis within 10°. The required axis is marked.
"""
from __future__ import annotations

import math

import numpy as np

from . import robot as RB

ELEV = np.arange(-90, 91, 22.5)
AZ = np.arange(-180, 180, 45)

# (task, label, robot-frame point of the right hand, required approach axis (robot frame), lift hint)
KEY = [
    ("basket", "floor pick: handles z 0.26, 0.50 out", (0.50, -0.29, 0.26), (math.sin(math.radians(20)), 0, -math.cos(math.radians(20)))),
    ("basket", "set on the bed: handles z 0.83, 0.45 out", (0.45, -0.29, 0.83), (math.sin(math.radians(20)), 0, -math.cos(math.radians(20)))),
    ("fetch", "45° grasp at the table (z 0.83)", (0.55, -0.20, 0.83), (0.707, 0, -0.707)),
    ("fetch", "45° place on the counter (z 0.98)", (0.38, -0.20, 0.98), (0.707, 0, -0.707)),
    ("floor", "top-down pick on the floor (z 0.02)", (0.56, -0.15, 0.022), (0, 0, -1)),
    ("kitchen", "45° pinch of a plate rim (z 1.12)", (0.47, -0.15, 1.12), (0.707, 0, -0.707)),
    ("kitchen", "plate into the lower rack (z 0.43)", (0.42, -0.10, 0.43), (0.707, 0, -0.707)),
    ("shelf", "side grasp on the 1.40 m shelf (z 1.45)", (0.50, -0.10, 1.445), (1, 0, 0)),
    ("vacuum", "handle (z 0.77, close to the body)", (0.19, -0.06, 0.77), (0, 1, 0)),
    ("towel", "cloth pinch at the table (z 0.77)", (0.48, -0.25, 0.77), (0.5, 0, -0.866)),
]


def axis_of(el, az):
    e, a = math.radians(el), math.radians(az)
    return np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])


def run(d=None, key=KEY):
    d = d or RB.design("gim6010")
    K = RB.Kin(d)
    K.allow_hand_contact = {"r"}                         # the floor geom: only the arm links are checked against it
    K.n_random = 3
    q0 = RB.rest_q(0.80)
    out = []
    for task, label, p, req in key:
        grid = np.zeros((len(ELEV), len(AZ)), bool)
        for i, el in enumerate(ELEV):
            for j, az in enumerate(AZ):
                if abs(el) == 90 and j > 0:
                    grid[i, j] = grid[i, 0]
                    continue
                q, info = K.solve({"r": dict(p=p, a=axis_of(el, az))}, q0, flip=False)
                grid[i, j] = q is not None
        req = np.asarray(req, float) / np.linalg.norm(req)
        q, info = K.solve({"r": dict(p=p, a=req)}, q0, flip=False)
        el_r = math.degrees(math.asin(np.clip(req[2], -1, 1)))
        az_r = math.degrees(math.atan2(req[1], req[0]))
        # orientation margin: the smallest angle from the required axis to an unreachable cell
        cells = [(axis_of(el, az), grid[i, j]) for i, el in enumerate(ELEV) for j, az in enumerate(AZ)]
        bad = [math.degrees(math.acos(np.clip(a @ req, -1, 1))) for a, ok in cells if not ok]
        out.append(dict(task=task, label=label, p=p, req=(el_r, az_r), req_ok=q is not None, frac=float(grid.mean()),
                        margin=float(min(bad)) if bad else 180.0, grid=grid.tolist(),
                        wrist=None if q is None else dict(wpitch=math.degrees(q[5]), wroll=math.degrees(q[6]))))
        print(f"{task:8s} {label:45s} reachable {grid.mean():4.0%} required ok {q is not None}  margin {out[-1]['margin']:.0f}°", flush=True)
    return out


def figure(res, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    n = len(res)
    cols = 5
    rows = int(math.ceil(n / cols))
    fig, axs = plt.subplots(rows, cols, figsize=(3.2 * cols, 2.6 * rows), squeeze=False)
    for k, r in enumerate(res):
        ax = axs[k // cols][k % cols]
        g = np.array(r["grid"], float)
        ax.imshow(g, origin="lower", cmap="Greys", vmin=-0.3, vmax=1.3, aspect="auto",
                  extent=(AZ[0] - 22.5, AZ[-1] + 22.5, ELEV[0] - 11.25, ELEV[-1] + 11.25))
        el, az = r["req"]
        ax.plot([az], [el], marker="o", ms=9, mfc="none", mec="#1f77b4" if r["req_ok"] else "#d62728", mew=2.5)
        ax.set_title(f"{r['task']}: {r['label']}", fontsize=7)
        ax.set_xticks([-180, -90, 0, 90]); ax.set_yticks([-90, -45, 0, 45, 90])
        ax.tick_params(labelsize=6)
        if k % cols == 0:
            ax.set_ylabel("approach elevation (°)", fontsize=7)
        if k // cols == rows - 1:
            ax.set_xlabel("azimuth (°, 0 = forward, −90 = right)", fontsize=7)
    for k in range(n, rows * cols):
        axs[k // cols][k % cols].axis("off")
    fig.suptitle("Dexterity map: reachable approach directions (dark) at each task's key hand position; circle = what the task needs "
                 "(blue reachable, red not). Right arm, any wrist roll, no furniture.", fontsize=8)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(path, dpi=90)
    plt.close(fig)
