"""D37: what can the ORCA arm reach, against the gripper arm, on the same targets?  python -m rnd.orca_reach
Rules as rnd/twin.py ik_study: 10 mm, 20° approach error, collision-free, tip margin on the wheel diamond. Both arms also have to
keep the palm / wrist and forearm 5 mm off the floor or table. Writes docs/rnd/orca_reach.json."""
from __future__ import annotations

import json
from multiprocessing import get_context
from pathlib import Path

import numpy as np

from .params import BASELINE

D, F = (0, 0, -1.0), (1.0, 0, 0)
A45 = (0.7071, 0, -0.7071)
YS = (-0.40, -0.25, -0.10)
R = lambda a, b, s=0.05: tuple(np.round(np.arange(a, b, s), 3))
# name: (z, xs, ys, approach, height of the surface under the hand or None)
T = {"floor pickup": (0.03, R(.30, .56), YS, D, 0.0), "dishwasher low rack": (0.20, R(.35, .66), YS, D, None),
     "table, from above, grip 3 cm up": (0.78, R(.30, .66), YS, D, 0.75), "table, 45°, grip 3 cm up": (0.78, R(.30, .66), YS, A45, 0.75),
     "table, 45°, grip 8 cm up": (0.83, R(.30, .66), YS, A45, 0.75), "table, from the side, grip 5 cm up": (0.80, R(.30, .66), YS, F, 0.75),
     "table, from the side, grip 10 cm up": (0.85, R(.30, .66), YS, F, 0.75), "table, across the body, 8 cm up": (0.83, R(.30, .56), (0.05, 0.15), A45, 0.75),
     "counter, 45°, grip 8 cm up": (1.00, R(.30, .66), YS, A45, 0.92), "shelf 1.2 m": (1.20, R(.30, .56), YS, F, None), "high shelf 1.4 m": (1.40, R(.30, .46), YS, F, None),
     "washer / dryer drum, front": (0.55, R(.30, .76), (-0.25, -0.10), F, None)}
HOOK = {"bag handle, bag on the floor (0.35 m)": (0.35, R(.25, .46), YS), "bag handle at 0.90 m": (0.90, R(.25, .46), YS),
        "carry height (0.70 m)": (0.70, R(.10, .41), YS)}
TAUS = (15.0, 45.0, 75.0)


def job(a):
    import mujoco  # noqa: F401
    from . import orca_twin, twin
    from .forearm_orca import design
    arm, name = a
    poly = twin.support_polygon("xdrive", 0.21, 0)
    if arm == "hook":
        Rr = orca_twin.Reach(design(1.0), "hook_r")
        z, xs, ys = HOOK[name]
        ax, taus = np.array(D), (0.0,)
    else:
        z, xs, ys, ax, fl = T[name]
        Rr = orca_twin.Reach(design(1.0)) if arm == "orca" else orca_twin.Gripper(BASELINE)
        taus = TAUS if arm == "orca" else (0.0,)
        Rr.floor = fl
    hit, tip, far, n = 0, [], 0.0, 0
    for x in xs:
        for y in ys:
            n += 1
            best = None
            for t in taus:
                if arm != "gripper":
                    Rr.tau = t
                for q in Rr.solve((x, y, z), ax, seeds=5):
                    m = twin.margin(poly, Rr.com(q)[:2])
                    best = m if best is None else max(best, m)
                if best is not None and best > 0.03:
                    break
            if best is not None:
                hit += 1; tip.append(best); far = max(far, x)
    return arm, name, dict(coverage=hit / n, n=n, tip=min(tip) if tip else None, far=far)


def main():
    jobs = [(a, k) for k in T for a in ("orca", "gripper")] + [("hook", k) for k in HOOK]
    out = {}
    with get_context("spawn").Pool(4) as P:
        for a, k, r in P.imap_unordered(job, jobs):
            out.setdefault(k, {})[a] = r
            print(f"{k:40s} {a:8s} {r['coverage']:.0%} tip {r['tip'] and round(r['tip'] * 1000)} mm far {r['far']}", flush=True)
    (Path(__file__).resolve().parent.parent / "docs/rnd/orca_reach.json").write_text(json.dumps(out, indent=1, default=float))


if __name__ == "__main__":
    main()
