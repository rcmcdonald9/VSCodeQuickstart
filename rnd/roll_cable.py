"""D37: the cable across the forearm roll, as a bending rod with clamped ends.  python -m rnd.roll_cable
The bundle lies across the back of the can (+X, away from the hook), makes a U on the −Y side and enters the side slot of ORCA's back cover; the hand rolls ±90° (stops at ±95°).
Finds the shape of least energy at each angle (bending, weight in six directions, contact with can, web, side plate and the
turning hand) and reports the tightest bend, the farthest the loop stands out, and any contact. Writes docs/rnd/roll_cable.json.
Bundle: 2 × 18 AWG silicone + one USB 2.0 cable in an 8 mm sleeve. EI and weight are ESTIMATEs, so both are varied."""
from __future__ import annotations

import json
import math
from multiprocessing import get_context
from pathlib import Path

import numpy as np

STOP = 95.0                              # deg, hard stops
D_SLEEVE, KG_M = 8.0, 0.075              # mm, kg/m  ESTIMATE
EI = 500.0                               # N·mm²  ESTIMATE (250 … 1500 checked)
R_MIN = 25.0                             # mm, about 6 × the USB cable's 4 mm  ESTIMATE
HULL = ((-51, 54), (-47, 47), (146.5, 268.5))                                     # turning hand, x y s (orca_twin.B_FORE)
FIX = (((-30, 30), (79, 102), (-20, 144)), ((-28, 28), (30, 79), (95, 144)))      # side plate, web
CAN = (32.0, 95.0, 144.0)
N = 36
# A rolling U: both ends leave sideways (toward −Y, the open side), the U's tip follows the hand at half its angle.
# anchors: r, s (mm), angle about the roll axis from +X toward +Y (deg; B in the hand's frame), lean outward (deg); L free length
PICK = dict(rA=59.8, sA=122.0, tA=33.2, aA=-48.2, rB=58.5, sB=185.0, tB=-35.0, aB=35.0, L=241.0)   # A: the saddle on the web; B: the −Y side slot of ORCA's HullBackFeetech


def _box(P, b, g):
    """Penetration energy and gradient of sleeve centres P against box b grown by g."""
    lo, hi = np.array([v[0] for v in b]) - g, np.array([v[1] for v in b]) + g
    d = np.concatenate([P - lo, hi - P], 1)
    k = d.argmin(1); m = d[np.arange(len(P)), k]; on = m > 0
    G = np.zeros_like(P)
    G[on, k[on] % 3] = np.where(k[on] < 3, 1, -1) * m[on]
    return 0.5 * (m[on] ** 2).sum(), G, on


def ends(p, phi):
    """Clamped points and unit directions along the cable, A → B. Frame: x, y as the forearm, s along the arm."""
    def at(r, th, z, lean):
        c, s, l = math.cos(math.radians(th)), math.sin(math.radians(th)), math.radians(lean)
        return np.array([r * c, r * s, z]), math.cos(l) * np.array([s, -c, 0]) + math.sin(l) * np.array([c, s, 0])
    (A, tA), (B, tB) = at(p["rA"], p["tA"], p["sA"], p["aA"]), at(p["rB"], p["tB"], p["sB"], p["aB"])
    c, s = math.cos(phi), math.sin(phi)
    Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    return A, tA, Rz @ B, -(Rz @ tB), Rz                        # both leave their anchor; the cable runs into B


def shape(p, phi, X=None, ei=EI, g=(0, 0, 0)):
    from scipy.optimize import minimize
    h = p["L"] / N
    A, tA, B, tB, Rz = ends(p, phi)
    F = np.stack([A, A + h * tA, B - h * tB, B])
    n = N + 1 - 4
    if X is None:
        u = np.linspace(0, 1, N + 1)[2:-2, None]
        X = (1 - u) * F[1] + u * F[2] + np.sin(np.pi * u) * 55 * (tA - tB) / max(np.linalg.norm(tA - tB), .2)
    w, kc, ks = KG_M / 1000 * h * 9.81 * np.asarray(g, float), 1.0, 60.0

    def fun(v):
        P = np.vstack([F[:2], v.reshape(n, 3), F[2:]]); G = np.zeros_like(P)
        c = P[2:] - 2 * P[1:-1] + P[:-2]; e = ei / (2 * h ** 3) * (c ** 2).sum(); q = ei / h ** 3 * c
        G[2:] += q; G[1:-1] -= 2 * q; G[:-2] += q
        d = np.diff(P, axis=0); l = np.linalg.norm(d, axis=1); e += ks / 2 * ((l - h) ** 2).sum(); q = (ks * (l - h) / l)[:, None] * d
        G[1:] += q; G[:-1] -= q
        e -= (P @ w).sum(); G -= w
        M, gr = P[4:-4], D_SLEEVE / 2
        for b in FIX:
            E, Q, _ = _box(M, b, gr); e += kc * E; G[4:-4] += kc * Q
        E, Q, _ = _box(M @ Rz, HULL, gr); e += kc * E; G[4:-4] += kc * Q @ Rz.T
        r = np.hypot(M[:, 0], M[:, 1]); pen = CAN[0] + gr - r; on = (pen > 0) & (M[:, 2] > CAN[1]) & (M[:, 2] < CAN[2])
        e += kc / 2 * (pen[on] ** 2).sum(); G[4:-4][on, :2] -= kc * (pen[on] / r[on])[:, None] * M[on, :2]
        return e, G[2:-2].ravel()

    o = minimize(fun, X.ravel(), jac=True, method="L-BFGS-B", options=dict(maxiter=4000, maxfun=6000, ftol=1e-11, gtol=1e-5))
    X = o.x.reshape(n, 3)
    P = np.vstack([F[:2], X, F[2:]])
    d = np.diff(P, axis=0); l = np.linalg.norm(d, axis=1); t = d / l[:, None]
    ang = np.arccos(np.clip((t[1:] * t[:-1]).sum(1), -1, 1))
    M = P[4:-4]
    touch = [bool(_box(M, b, D_SLEEVE / 2 - .3)[2].any()) for b in FIX] + [bool(_box(M @ Rz, HULL, D_SLEEVE / 2 - .3)[2].any())]
    return X, P, dict(R=float(h / ang.max()), out=float(np.hypot(P[:, 0], P[:, 1]).max()), smin=float(P[:, 2].min()), stretch=float(l.sum() / p["L"] - 1),
                      plate=touch[0], web=touch[1], hand=touch[2], xmin=float(P[:, 0].min()), slip=float(np.degrees(ang.sum())))


def sweep(a):
    p, ei, g, step = a
    rows = []
    for sg in (1, -1):
        X = shape(p, 0.0, None, ei, (0, 0, 0))[0]
        for d in np.arange(0, STOP + .1, step):
            X, _, r = shape(p, math.radians(sg * d), X, ei, g)
            rows.append((float(sg * d), r))
    R = [r for _, r in rows]
    return dict(p=p, ei=ei, g=g, R=min(r["R"] for r in R), out=max(r["out"] for r in R), smin=min(r["smin"] for r in R), stretch=max(r["stretch"] for r in R),
                plate=any(r["plate"] for r in R), web=any(r["web"] for r in R), hand=sum(r["hand"] for r in R), xmin=min(r["xmin"] for r in R), rows=rows)


def search():
    import itertools
    G = [dict(rA=ra, sA=sa, tA=ta, aA=a, rB=62, sB=sb, tB=tb, aB=a, L=L) for ra, sa, ta, a, sb, tb, L in
         itertools.product((44, 54), (106,), (20, 40), (0, 20), (172, 186), (0, 30, 60), (160, 180, 200, 225))]
    with get_context("spawn").Pool(4) as P:
        o = P.map(sweep, [(p, EI, (0, 0, 0), 19.0) for p in G], chunksize=6)
    o = [r for r in o if r["stretch"] < .01 and not r["plate"] and not r["web"]]
    o.sort(key=lambda r: -min(r["R"], 32) + 0.25 * max(r["out"] - 80, 0))
    for r in o[:14]:
        print(r["p"], *(f"{k} {r[k]:.0f}" for k in ("R", "out", "smin", "hand", "xmin")))


def main():
    dirs = {"none": (0, 0, 0), "+x": (1, 0, 0), "-x": (-1, 0, 0), "+y": (0, 1, 0), "-y": (0, -1, 0), "to hand": (0, 0, 1), "to elbow": (0, 0, -1)}
    J = [(PICK, e, g, 9.5) for e in (250.0, EI, 1500.0) for g in dirs.values()]
    with get_context("spawn").Pool(4) as P:
        o = P.map(sweep, J)
    names = list(dirs)
    out = dict(pick=PICK, stop=STOP, cases=[{k: v for k, v in r.items() if k not in ("p", "rows")} | {"g": names[i % len(names)]} for i, r in enumerate(o)])
    out["worst"] = dict(R=min(r["R"] for r in o), out=max(r["out"] for r in o), smin=min(r["smin"] for r in o), stretch=max(r["stretch"] for r in o),
                        plate=any(r["plate"] for r in o), web=any(r["web"] for r in o), hand=any(r["hand"] for r in o))
    print(out["worst"])
    for c in out["cases"]:
        print(c["ei"], c["g"], *(f"{k} {c[k]:.1f}" for k in ("R", "out", "smin", "stretch")), c["plate"], c["web"], c["hand"])
    (Path(__file__).resolve().parent.parent / "docs/rnd/roll_cable.json").write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    import sys
    search() if "search" in sys.argv else main()
