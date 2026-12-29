"""D37 route B checks: our arm with rnd/parts/forearm_orca.py and an ORCA v2.1 hand.  python -m rnd.forearm_orca
Motor margins (whole workspace), hook capacity, ORCA wrist servo options, elbow fold, strength (FEA). Writes
docs/rnd/forearm_orca.json. ORCA masses are its description repo's (v2, right hand weighed with Dynamixel motors, 1.125 kg);
the 1.30 kg row scales them to the maker's stated weight."""
from __future__ import annotations

import dataclasses
import json
import math
from multiprocessing import get_context

import numpy as np

from .params import BASELINE, G
from .parts import forearm_orca as fo

SF = 1.5
FOLD = 120.0                                            # deg, elbow limit with this hand (fold())
M_FORE, M_TOWER, M_PALM, M_FING = 0.7125, 0.1826, 0.1007, 0.1295      # kg, sum 1.1253
Z_FORE, Z_TOWER, Z_PALM, Z_FING = 0.0558, 0.1235, 0.1879, 0.257       # m above ORCA's base (MJCF, fingers straight)
WRIST, GRASP = fo.ORCA["wrist"] / 1000, fo.ORCA["grasp"] / 1000
BASE = fo.Z_BASE / 1000
PRINT_KG, PLATE_KG, ROLL_KG = 0.26, 0.064, 0.300        # CAD 341 cm³ at ≈ 0.7 fill in ASA (ESTIMATE), 23.6 cm³ Al, DM-J4310
STS_KG = 0.055                                          # placeholder joints in the load model, taken back out below
WRIST_RATIO, EFF = 42 / 27, 0.95                        # tooth counts measured on ORCA's CAD; belt efficiency ESTIMATE
PR42 = 42 * 2.0 / (2 * math.pi) / 1000                  # m, pitch radius of the 42T 2 mm pulley
KGCM = 0.0980665
SERVOS = {"HLS3930M (ORCA's)": (8.7, 35.0), "HLS3950M (same case)": (12.5, 50.0)}    # rated, stall kg·cm at 12 V (Feetech, via web search)
ORCA_R = [(0, 30, 59), (30, 60, 66), (60, 90, 50), (90, 120, 66), (120, 340, 60)]    # swept radius while rolling: wrist straight, thumb in


def design(payload=1.0, scale=1.0, extra=()):
    """BASELINE with the new forearm + ORCA. The load model has one forearm mass at mid-length, so everything between the
    elbow and ORCA's wrist is entered as the mass with the same first moment there (exact for elbow and yaw; the shoulder
    sees ≈ 0.2 kg too much). extra: (kg, m from the elbow)."""
    lf = BASE + WRIST
    s = scale
    mom = (PRINT_KG * 0.08 + PLATE_KG * (BASE + 0.004) + ROLL_KG * (fo.Z_MOT / 1000 + 0.023)
           + s * M_FORE * (BASE + Z_FORE) + s * M_TOWER * (BASE + Z_TOWER) - STS_KG * lf + sum(m * x for m, x in extra))
    hand = s * (M_PALM + M_FING)
    com = s * (M_PALM * (Z_PALM - WRIST) + M_FING * (Z_FING - WRIST)) / hand
    a = BASELINE.arm
    j = dict(a.joints, wrist_pitch=("STS3215-C018", 1.0), wrist_roll=("STS3215-C018", 1.0))
    a = dataclasses.replace(a, joints=j, l_fore=lf, l_hand=GRASP - WRIST, bone_mass_fore=mom / (0.5 * lf), hand_mass=hand - STS_KG,
                            hand_com=com, gripper_mech_mass=0.0, wrist_cam_mass=0.05, payload=payload, wrist_pitch_range_deg=65.0)
    return dataclasses.replace(BASELINE, arm=a)


def margins(args):
    from . import spring, twin
    kw, _ = args
    spring.JR["elbow"] = twin.JR["elbow"] = (-FOLD, 0)
    ws = spring.workspace_margins(design(**kw))
    return {j: (ws[j]["m_rated"], ws[j]["m_peak"]) for j in ("shoulder_pitch", "shoulder_roll", "upper_yaw", "elbow")}


def hook(scale):
    """kg per arm at SF 1.5 on rated torque: forearm level, upper arm hanging, load on the hook."""
    from .arm_sizing import capacity
    from .payload_study import torques
    d, r = design(1.0, scale), {}
    for j in ("shoulder_pitch", "elbow"):
        t0, t1 = (torques(d, 0.0, math.pi / 2, p, fo.HOOK_AT)[j] for p in (0.0, 1.0))
        r[j] = (capacity(d, j)[2] / SF - t0) / (t1 - t0)
    return r


def wrist(payload=1.0, scale=1.0):
    need = G * (payload * (GRASP - WRIST) + scale * (M_PALM * (Z_PALM - WRIST) + M_FING * (Z_FING - WRIST)))
    out = dict(need=need, belt_N=need / PR42)
    for n, (r, s) in SERVOS.items():
        out[n] = dict(rated=r * KGCM * WRIST_RATIO * EFF / need, stall=s * KGCM * WRIST_RATIO * EFF / need)
    return out


def _sample(p, n):
    import trimesh
    v, f = p.tessellate(0.5, 0.3)
    return trimesh.Trimesh([(q.X, q.Y, q.Z) for q in v], f).sample(n)


def fold():
    """Clearance (mm) from the upper arm to our forearm part and to ORCA swept through a full roll, per elbow angle."""
    from scipy.spatial import cKDTree
    from .parts import arm
    skip = ("hand_", "wrist", "cf_fore", "forearm", "e_shaft", "e_hub", "e_spring_ring")
    P = np.vstack([_sample(p, 25000 if n == "upper_bone" else 5000) for n, p, _ in arm.assembly() if not n.startswith(skip)])
    P[:, 2] += arm.ELBOW_Z
    F = _sample(fo.forearm(), 60000)
    F = F[F[:, 1] < 75]                                  # the side plate runs a constant 1.5 mm off the elbow parts at every angle, as today's link does
    t, rows = cKDTree(F), []
    for th in range(0, -151, -5):
        a = math.radians(th)
        x, z = math.cos(a) * P[:, 0] - math.sin(a) * P[:, 2], math.sin(a) * P[:, 0] + math.cos(a) * P[:, 2]
        Q = np.c_[x, P[:, 1], z]
        r, d = np.hypot(x, P[:, 1]), -z - fo.Z_BASE
        orca = min(np.hypot(np.maximum(np.maximum(z0 - d, d - z1), 0), np.maximum(r - R, 0)).min() for z0, z1, R in ORCA_R)
        rows.append((th, float(t.query(Q)[0].min()), float(orca)))
    return rows


def strength(case):
    from . import fea
    m = fea.mesh_part(fo.forearm(), 5.0)
    fixed = lambda x: (np.hypot(x[0], x[2]) < 20.6) & (x[1] > 79)
    if case == "hook lip":                               # forearm hanging straight down: the strap pulls on the lip's inner face
        h, F = fo.HOOK, 6.5 * G * SF
        z = -(h["z"][1] - h["t"])
        loads = [(lambda x: (np.abs(x[2] - z) < 0.3) & (x[0] < -h["drop"] + h["t"] + h["lip"] - 5) & (x[0] > -h["drop"] + h["t"]) & (np.abs(x[1]) < h["y"] / 2), (0, 0, -F))]
    elif case == "hook":
        h, F = fo.HOOK, 6.5 * G * SF
        top = -h["drop"] + h["t"]
        loads = [(lambda x: (np.abs(x[0] - top) < 0.3) & (np.abs(x[1]) < h["y"] / 2) & (x[2] < -(h["z"][0] + h["t"])) & (x[2] > -(h["z"][1] - h["t"])), (-F, 0, 0))]
    else:                                                 # hand level with 1 kg, arm level: shear + tilting on the can
        M = G * (1.3 * 0.103 + (GRASP + 0.0)) * SF
        W, L = 2.3 * G * SF, 0.036
        zc = -(fo.Z_CAN + fo.CAN_END) / 2
        loads = [(lambda x: (np.hypot(x[0], x[1]) < 29) & (x[2] < zc) & (x[2] > -fo.CAN_END + 0.2) & (x[0] < -10), (-(M / L + W), 0, 0)),
                 (lambda x: (np.hypot(x[0], x[1]) < 29) & (x[2] > zc) & (x[2] < -fo.Z_MOT - 0.2) & (x[0] > 10), (M / L, 0, 0))]
    r = fea.solve(m, fixed, loads)
    return {k: r[k] for k in ("vm99", "vmax", "dmax", "n")}


def _job(a):
    k, v = a
    return a, {"m": margins, "s": strength}[k](v) if k != "f" else fold()


def main():
    jobs = [("m", (dict(payload=p, scale=s), "")) for s in (1.0, 1.3 / 1.1253) for p in (0.5, 0.75, 1.0)]
    jobs += [("m", (dict(payload=1.0, scale=1.0, extra=((0.45, BASE + WRIST),)), "")), ("f", None), ("s", "hook"), ("s", "hook lip"), ("s", "hand")]
    out = dict(margins=[], strength={})
    with get_context("spawn").Pool(3) as P:
        for (k, v), r in P.imap(_job, jobs):
            if k == "m":
                out["margins"].append(dict(v[0], **{j: [round(x, 2) for x in q] for j, q in r.items()})); print(out["margins"][-1], flush=True)
            elif k == "f":
                out["fold"] = r; print("fold", [(a, round(b), round(c)) for a, b, c in r], flush=True)
            else:
                out["strength"][v] = r; print(v, r, flush=True)
    out["hook"] = {str(round(1.1253 * s, 2)): hook(s) for s in (1.0, 1.3 / 1.1253)}
    out["hook_at"], out["wrist"] = fo.HOOK_AT, {str(p): wrist(p) for p in (0.5, 1.0)}
    out["reach_mm"] = dict(now=round((BASELINE.arm.l_fore + BASELINE.arm.l_hand) * 1000), new=round((BASE + GRASP) * 1000))
    print({k: out[k] for k in ("hook", "wrist", "reach_mm")})
    from pathlib import Path
    (Path(__file__).resolve().parent.parent / "docs/rnd/forearm_orca.json").write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
