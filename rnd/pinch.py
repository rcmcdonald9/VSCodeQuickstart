"""Pinch / shear / draw-in check over the joint sweeps (R17, D23).  python -m rnd.pinch [--quick] [--joints a,b]

Works on the assembled robot (robot.build(..., covers=True)) and knows nothing about the parts' geometry, so it keeps
working while the arm CAD changes:

1. **Kinematics by experiment.** For every pose key robot.build understands (arm pitch / elbow / wrist per side, head
   pan / tilt, the lift) the robot is rebuilt with that one joint nudged. The parts that moved, grouped by side, give
   the joint's rigid motion (Kabsch fit on part centroids → axis and angle), so a joint is swept by moving the reference
   surface samples, not by rebuilding the CAD. Roll and yaw are not pose keys of robot.build: they come from the
   rnd/swept.py joint definitions (roll-module frame), mapped into each arm by a fit of the roll module onto the robot.
   The lift is a rebuild per height (its bellows change shape). CAD functions are memoised during the run.
2. **Finger probe.** Every part is sampled on its surface (≈ 0.35 points/mm², outward normals). At each pose the free
   space is voxelised (4 mm); a voxel is free when no surface sample lies within 6 mm of its centre (a Ø12 mm probe
   tip fits there), and it is *reachable* when its free region connects to the outside (not the floor). A surface
   point is accessible when a reachable probe centre touches it from its outward side. The probe can bend round
   corners, so this is stricter than a straight ISO 13857 test finger (ESTIMATE: the 4 mm lattice makes the effective
   probe Ø12–16 mm).
3. **Gaps.** For each swept joint, each 20 mm cell of a moving part is tracked against the nearest static part
   (anything that does not move with that joint) at every step. A cell counts if a finger can reach it (the cell and
   its opposite surface both accessible at some step). Rule (R17; ISO 13854 finger 25 mm, ISO 13857 openings ≤ 8 mm,
   commonly cited values, confirm against the standards): the gap is ≤ 8 mm at every step **or** ≥ 25 mm at every
   step; a gap that closes from > 8 into < 25 fails. A gap held constant in 8…25 (within SHEAR_TOL over the sweep:
   two surfaces sliding past each other, nothing closes) is listed as a shear point, not counted. Gaps > 40 mm read
   as open.
   **Reachable samples only (W32a).** A cell's gap at a step is the distance from its nearest *reachable* sample to the
   static part: a moving-surface sample counts when the probe touches it at one step or more of that joint's sweep
   (every moving sample is probed at every step, wherever it is, not only where it is near a static part: a gap that
   closes between two steps from open to below the probe still counts), and the reach flags and the static side come
   from those same samples. Until W32a the gap was the minimum over all of the
   cell's samples while the cell was flagged reachable if any one sample was, so a 20 mm cell that straddles an outside
   surface and an enclosed one (W26a: the upper bone's tie columns, reachable below the neck cup's floor and closed
   inside the cup above it) reported the enclosed surface's gap under the outside surface's flag: a gap no finger can
   be in. The rule asks the question the gate asks, *can a finger be in this gap*, per surface point instead of per
   20 mm box, so it neither depends on where the cell grid falls nor loosens anything a finger can reach: a sample that
   is reachable at any step is kept at every step, including the steps where its gap closes below the probe and the
   probe no longer fits (those are exactly the pinch steps), and a cell whose samples are all reachable is evaluated as
   before. The lift's deformers, resampled at each height, have no sample identity across steps and keep the old
   aggregation. The report lists every row the rule changes (the same sweep aggregated both ways); no tolerance moved.
   **Adaptive static-side sampling (W33c).** A gap is the distance from a moving sample to the nearest *static sample*, so
   at 0.35 samples/mm² (≈ 1.7 mm apart, with random holes) it reads up to ≈ 1 mm long, by an amount that changes as the
   moving point slides past the static samples: a gap that is the same at every step can read with a ≥ 1 mm spread and
   fail as "closing" (W32a: the yaw hood against the rear plate, a ring about the roll axis, 8.8 … 9.9 mm, while at 10 ×
   the density every hood point in the band keeps its gap within 0.27 mm). So every cell whose verdict depends on its
   numbers (min < OPEN + REFINE_PAD and max > CLOSED − REFINE_PAD over the sweep, REFINE_PAD 2 mm > the sampling error) is
   measured again, at every step, against the static parts round it resampled at REFINE × the density (10 ×, ≈ 0.5 mm
   apart: error ≈ 0.1 mm), together with the original samples, so a refined gap is never longer than the sparse one.
   Which static parts: every part that is a cell's nearest at some step or among its 8 nearest static samples. The moving
   side, the reach flags, the cells and every tolerance (CLOSED, OPEN, SHEAR_TOL, BOUND) are unchanged; the lift's
   resampled deformers keep the sparse gap. The report lists every row the refinement changes (same sweep, sparse vs
   refined), next to the W32a table.
4. **Soft parts** (names with bellows / boot / gaiter: TPU 95A or fabric) block the probe but are not pinch
   surfaces; in a rigid joint sweep they keep their reference shape (their folding is not simulated, ESTIMATE).
   **Compliant-cover rule** (wave 5): a TPU 95A boot counts as closing the gaps it covers only if its wall is
   ≥ TPU_WALL_MIN (1.2 mm) and, over the full range of the joint it spans, every free span between where it is fixed
   to one body and where it is fixed to the other stays within ±TPU_STRAIN (40 %) of its as-printed (free) length.
   Basis (ESTIMATE until a coupon test): a pleated elastomer bellows takes its stroke by bending the pleat flanks at the
   folds, not by stretching the wall; moulded rubber and printed-TPU bellows are commonly rated at about 0.5–0.6 × free
   length compressed and 1.4–1.5 × extended, beyond which the folds go flat (stretch) or stack solid (crush, and the boot
   itself becomes a pinch); 40 % keeps the fold-root bending strain of a 1.2–2 mm TPU 95A wall with ≥ 1.5 mm fold radii
   to roughly 10–15 %, well inside its elongation at break (> 400 %) for cyclic life. Each cover declares its spans
   (covers.compliant()); a boot that fails is taken out of the model (it does not block the probe anywhere) and is
   listed with the stroke it would need. A soft part with no declared spans is kept as drawn and listed as not judged.
5. **Draw-in / exposed drive parts.** Belts, pulleys and idlers (draw-in), motors and cartridge cans (R17 "no exposed
   belt or motor") fail if any accessible patch ≥ 30 mm² shows at any step; exposed shafts are listed as warnings.

6. **People-near ranges** (D25): joints with a software soft limit while a person is close (rnd/twin.JR_PEOPLE_NEAR,
   applied by sw/safety.py's people-near mode) are evaluated a second time over the restricted range only (the same
   sweep, its poses inside the restricted range, the soft limit itself added as a pose) and reported as a separate
   column; a scan lists, for each lower limit swept, which of that joint's tier-1 rows still fail.
7. **Soft guards** (PIP_WEDGE_GUARD=skirt; names with tpu_skirt): a TPU skirt that keeps a finger out of a nip whose gap
   cannot be held closed or open. It is never a rigid pass: the gate (items 3 and 5) is computed with the guard taken out
   of the probe model, exactly as without it. A second probe pass per step with the guard in lists the gate's fails that
   the guard alone closes to the probe as **soft-guarded** (a separate count), with the R17 force limit as the second
   barrier: the joint's collision trip must stay under F_PINCH at the guard's smallest radius from the joint axis. The
   guard is judged first (covers.wedge_skirt_rule(): wall ≥ TPU_WALL_MIN, slots between fins ≤ 8 mm, and nowhere a static
   part closer to the hood face than the skirt's folded stack at any angle, so the TPU itself is never crushed); a guard
   that fails is taken out of both passes. Like the boots, it keeps its drawn shape in the rigid sweep (ESTIMATE): where a
   static part runs into a fin the fin is in reality laid over sideways (it still blocks), where the static moves away the
   probe sees the real opening at the fin tips.

Not covered: the gripper's own jaws (a gripper is meant to pinch; force-limited in software), wheel–floor nip,
two-joint combinations (each joint is swept with the others at the reference pose), hair/clothing entanglement.
"""
from __future__ import annotations

import argparse
import functools
import inspect
import json
import re
import sys
import time
from pathlib import Path

import numpy as np

DOCS = Path(__file__).resolve().parent.parent / "docs" / "rnd"
CLOSED, OPEN = 8.0, 25.0          # R17: finger can't enter / finger can't be crushed (mm)
PROBE_R = 6.0                     # Ø12 mm probe
VOX = 4.0                         # voxel (mm)
CELL = 20.0                       # gap-tracking cell on moving parts (mm)
BOUND = 40.0                      # gaps beyond this read as open (mm)
SHEAR_TOL = 1.0                   # a gap varying less than this over the sweep is constant (sliding), mm
DENS = 0.35                       # surface samples per mm²
MIN_PATCH = 30.0                  # mm²: smallest exposed patch counted (noise floor, ESTIMATE)
NUDGE = 7.0                       # deg / mm for the kinematics experiment

REF = {"l": dict(pitch=-30.0, elbow=-60.0, wrist=-20.0), "r": dict(pitch=-30.0, elbow=-60.0, wrist=-20.0),
       "head": dict(pan=0.0, tilt=0.0)}           # a typical working pose; each joint is swept from here
REF_LIFT = 0.75

EXPOSE = [(re.compile(r"belt|pulley|idler"), "belt / pulley (draw-in)", True),
          (re.compile(r"motor"), "motor", True),
          (re.compile(r"(^|_)can($|_)"), "motor can", True),
          (re.compile(r"shaft|spindle"), "rotating shaft", False)]
SKIP_GAP = re.compile(r"jaw|finray|pad_fixed|finger")        # gripper fingers vs each other: gripping, not pinching
COVER = re.compile(r"duct|cover|liner|belly|shield|mast_cap|collar_(top|bot)|spine_pod|back_plate")   # our own covers
SOFT = re.compile(r"bellows|boot|gaiter|tpu_skirt")      # TPU / fabric: blocks the probe, gives under a finger (not a pinch surface)
# Parts drawn as separate CAD entries that form one rigid body (clamped / bonded): a gap row names the body once, so a
# nip is not counted twice because its static side is two entries. W26a: the V-band clamp is its own part (the guide
# shows it closing) but is clamped on the arm-side ferrule (W22a drew them as one solid).
RIGID_GROUPS = {"roll_vband_clamp": "roll_ferrule_m"}
GUARD = re.compile(r"tpu_skirt")  # soft guards (item 7): taken out for the gate, their closures reported as soft-guarded
F_PINCH = 140.0                   # N: R17 contact-force limit (ISO/TS 15066-style), the soft guards' second barrier
TPU_WALL_MIN = 1.2                # mm: thinnest TPU 95A wall that counts as a cover (≈ 3 perimeters of a 0.4 nozzle)
TPU_STRAIN = 0.40                 # free spans of a compliant cover stay within ±40 % of the as-printed length over the stroke
REFINE, REFINE_PAD, REFINE_K = 10.0, 2.0, 8   # W33c (item 3): static-side resampling factor, verdict band pad (mm), nearest samples scanned for parts


def _ranges():
    from .params import BASELINE
    from .twin import JR
    from .parts import upper
    w = BASELINE.arm.wrist_pitch_range_deg
    return {"pitch": JR["pitch"], "elbow": JR["elbow"], "wrist": (-w, w), "roll": JR["roll"], "yaw": JR["yaw"],
            "pan": getattr(upper, "PAN_RANGE", (-90, 90)), "tilt": getattr(upper, "TILT_RANGE", (-30, 30))}


def people_near():
    """{joint: (lo, hi)} deg: the D25 soft limits applied while a person is close (rnd/twin.JR_PEOPLE_NEAR)."""
    from . import twin
    return {k: tuple(float(x) for x in v) for k, v in getattr(twin, "JR_PEOPLE_NEAR", {}).items()}


def judge_compliant(ranges=None):
    """Judge every compliant cover declared by the CAD (covers.compliant()) against the rule in the module docstring.
    Rows: name, part (robot part-name suffix, or None for a design study), joint, wall, worst span (free, min, max),
    compression / extension of the worst span, ok, note."""
    from .parts import covers
    ranges = ranges or _ranges()
    rows = []
    for c in covers.compliant():
        lo, hi = ranges[c["joint"]]
        th = np.linspace(lo, hi, int(round(hi - lo)) + 1)
        worst = (0.0, "none: clears the joint's sweep (no deflection)", 0.0, 0.0, 0.0, 0.0, 0.0)
        for name, L0, f in c["spans"]:
            L = np.array([f(t) for t in th])
            comp, ext = 1 - L.min() / L0, L.max() / L0 - 1
            k = max(comp, ext)
            if k >= worst[0]:
                worst = (k, name, L0, float(L.min()), float(L.max()), comp, ext)
        k, sname, L0, lmin, lmax, comp, ext = worst
        ok = bool(c["wall"] >= TPU_WALL_MIN and k <= TPU_STRAIN + 1e-9)
        rows.append(dict(name=c["name"], part=c.get("part"), joint=c["joint"], range=(lo, hi), wall=c["wall"], span=sname,
                         free=float(L0), min=lmin, max=lmax, comp=float(comp), ext=float(ext), ok=ok, note=c.get("note", "")))
    return rows


def judge_soft_guard():
    """Judge the soft guard (covers.wedge_skirt, PIP_WEDGE_GUARD=skirt) in the roll-module frame over the joint's range at
    1° steps: (a) wall ≥ TPU_WALL_MIN; (b) the slots between fins ≤ CLOSED; (c) no TPU crushed: at every root point of the
    skirt still carrying material, no static part comes closer to the hood face than the skirt's folded stack
    (covers.skirt_stack). Listed, not judged: the largest opening left at the fin tips (the probe sweep tests it), the
    deepest a static part runs into a fin (the fin is laid over), the fin's bending force there, and the second barrier:
    the joint torque at which the contact force at the guard's smallest radius from the joint axis reaches F_PINCH."""
    from . import swept
    from .parts import covers
    r = covers.wedge_skirt_rule()
    mv, st, o, d, (lo, hi) = swept.joints()[r["joint"]]
    sk = covers.wedge_skirt()
    R, G, _ = covers._skirt_field(st, o, step=1.0)
    roots = np.array([q[:3] for q in R])
    nrm = np.array([q[3] for q in R], float)
    kinds = [q[4] for q in R]
    from build123d import Vector
    Ps, _ = _sample(sk, 5)
    sh = covers.WEDGE_SKIRT["sheet"]
    live = np.array([sk.is_inside(Vector(*(p + 0.4 * n))) for p, n in zip(roots, nrm)])   # TPU just off the hood surface
    fin = np.array([k == "fin" and sk.is_inside(Vector(*(p + (sh + 1.0) * n))) for p, n, k in zip(roots, nrm, kinds)])   # a fin stands there
    gmin, gmax = G.min(1), G.max(1)
    stack = np.where(fin, covers.skirt_stack("fin"), covers.skirt_stack("sheet"))
    crushed = live & (gmin < stack - 1e-6)
    reach = np.zeros(len(roots))                                   # fin height off the hood surface along its normal
    for i in np.nonzero(fin)[0]:
        v = Ps - roots[i]
        s_ = v @ nrm[i]
        m = (np.abs(v[:, 0]) <= r["wall"] / 2 + 0.3) & (np.linalg.norm(v - np.outer(s_, nrm[i]), axis=1) <= 1.5 + r["wall"]) & (s_ > 0)
        reach[i] = s_[m].max() if m.any() else 0.0
    tip_open = float(np.max(np.where(fin, gmax - reach, -np.inf))) if fin.any() else 0.0
    intr = np.where(fin, np.clip(reach + sh - gmin, 0.0, None), 0.0)
    i_w = int(np.argmax(intr))
    L, dl = max(reach[i_w] - sh, 0.5), float(intr[i_w])
    I10 = 10.0 * r["wall"] ** 3 / 12                               # per 10 mm of fin height
    f10 = 3 * r["E_mpa"] * I10 * min(dl, L) / L ** 3               # N, small-deflection cantilever (an upper bound for a fold)
    ax = np.asarray(d, float) / np.linalg.norm(d)
    rel = roots[live] - np.asarray(o, float)
    rad = np.linalg.norm(rel - np.outer(rel @ ax, ax), axis=1)
    r_min = float(rad.min()) if len(rad) else 0.0
    ok = bool(r["wall"] >= TPU_WALL_MIN and r["pitch"] - r["wall"] <= CLOSED + 1e-9 and not crushed.any() and live.any())
    return dict(part=r["part"], joint=r["joint"], range=(lo, hi), wall=r["wall"], slot=r["pitch"] - r["wall"],
                roots=int(len(roots)), live=int(live.sum()), trimmed=int((~live).sum()), crushed=int(crushed.sum()),
                stack_margin=float((gmin - stack)[live].min()) if live.any() else 0.0, tip_open=tip_open,
                intrusion=dl, fin_len=float(L), fin_force_10mm=float(f10), r_min=r_min, tau_budget=F_PINCH * r_min / 1000.0,
                mass_g=float(sk.volume * 1.21e-3), ok=ok)


# ---------------------------------------------------------------------------------------------- CAD memo (speed only)
class _Memo:
    """Memoise every function in rnd.parts.* for the run (CAD builders are pure); lists are copied on return."""

    def __enter__(self):
        import importlib
        import pkgutil
        from . import parts
        self.saved = []
        for m in pkgutil.iter_modules(parts.__path__):
            mod = importlib.import_module(f"{parts.__name__}.{m.name}")
            for k, f in list(vars(mod).items()):
                if inspect.isfunction(f) and f.__module__ == mod.__name__ and not k.startswith("__"):
                    self.saved.append((mod, k, f))
                    setattr(mod, k, self._wrap(f))
        return self

    @staticmethod
    def _wrap(f):
        cache = {}

        @functools.wraps(f)
        def g(*a, **kw):
            try:
                key = (a, tuple(sorted(kw.items())))
                hash(key)
                if not all(isinstance(v, (int, float, str, bool, type(None), tuple)) for v in (*a, *kw.values())):
                    raise TypeError
            except TypeError:
                return f(*a, **kw)
            if key not in cache:
                cache[key] = f(*a, **kw)
            r = cache[key]
            return list(r) if isinstance(r, list) else r
        return g

    def __exit__(self, *exc):
        for mod, k, f in self.saved:
            setattr(mod, k, f)


# ---------------------------------------------------------------------------------------------- geometry helpers
def _sample(part, seed, dens=None):
    import trimesh
    try:
        v, t = part.tessellate(0.4, 0.3)
    except AttributeError:                       # W26a: a face with a null triangulation (the W25b palm, mirrored or not):
        from OCP.BRepMesh import BRepMesh_IncrementalMesh   # clean the shape and mesh it once at the same deflection, then retry
        from OCP.BRepTools import BRepTools
        BRepTools.Clean_s(part.wrapped)
        BRepMesh_IncrementalMesh(part.wrapped, 0.4, False, 0.3, True).Perform()
        v, t = part.tessellate(0.4, 0.3)
    if not t:
        return np.zeros((0, 3)), np.zeros((0, 3))
    m = trimesh.Trimesh(np.array([(p.X, p.Y, p.Z) for p in v]), np.array(t), process=False)
    n = max(40, int(m.area * (DENS if dens is None else dens)))
    pts, fi = trimesh.sample.sample_surface(m, n, seed=seed)
    nr = m.face_normals[fi]
    if m.volume < 0:
        nr = -nr
    return np.asarray(pts), np.asarray(nr)


def _centroid(part):
    from build123d import CenterOf
    c = part.center(CenterOf.MASS)
    return np.array([c.X, c.Y, c.Z]), part.volume


def _vsig(part):
    return np.array([(v.X, v.Y, v.Z) for v in part.vertices()]).reshape(-1, 3)


def _kabsch(A, B, proper=True):
    """Best rigid (or, proper=False, orthogonal) map A → B: B ≈ A @ R.T + t."""
    ca, cb = A.mean(0), B.mean(0)
    H = (A - ca).T @ (B - cb)
    U, _, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if proper and np.linalg.det(R) < 0:
        Vt[-1] *= -1
        R = Vt.T @ U.T
    t = cb - ca @ R.T
    return R, t, float(np.sqrt(((A @ R.T + t - B) ** 2).sum(1).max()))


def _rot(axis, deg):
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    th = np.radians(deg)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K


def _axis_angle(R, t):
    """Rotation axis direction, angle (deg) and a point on the axis of x → R x + t."""
    ang = np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1)))
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    u = w / (np.linalg.norm(w) + 1e-12)
    c = np.linalg.lstsq(np.eye(3) - R, t - u * (u @ t), rcond=None)[0]
    return u, ang, c


# ---------------------------------------------------------------------------------------------- the model
class Robot:
    def __init__(self, log=print):
        from .parts import robot
        self.robot, self.log = robot, log
        t0 = time.time()
        self.parts = robot.build(REF_LIFT, REF, covers=True)
        self.compliant = judge_compliant()
        bad = [r["part"] for r in self.compliant if r["part"] and not r["ok"]]
        self.guards = [n for n, _, _ in self.parts if GUARD.search(n)]
        self.guard_rule = judge_soft_guard() if self.guards else None
        if self.guard_rule and not self.guard_rule["ok"]:
            bad.append(self.guard_rule["part"])
        self.dropped = [n for n, _, _ in self.parts if any(_strip(n) == b for b in bad)]
        judged = {r["part"] for r in self.compliant if r["part"]} | ({self.guard_rule["part"]} if self.guard_rule else set())
        self.unjudged = sorted({_strip(n) for n, _, _ in self.parts if SOFT.search(n) and _strip(n) not in judged})
        self.names = [n for n, _, _ in self.parts]
        self.frames = {}    # (joint, side) -> (R, t): roll-module frame → robot (swept_joints' fit; --diag reports in that frame)
        self.idx = {n: i for i, n in enumerate(self.names)}
        self.cen, self.sig = {}, {}
        for n, p, _ in self.parts:
            self.cen[n] = _centroid(p)
            self.sig[n] = _vsig(p)
        self.pts, self.nrm, self.pid = [], [], []
        ng = 0
        for i, (n, p, _) in enumerate(self.parts):
            seed = 100000 + i if n in self.guards else i - ng          # guards don't shift the other parts' sampling seeds
            ng += n in self.guards
            P, N = _sample(p, seed) if n not in self.dropped else (np.zeros((0, 3)), np.zeros((0, 3)))   # a boot that fails the
            self.pts.append(P); self.nrm.append(N); self.pid.append(np.full(len(P), i))
        self.offs = np.cumsum([0] + [len(p) for p in self.pts])
        self.P = np.concatenate(self.pts); self.N = np.concatenate(self.nrm); self.I = np.concatenate(self.pid)
        self.gmask = np.isin(self.I, [self.idx[n] for n in self.guards if n not in self.dropped])   # live soft-guard samples
        self.filler = int(np.nonzero(~self.gmask)[0][0]) if self.gmask.any() else 0
        # rule closes nothing: it stays in the part list (same sampling seeds for the rest) with no surface samples
        self.log(f"reference build + {len(self.P):,} surface samples on {len(self.parts)} parts in {time.time() - t0:.0f} s"
                 + (f"; compliant covers taken out: {', '.join(self.dropped)}" if self.dropped else ""))

    def moved(self, parts, tol=0.05):
        """{name: (centroid, volume)} of the parts that differ from the reference: compared by their topological
        vertices, so a part turning about its own axis (centroid and box unchanged) still counts as moving."""
        from scipy.spatial import cKDTree
        out = {}
        for n, p, _ in parts:
            s0 = self.sig.get(n)
            s = _vsig(p)
            if s0 is None or len(s) != len(s0) or (len(s) and cKDTree(s0).query(s)[0].max() > tol):
                out[n] = _centroid(p)
        return out

    def groups(self, moved, sides):
        g = {}
        for n in moved:
            k = next((s for s in sides if n.startswith(f"{s}_")), "other")
            g.setdefault(k, []).append(n)
        return g


def rotary_joints(rb, ranges, wanted):
    """[(joint, [(side, member names, u, c, sense)], (lo, hi), {side: ref angle})] from nudge builds."""
    out, skipped = [], []
    arm_sides = [s for s in REF if s != "head"]
    for key in ("pitch", "elbow", "wrist", "pan", "tilt"):
        if wanted and key not in wanted:
            continue
        holders = [s for s, d in REF.items() if key in d]
        poses = {s: dict(d) for s, d in REF.items()}
        lo, hi = ranges[key]
        for s in holders:
            poses[s][key] = REF[s][key] + (NUDGE if REF[s][key] + NUDGE <= hi else -NUDGE)
        mv = rb.moved(rb.robot.build(REF_LIFT, poses, covers=True))
        if not mv:
            skipped.append(key)
            continue
        bodies = []
        for side, members in rb.groups(mv, arm_sides).items():
            if len(members) < 3:
                continue
            A = np.array([rb.cen[n][0] for n in members]); B = np.array([mv[n][0] for n in members])
            R, t, res = _kabsch(A, B)
            u, ang, c = _axis_angle(R, t)
            ref_side = side if side in holders else holders[0]
            d = poses[ref_side][key] - REF[ref_side][key]
            if res > 0.5 or ang < 0.2:
                rb.log(f"  {key}/{side}: not a clean rotation (residual {res:.2f} mm, {ang:.2f}°): skipped")
                continue
            bodies.append((side, members, u, c, ang / d, REF[ref_side][key]))
            rb.log(f"  {key}/{side}: {len(members)} parts, axis {np.round(u, 3)} through {np.round(c, 1)}, fit {res:.3f} mm")
        out.append((key, bodies, (lo, hi)))
    return out, skipped


def swept_joints(rb, ranges, wanted):
    """Roll / yaw from rnd/swept.py's joint sets (roll-module frame), mapped into each arm by a fit of the module."""
    from . import swept
    from .parts import covers, roll
    out = []
    try:
        J = swept.joints()
    except Exception as e:                                  # the arm CAD is being changed: report, don't crash
        rb.log(f"  swept.joints() failed ({e}); roll / yaw not swept")
        return out
    mod = {n: _centroid(p)[0] for n, p, _ in roll.module()}
    riders = {n for n, _, _ in covers.roll_frame()}         # covers riding on the roll output
    for key, (mv, st, o, d, (lo, hi)) in J.items():
        if wanted and key not in wanted:
            continue
        mnames = {n for n, _ in mv}
        bodies = []
        for side in [s for s in REF if s != "head"]:
            common = [n for n in mod if f"{side}_roll_{n}" in rb.cen]
            A = np.array([mod[n] for n in common]); B = np.array([rb.cen[f"{side}_roll_{n}"][0] for n in common])
            R, t, res = _kabsch(A, B, proper=False)
            if res > 0.5:
                rb.log(f"  {key}/{side}: roll module does not map onto the robot (residual {res:.2f} mm): skipped")
                continue
            members = [f"{side}_roll_{n}" for n in mnames if not n.startswith("arm_") and f"{side}_roll_{n}" in rb.idx]
            if any(n.startswith("arm_") for n in mnames):
                members += [n for n in rb.names if n.startswith(f"{side}_arm_")]
            if key == "roll":
                members += [f"{side}_roll_{n}" for n in riders if f"{side}_roll_{n}" in rb.idx]
            u = R @ np.asarray(d, float); c = R @ np.asarray(o, float) + t
            sense = float(np.linalg.det(R))                 # a mirrored arm turns the other way about the mapped axis
            bodies.append((side, sorted(set(members)), u, c, sense, 0.0))
            rb.frames[(key, side)] = (R, t)
            rb.log(f"  {key}/{side}: {len(set(members))} parts from rnd/swept.py, fit {res:.3f} mm")
        out.append((key, bodies, (lo, hi)))
    return out


# ---------------------------------------------------------------------------------------------- probe accessibility
def accessible(P, N, test_idx, extra_bound=None):
    """Bool per test_idx: a reachable Ø12 probe centre touches the point from its outward side."""
    from scipy import ndimage
    from scipy.spatial import cKDTree
    lo = P.min(0) - 4 * VOX; hi = P.max(0) + 4 * VOX
    lo[2] = max(lo[2], 0.0)                                                   # the floor
    shape = np.ceil((hi - lo) / VOX).astype(int) + 1
    ijk = np.floor((P - lo) / VOX).astype(int)
    ijk = np.clip(ijk, 0, shape - 1)
    occ = np.zeros(shape, bool)
    occ[ijk[:, 0], ijk[:, 1], ijk[:, 2]] = True
    ball = np.array([[[(i * i + j * j + k * k) <= 4 for k in range(-2, 3)] for j in range(-2, 3)] for i in range(-2, 3)])
    band = ndimage.binary_dilation(occ, ball) & ~occ                          # centres within ≈ 8 mm of a surface
    bi = np.argwhere(band)
    bc = lo + (bi + 0.5) * VOX
    tree = cKDTree(P)
    dist, _ = tree.query(bc, distance_upper_bound=PROBE_R)
    blocked = np.zeros(shape, bool)
    bb = bi[np.isfinite(dist)]
    blocked[bb[:, 0], bb[:, 1], bb[:, 2]] = True
    free = ~occ & ~blocked
    lab, _ = ndimage.label(free)
    edge = np.unique(np.concatenate([lab[0].ravel(), lab[-1].ravel(), lab[:, 0].ravel(), lab[:, -1].ravel(), lab[:, :, -1].ravel()]))
    edge = edge[edge > 0]
    reach = np.isin(lab, edge)
    ri = np.argwhere(reach & band)
    if not len(ri):
        return np.zeros(len(test_idx), bool)
    rc = lo + (ri + 0.5) * VOX
    rt = cKDTree(rc)
    q, nq = P[test_idx], N[test_idx]
    d, j = rt.query(q, k=6, distance_upper_bound=PROBE_R + VOX * 0.87)
    ok = np.zeros(len(q), bool)
    for c in range(d.shape[1]):
        v = np.isfinite(d[:, c])
        jj = np.where(v, j[:, c], 0)
        ok |= v & (((rc[jj] - q) * nq).sum(1) > 0)
    return ok


def access2(rb, P, N, test_idx):
    """(rigid, soft) accessibility of test_idx: rigid = the soft guards taken out (their samples moved onto a sample of
    another part, so the voxel grid and every other sample are unchanged), soft = as modelled. Without a live guard both
    are the same pass."""
    if not rb.gmask.any():
        a = accessible(P, N, test_idx)
        return a, a
    Pr = P.copy()
    Pr[rb.gmask] = P[rb.filler]
    return accessible(Pr, N, test_idx), accessible(P, N, test_idx)


# ---------------------------------------------------------------------------------------------- sweep
def _steps(lo, hi, step):
    s = list(np.arange(lo, hi, step)) + [hi]
    return [float(v) for v in s]


class Tracker:
    """Per joint: gap history of every (moving cell, static part), probe reach, and exposure of drive parts."""

    def __init__(self, rb):
        self.rb = rb
        self.gaps = {}      # joint -> {(cell key, static part): [list of (pose, gap, reach)]}
        self.legacy = {}    # the same under the pre-W32a aggregation (gap over all of a cell's samples), for the comparison
        self.sparse = {}    # W33c: the W32a rule on the sparse static samples (before the adaptive refinement), for the comparison
        self.refined = {}   # W33c: joint -> refinement stats (cells, samples, static parts resampled, largest correction)
        self.expo = {}      # part name -> (max accessible area mm², joint, pose)
        self.sets = {}      # (joint, side) -> names moving with it (the kinematic tree, from the experiments)
        self.deform = set()
        self.bufs = None    # --diag: joint -> the sweep's per-step sample records (run_joint), kept for diagnose()

    def expose_idx(self):
        rb = self.rb
        out = []
        for i, n in enumerate(rb.names):
            if not COVER.search(n) and any(rx.search(_strip(n)) for rx, _, _ in EXPOSE):
                out.append(np.arange(rb.offs[i], rb.offs[i + 1]))
        return np.concatenate(out) if out else np.zeros(0, int)

    def record_exposure(self, acc_idx, acc, joint, pose):
        rb = self.rb
        ids = rb.I[acc_idx[acc]]
        cnt = np.bincount(ids, minlength=len(rb.names))
        for i in np.nonzero(cnt)[0]:
            a = cnt[i] / DENS
            n = rb.names[i]
            if a > self.expo.get(n, (0,))[0]:
                self.expo[n] = (a, joint, pose)


def _cells(hist, b, keep=None):
    """One step's records → per cell: the nearest static surface over the cell's samples (all, or `keep`), its part, and
    the reach flags (any moving sample accessible and any of their nearest static samples accessible)."""
    sel = slice(None) if keep is None else keep
    k, sp, dd, am, as_, ams, ass = (b[n][sel] for n in ("k", "sp", "dd", "am", "as_", "ams", "ass"))
    if not len(k):
        return
    order = np.lexsort((dd, k))                         # per cell: the nearest static surface, whichever part
    k, sp, dd, am, as_, ams, ass = k[order], sp[order], dd[order], am[order], as_[order], ams[order], ass[order]
    brk = np.nonzero(np.r_[True, k[1:] != k[:-1]])[0]
    ra = np.logical_or.reduceat(am, brk) & np.logical_or.reduceat(as_, brk)
    rs = np.logical_or.reduceat(ams, brk) & np.logical_or.reduceat(ass, brk)
    for b0, r, r2 in zip(brk, ra, rs):
        hist.setdefault(int(k[b0]), []).append((b["pose"], float(dd[b0]), int(sp[b0]), bool(r), bool(r2)))


def _aggregate(tr, joint, buf, poses):
    """W32a (docstring item 3): a cell's gap at each step is taken over its **reachable samples** only: the moving-surface
    samples the probe touches at one step or more of this sweep, wherever the sample is at that step (b["touch"]: every
    moving sample is probed, not only those near a static part; sid ≥ 0: a sample index that is the same point at every
    step; sid −1: the lift's resampled deformers, kept as before). Their reach flags and nearest static samples come from
    the same samples. The pre-W32a aggregation (every sample of the cell) goes to tr.legacy for the comparison."""
    hist, old, sp = tr.gaps.setdefault(joint, {}), tr.legacy.setdefault(joint, {}), tr.sparse.setdefault(joint, {})
    ever = np.unique(np.concatenate([b["touch"] for b in buf if "touch" in b] + [np.zeros(0, int)]))
    for b in buf:
        if "k" not in b:
            continue                                     # a touch-only record (run_lift)
        keep = (b["sid"] < 0) | np.isin(b["sid"], ever)
        _cells(old, b)
        _cells(hist, b, keep)
        _cells(sp, dict(b, dd=b.get("dd0", b["dd"]), sp=b.get("sp0", b["sp"])), keep)   # W33c: before the refinement
    if tr.bufs is not None:
        tr.bufs[joint] = buf
    for h in (hist, old, sp):
        h.setdefault("_poses", []).extend(poses)


def _refine_static(rb, tr, joint, bodies, angles, buf, sidx, stree):
    """W33c (docstring item 3): re-measure the gaps of every cell whose verdict depends on its numbers against the static
    parts round it resampled at REFINE × DENS (plus the original samples). Rewrites buf's dd / sp in place (dd0 / sp0 keep
    the sparse values)."""
    from scipy.spatial import cKDTree
    recs = [b for b in buf if "k" in b]
    if not recs:
        return
    cmin, cmax, seen = {}, {}, {}
    for b in recs:                                       # per cell: its gap at each step (nearest over its samples)
        o = np.lexsort((b["dd"], b["k"]))
        k, d = b["k"][o], b["dd"][o]
        brk = np.nonzero(np.r_[True, k[1:] != k[:-1]])[0]
        for kk, dd in zip(k[brk].tolist(), d[brk].tolist()):
            cmin[kk] = min(cmin.get(kk, BOUND), dd)
            cmax[kk] = max(cmax.get(kk, 0.0), dd)
            seen[kk] = seen.get(kk, 0) + 1
    n = len(recs)
    cand = np.array([kk for kk in cmin if cmin[kk] < OPEN + REFINE_PAD and (cmax[kk] if seen[kk] == n else BOUND) > CLOSED - REFINE_PAD], dtype=np.int64)
    if not len(cand):
        tr.refined[joint] = dict(cells=0, samples=0, parts=[], shift=0.0)
        return
    sel = [np.isin(b["k"], cand) for b in recs]
    body_of = {}
    for bi, (side, mem, u, c, sense, ref) in enumerate(bodies):
        for nm in mem:
            body_of[rb.idx[nm]] = bi

    def place(th, ids):
        P = rb.P[ids].copy()
        bb = np.array([body_of.get(int(i), -1) for i in rb.I[ids]])
        for bi, (side, mem, u, c, sense, ref) in enumerate(bodies):
            m = bb == bi
            if m.any():
                R = _rot(u, (th - ref) * sense)
                P[m] = (rb.P[ids[m]] - c) @ R.T + c
        return P

    parts = set()
    for b, m in zip(recs, sel):                          # static parts round the candidates: nearest + REFINE_K nearest samples
        if not m.any():
            continue
        parts |= set(b["sp"][m].tolist())
        _, jj = stree.query(place(b["pose"], b["sid"][m]), k=REFINE_K, distance_upper_bound=BOUND)
        jj = jj[jj < len(sidx)]
        parts |= set(rb.I[sidx[jj]].tolist())
    Pd, Id = [rb.P[sidx]], [rb.I[sidx]]
    for pi in sorted(parts):
        name, part, _ = rb.parts[pi]
        P_, _ = _sample(part, 700000 + pi, DENS * REFINE)
        Pd.append(P_); Id.append(np.full(len(P_), pi))
    Pd, Id = np.concatenate(Pd), np.concatenate(Id)
    dtree = cKDTree(Pd)
    shift, ns = 0.0, 0
    for b, m in zip(recs, sel):
        if not m.any():
            continue
        d, j = dtree.query(place(b["pose"], b["sid"][m]), distance_upper_bound=BOUND)
        b["dd0"], b["sp0"] = b["dd"].copy(), b["sp"].copy()
        ok = np.isfinite(d)
        dd, spp = b["dd"][m], b["sp"][m]
        shift = max(shift, float(np.max(dd[ok] - d[ok], initial=0.0)))
        dd[ok], spp[ok] = np.minimum(dd[ok], d[ok]), np.where(d[ok] <= dd[ok], Id[np.where(ok, j, 0)][ok], spp[ok])
        b["dd"][m], b["sp"][m] = dd, spp
        ns += int(m.sum())
    tr.refined[joint] = dict(cells=int(len(cand)), samples=ns, parts=sorted(rb.names[i] for i in parts), shift=round(shift, 3), static=int(len(Pd)))
    rb.log(f"    {joint}: refined {len(cand):,} cells ({ns:,} sample-steps) against {len(parts)} static parts at {REFINE:g} × density "
           f"({len(Pd):,} static samples); largest correction {shift:.2f} mm")


def run_joint(rb, tr, joint, bodies, angles, quick):
    """Sweep one rotary joint (all sides together) and record gaps + exposure."""
    from scipy.spatial import cKDTree
    mov_ids = sorted({rb.idx[n] for _, mem, *_ in bodies for n in mem})
    if not mov_ids:
        return
    mmask = np.isin(rb.I, mov_ids)
    soft = np.array([bool(SOFT.search(n)) for n in rb.names])
    skip = np.array([bool(SKIP_GAP.search(n)) for n in rb.names]) | soft
    sidx = np.nonzero(~mmask & ~soft[rb.I])[0]
    stree = cKDTree(rb.P[sidx])
    midx = np.nonzero(mmask & ~skip[rb.I])[0]
    cell = np.floor(rb.P[midx] / CELL).astype(np.int64)
    ckey = (rb.I[midx].astype(np.int64) << 42) ^ ((cell[:, 0] & 0x3FFF) << 28) ^ ((cell[:, 1] & 0x3FFF) << 14) ^ (cell[:, 2] & 0x3FFF)
    side_of = {}
    for b, (side, mem, u, c, sense, ref) in enumerate(bodies):
        for n in mem:
            side_of[rb.idx[n]] = b
    eidx = tr.expose_idx()
    buf = []
    for th in angles:
        P = rb.P.copy(); N = rb.N.copy()
        for b, (side, mem, u, c, sense, ref) in enumerate(bodies):
            sel = np.isin(rb.I, [rb.idx[n] for n in mem])
            R = _rot(u, (th - ref) * sense)
            P[sel] = (rb.P[sel] - c) @ R.T + c
            N[sel] = rb.N[sel] @ R.T
        d, j = stree.query(P[midx], distance_upper_bound=BOUND)
        near = np.isfinite(d)
        sj = sidx[np.where(near, j, 0)]
        # W32a: every moving sample is probed at every step (not only those within BOUND of a static part), so a surface a
        # finger can touch while it is far from the static side counts as reachable for the steps where its gap closes
        test = np.unique(np.concatenate([midx, sj[near], eidx]))
        acc_all, acc_soft = access2(rb, P, N, test)
        acc = dict(zip(test.tolist(), acc_all.tolist()))
        accs = dict(zip(test.tolist(), acc_soft.tolist()))
        tr.record_exposure(test, acc_all, joint, th)
        am = np.array([acc.get(i, False) for i in midx[near]])
        as_ = np.array([acc.get(i, False) for i in sj[near]])
        ams = np.array([accs.get(i, False) for i in midx[near]])
        ass = np.array([accs.get(i, False) for i in sj[near]])
        touch = midx[acc_all[np.searchsorted(test, midx)]]                 # moving samples the probe touches at this step
        buf.append(dict(pose=th, k=ckey[near], sid=midx[near], sp=rb.I[sj[near]], dd=d[near], am=am.astype(bool), as_=as_.astype(bool),
                        ams=ams.astype(bool), ass=ass.astype(bool), touch=touch))
        rb.log(f"    {joint} {th:7.1f}: {near.sum():,} moving samples within {BOUND:.0f} mm, {int(acc_all.sum()):,} accessible"
               + (f" ({int(acc_soft.sum()):,} with the soft guards)" if rb.gmask.any() else ""))
    _refine_static(rb, tr, joint, bodies, angles, buf, sidx, stree)        # W33c: adaptive static-side sampling (item 3)
    _aggregate(tr, joint, buf, list(angles))


def lift_membership(rb, tr, lifts):
    """Rebuild per height: which parts ride the lift (rigid), which change shape or come and go (bellows)."""
    builds, rigid_n, deform_n = {}, set(), set()
    for L in lifts:
        parts = rb.robot.build(L, REF, covers=True)
        builds[L] = {n: p for n, p, _ in parts}
        dz = (L - REF_LIFT) * 1000
        for n, (c, v) in rb.moved(parts).items():
            if n not in rb.cen:
                continue
            c0, v0 = rb.cen[n]
            if abs(v - v0) < 1e-3 * max(v0, 1) and np.allclose(c - c0, (0, 0, dz), atol=0.2):
                rigid_n.add(n)
            else:
                deform_n.add(n)
        deform_n |= {n for n in rb.names if n not in builds[L]}            # present at some heights only
    rigid_n -= deform_n
    tr.sets[("lift", "-")] = set(rigid_n)
    tr.deform = set(deform_n)
    return builds, rigid_n, deform_n


def run_lift(rb, tr, lifts, membership):
    """Prismatic lift: rigid movers translate, deformers are resampled at each height."""
    from scipy.spatial import cKDTree
    buf = []
    soft = np.array([bool(SOFT.search(n)) for n in rb.names])
    skip = np.array([bool(SKIP_GAP.search(n)) for n in rb.names]) | soft
    builds, rigid_n, deform_n = membership
    rigid = [rb.idx[n] for n in rigid_n]
    for L in lifts:
        dz = (L - REF_LIFT) * 1000
        P = rb.P.copy(); N = rb.N.copy()
        P[np.isin(rb.I, rigid)] += (0, 0, dz)
        dsel = np.isin(rb.I, [rb.idx[n] for n in deform_n])
        newP, newN, newI = [P[~dsel]], [N[~dsel]], [rb.I[~dsel]]
        deform = sorted(n for n in deform_n if n in builds[L])
        for n in deform:                                    # deformers: fresh samples at this height
            Pd, Nd = _sample(builds[L][n], rb.idx[n])
            newP.append(Pd); newN.append(Nd); newI.append(np.full(len(Pd), rb.idx[n]))
        P, N, I = np.concatenate(newP), np.concatenate(newN), np.concatenate(newI)
        movers = np.isin(I, rigid)
        dmask = np.isin(I, [rb.idx[n] for n in deform])
        statm = ~movers & ~dmask
        # pairs: mover vs static, mover vs deformer, deformer vs static (each a "body" against the rest)
        pairs = [(movers, statm | dmask), (dmask, statm)]
        expo_ids = [rb.idx[n] for n in rb.names if not COVER.search(n) and any(rx.search(_strip(n)) for rx, _, _ in EXPOSE)]
        tests = [np.nonzero(np.isin(I, expo_ids))[0]]
        mv_all = np.nonzero(movers & ~dmask & ~skip[I])[0]               # W32a: every rigid mover sample is probed (see run_joint)
        tests.append(mv_all)
        recs = []
        for a, b in pairs:
            ai = np.nonzero(a & ~skip[I])[0]; bi = np.nonzero(b & ~soft[I])[0]
            if not len(ai) or not len(bi):
                continue
            d, j = cKDTree(P[bi]).query(P[ai], distance_upper_bound=BOUND)
            near = np.isfinite(d)
            recs.append((ai[near], bi[np.where(near, j, 0)][near], d[near]))
            tests += [ai[near], bi[np.where(near, j, 0)][near]]
        test = np.unique(np.concatenate(tests))
        gm = np.isin(I, [rb.idx[n] for n in rb.guards if n not in rb.dropped])
        if gm.any():                                         # as access2: the gate pass without the soft guards
            Pr = P.copy()
            Pr[gm] = P[int(np.nonzero(~gm)[0][0])]
            acc_all, acc_soft = accessible(Pr, N, test), accessible(P, N, test)
        else:
            acc_all = acc_soft = accessible(P, N, test)
        acc = dict(zip(test.tolist(), acc_all.tolist()))
        accs = dict(zip(test.tolist(), acc_soft.tolist()))
        ids = I[test[acc_all]]
        cnt = np.bincount(ids, minlength=len(rb.names))
        for i in np.nonzero(cnt)[0]:
            a = cnt[i] / DENS
            if a > tr.expo.get(rb.names[i], (0,))[0]:
                tr.expo[rb.names[i]] = (a, "lift", L)
        for ai, bj, d in recs:
            # cell key from the reference position of rigid movers; deformers: one cell per part
            ref = P[ai] - np.where(np.isin(I[ai], rigid)[:, None], (0, 0, dz), 0)
            cell = np.floor(ref / CELL).astype(np.int64)
            cell[np.isin(I[ai], [rb.idx[n] for n in deform])] = 0
            k = (I[ai].astype(np.int64) << 42) ^ ((cell[:, 0] & 0x3FFF) << 28) ^ ((cell[:, 1] & 0x3FFF) << 14) ^ (cell[:, 2] & 0x3FFF)
            am = np.array([acc.get(i, False) for i in ai]); as_ = np.array([acc.get(i, False) for i in bj])
            ams = np.array([accs.get(i, False) for i in ai]); ass = np.array([accs.get(i, False) for i in bj])
            # sample identity across heights (_aggregate): the non-deformer samples keep their index (P[~dsel] comes first,
            # in the same order at every height); a deformer is resampled per height, so its samples get −1 (as before W32a)
            sid = np.where(dmask[ai], -1, ai)
            buf.append(dict(pose=L, k=k, sid=sid, sp=I[bj], dd=d, am=am.astype(bool), as_=as_.astype(bool), ams=ams.astype(bool), ass=ass.astype(bool)))
        buf.append(dict(touch=mv_all[acc_all[np.searchsorted(test, mv_all)]]))   # W32a: this height's touched mover samples
        rb.log(f"    lift {L:.2f} m: {len(rigid)} parts ride the lift, deforming: {', '.join(deform) or 'none'}, {int(acc_all.sum()):,} accessible")
    _aggregate(tr, "lift", buf, list(lifts))


# ---------------------------------------------------------------------------------------------- evaluation + report
def _strip(n):
    return n[2:] if n[:2] in ("l_", "r_") else n


def _tree(rb, tr):
    """Kinematic tree from the experiments. For each moving body (joint, side): its parent link = the smallest body
    that strictly contains it, minus itself and minus sibling bodies (the other arm); the root's parent is everything
    that moves with nothing. The child link = the body minus the bodies nested in it."""
    ALL = set(rb.names)
    sets = tr.sets
    parent, child = {}, {}
    for k, M in sets.items():
        sups = [S for S in sets.values() if M < S]
        Sp = min(sups, key=len) if sups else ALL
        sib = set().union(*[S for S in sets.values() if S <= Sp and not (S & M)])
        parent[k] = Sp - M - sib
        child[k] = M - set().union(*[S for S in sets.values() if S < M])
    return parent, child


def evaluate(rb, tr, window=None, joints=None, soft=False, legacy=False, sparse=False):
    """Rows per location (joint, moving part, static part). Tier 1 (counted, R17): the moving body against its parent
    link (the joint's own nips: elbow fold, shoulder–torso, wrist–forearm, head–neck), and for the lift the carriage
    body against the mast, base, head and bellows. Tier 2 (listed): everything else, e.g. a hand reaching the base
    at an extreme yaw or a hanging arm on the base rim at the lowest lift; those are clamping zones handled by the
    planner's keep-outs and force limiting (D23 (5)), not by cover geometry.
    window: {joint: (lo, hi)} evaluates those joints over the poses inside the window only (people-near ranges);
    joints: evaluate only these joints; soft: probe reach with the soft guards in (item 7), not the gate's;
    legacy: the pre-W32a cell aggregation (tr.legacy: the gap over all of a cell's samples), for the comparison only;
    sparse: the W32a rule on the sparse static samples, before W33c's adaptive refinement (tr.sparse), for the comparison only."""
    parent, child = _tree(rb, tr)
    rows = {}
    for joint, hist in (tr.legacy if legacy else tr.sparse if sparse else tr.gaps).items():
        if joints is not None and joint not in joints:
            continue
        wlo, whi = (window or {}).get(joint, (-np.inf, np.inf))
        inside = lambda p_: wlo - 1e-6 <= p_ <= whi + 1e-6
        poses = [p_ for p_ in hist.get("_poses", []) if inside(p_)]
        for key, h in hist.items():
            if key == "_poses":
                continue
            h = [e for e in h if inside(e[0])]
            if not h:
                continue
            mp = key >> 42
            ri = 4 if soft else 3
            if not any(e[ri] for e in h):
                continue                                     # never reachable by the probe
            seen = {}
            for p_, g_, s_, *_ in h:                         # lift: movers and deformers are separate passes
                if p_ not in seen or g_ < seen[p_][0]:
                    seen[p_] = (g_, s_)
            g = [seen.get(p_, (BOUND, -1))[0] for p_ in poses]
            mn, mx = min(g), max(g)
            sp = seen.get(poses[int(np.argmin(g))], (BOUND, -1))[1]
            if mn >= OPEN:
                continue
            shear = (mx - mn) < SHEAR_TOL and not (mx <= CLOSED or mn >= OPEN)
            ok = mx <= CLOSED or mn >= OPEN or shear
            a, b = rb.names[mp], rb.names[sp]
            bodies = [k for k in tr.sets if k[0] == joint and a in tr.sets[k]]
            if a in tr.deform:
                tier = 1
            elif bodies:
                k = bodies[0]
                tier = 1 if (b in parent[k] or b in tr.deform) and (joint != "lift" or a in child[k]) else 2
            else:
                tier = 2
            loc = (joint, _strip(a), RIGID_GROUPS.get(_strip(b), _strip(b)), tier)
            side = a[:1] if a[:2] in ("l_", "r_") else "-"
            cur = rows.get(loc)
            if cur is None or (not ok and cur["ok"]) or (ok == cur["ok"] and mn < cur["min"]):
                rows[loc] = dict(joint=joint, moving=loc[1], static=loc[2], tier=tier, min=mn, max=mx, ok=ok, shear=shear,
                                 at=poses[int(np.argmin(g))], sides=set((cur or {}).get("sides", set())) | {side})
            else:
                cur["sides"].add(side)
    gaps = sorted(rows.values(), key=lambda r: (r["tier"], r["ok"], r["joint"], r["min"]))
    expo = []
    for n, (a, j, p) in sorted(tr.expo.items(), key=lambda kv: -kv[1][0]):
        if COVER.search(n):
            continue
        for rx, kind, hard in EXPOSE:
            if rx.search(_strip(n)):
                if a >= MIN_PATCH:
                    expo.append(dict(part=n, kind=kind, area=a, joint=j, at=p, ok=not hard, hard=hard))
                break
    return gaps, expo


def _loc(r):
    return (r["joint"], r["moving"], r["static"], r["tier"])


def _mx(v):
    return "> 40" if v >= BOUND else f"{v:.1f}"


def _mark(r):
    return "⚠️ shear" if r.get("shear") else ("✅" if r["ok"] else "❌")


def _gap_table(rows, pn=None):
    """pn: (window, {loc: row}) adds a people-near column (the same location over the restricted range)."""
    head = "| Joint | Moving part | Static part | Sides | Min gap (mm) | Max gap (mm) | Min at | |"
    rule = "|---|---|---|---|---|---|---|---|"
    if pn:
        head += " People near (D25) |"
        rule += "---|"
    L = [head, rule]
    for r in rows:
        line = f"| {r['joint']} | {r['moving']} | {r['static']} | {'/'.join(sorted(r['sides']))} | {r['min']:.1f} | {_mx(r['max'])} | {r['at']:.4g} | {_mark(r)} |"
        if pn:
            win, pmap = pn
            q = pmap.get(_loc(r))
            if r["joint"] not in win:
                cell = "same"
            elif q is None:
                cell = "≥ 25 (or out of reach) ✅"
            else:
                cell = f"{q['min']:.1f} … {_mx(q['max'])} {_mark(q)}"
            line += f" {cell} |"
        L.append(line)
    return L if rows else L + ["| none | | | | | | | ✅ |" + (" |" if pn else "")]


def people_near_scan(rb, tr, pn):
    """{joint: [{lower, fails, rows}]}: for each swept pose L up to the people-near upper limit, that joint's tier-1 fails
    over L…hi (which lower soft limit closes which nip; the evidence for the D25 roll limit)."""
    out = {}
    for j, (lo, hi) in pn.items():
        poses = sorted(p_ for p_ in tr.gaps.get(j, {}).get("_poses", []) if p_ < hi)
        rows = []
        for L in poses:
            g, _ = evaluate(rb, tr, {j: (L, hi)}, joints={j})
            f = [r for r in g if r["tier"] == 1 and not r["ok"]]
            rows.append(dict(lower=float(L), fails=len(f), rows=[dict(moving=r["moving"], static=r["static"], min=r["min"], max=r["max"]) for r in f]))
        out[j] = rows
    return out


def _rule_diff(new, old):
    """W32a: rows (gate or people-near) whose result differs between the reachable-sample aggregation and the old one."""
    o, n = {_loc(r): r for r in old}, {_loc(r): r for r in new}
    same = lambda a, b: a is not None and b is not None and all(abs(a[k] - b[k]) < 1e-9 for k in ("min", "max")) and a["ok"] == b["ok"] and a["shear"] == b["shear"]
    cell = lambda r: None if r is None else dict(min=r["min"], max=r["max"], ok=r["ok"], shear=r["shear"], at=r["at"], mark=_mark(r))
    return [dict(joint=loc[0], moving=loc[1], static=loc[2], tier=loc[3], old=cell(o.get(loc)), new=cell(n.get(loc)))
            for loc in sorted(set(o) | set(n), key=lambda x: (x[3], x[0], x[1], x[2])) if not same(o.get(loc), n.get(loc))]


def _worst_cell(rb, tr, r, poses):
    """The cell behind a failing row: (min, max, key, {pose: (gap, static part, reach)}, side), the row's own aggregation
    (evaluate) restricted to `poses`, or None."""
    hist, best = tr.gaps[r["joint"]], None
    for side in sorted(r["sides"]):
        ia = rb.idx.get(r["moving"] if side == "-" else f"{side}_{r['moving']}")
        for k, h in hist.items():
            if k == "_poses" or (k >> 42) != ia:
                continue
            seen = {}
            for p_, g_, s_, ra, _ in h:
                if p_ in poses and (p_ not in seen or g_ < seen[p_][0]):
                    seen[p_] = (g_, s_, ra)
            if not any(v[2] for v in seen.values()):
                continue
            g = [seen.get(p_, (BOUND, -1, False))[0] for p_ in poses]
            mn, mx = min(g), max(g)
            if mn >= OPEN or mx <= CLOSED or mx - mn < SHEAR_TOL:
                continue
            s_ = seen[poses[int(np.argmin(g))]][1]
            if RIGID_GROUPS.get(_strip(rb.names[s_]), _strip(rb.names[s_])) != r["static"]:
                continue
            if best is None or mn < best[0]:
                best = (mn, mx, k, seen, side)
    return best


def diagnose(rb, tr):
    """--diag (diagnostics only; no rule, tolerance or verdict changes): for every tier-1 fail, full range and people near,
    the worst cell: its gap and nearest static part at each step (* = the probe reaches it at that step), and its three
    nearest reachable moving samples at the closing step, at the reference pose, in the roll-module frame for roll / yaw
    (rnd/parts/roll.py: y outboard of the detach plane, roll axis X through y ROLL_Y; swept_joints' fit), else the robot
    frame. Written to pinch_diag.md next to pinch.md."""
    L = ["# Pinch diagnostics (python -m rnd.pinch --diag)", "",
         "Where each tier-1 fail of the gate is: the worst 20 mm cell of the row (the checker's own sweep, probe and W32a / "
         "W33c aggregation), its gap per step (`*`: reachable by the probe at that step), and its three nearest reachable "
         "samples at the closing step, placed at the reference pose (roll / yaw: roll-module frame, rnd/parts/roll.py; "
         "else robot frame). Diagnostics only: the gate is pinch.md.", ""]
    win = people_near()
    for label, window in (("full range", None), ("people near (D25)", win)):
        gaps, _ = evaluate(rb, tr, window)
        L += [f"## {label}", ""]
        for r in [g for g in gaps if g["tier"] == 1 and not g["ok"]]:
            j = r["joint"]
            lo, hi = (window or {}).get(j, (-np.inf, np.inf))
            poses = [p_ for p_ in tr.gaps[j]["_poses"] if lo - 1e-6 <= p_ <= hi + 1e-6]
            best = _worst_cell(rb, tr, r, poses)
            L.append(f"### {j}: {r['moving']} × {r['static']} ({r['min']:.1f} … {_mx(r['max'])} mm)")
            if best is None:
                L += ["", "(no single cell found)", ""]
                continue
            mn, mx, k, seen, side = best
            short = lambda i: _strip(rb.names[i]).replace("roll_", "") if i >= 0 else "—"
            L += ["", f"Worst cell ({side}): {mn:.1f} … {_mx(mx)} mm. Per step: " +
                  ", ".join(f"{p_:g}° {seen[p_][0]:.1f}{'*' if seen[p_][2] else ''} ({short(seen[p_][1])})" if p_ in seen else f"{p_:g}° > {BOUND:.0f}"
                            for p_ in poses), ""]
            pm = min(seen, key=lambda p_: seen[p_][0])
            buf = (tr.bufs or {}).get(j, [])
            ever = np.unique(np.concatenate([b["touch"] for b in buf if "touch" in b] + [np.zeros(0, int)]))
            rec = [b for b in buf if "k" in b and b["pose"] == pm]
            fr = rb.frames.get((j, side))
            if rec:
                b = rec[0]
                m = (b["k"] == k) & ((b["sid"] < 0) | np.isin(b["sid"], ever))
                sid, dd, sp = b["sid"][m], b["dd"][m], b["sp"][m]
                L += [f"Nearest reachable samples at {pm:g}° ({'roll-module' if fr else 'robot'} frame, reference pose):", "",
                      "| Point (mm) | Normal | Gap (mm) | Static part |", "|---|---|---|---|"]
                for i in np.argsort(dd)[:3]:
                    P_, N_ = rb.P[sid[i]], rb.N[sid[i]]
                    if fr:
                        R_, t_ = fr
                        P_, N_ = (P_ - t_) @ R_, N_ @ R_
                    L.append(f"| {', '.join(f'{v:.1f}' for v in P_)} | {', '.join(f'{v:.2f}' for v in N_)} | {dd[i]:.1f} | {_strip(rb.names[sp[i]])} |")
                L.append("")
    (DOCS / "pinch_diag.md").write_text("\n".join(L) + "\n")
    rb.log(f"  diagnostics → {DOCS / 'pinch_diag.md'}")


def report(rb, tr, joints_done, skipped, t_run, quick):
    gaps, expo = evaluate(rb, tr)
    gaps_old, _ = evaluate(rb, tr, legacy=True)
    diff = _rule_diff(gaps, gaps_old)
    nf_old = sum(1 for r in gaps_old if r["tier"] == 1 and not r["ok"])
    gaps_sp, _ = evaluate(rb, tr, sparse=True)                     # W33c: before the adaptive static-side refinement
    diff_sp = _rule_diff(gaps, gaps_sp)
    nf_sp = sum(1 for r in gaps_sp if r["tier"] == 1 and not r["ok"])
    t1 = [r for r in gaps if r["tier"] == 1]
    t2 = [r for r in gaps if r["tier"] == 2]
    gf = [r for r in t1 if not r["ok"]]
    ef = [r for r in expo if r["hard"]]
    win = {j: v for j, v in people_near().items() if j in tr.gaps}
    pn, pn_line, scan = None, "", {}
    if win:
        gpn, _ = evaluate(rb, tr, win)
        pn = (win, {_loc(r): r for r in gpn})
        pf = [r for r in gpn if r["tier"] == 1 and not r["ok"]]
        pz = [r for r in gpn if r["tier"] == 2 and not r["ok"]]
        wtxt = ", ".join(f"{j} {lo:g}…{hi:g}°" for j, (lo, hi) in win.items())
        pn_line = (f"**People near (D25 soft limits: {wtxt}): {len(pf)} joint-nip gap fails, {len(ef)} exposed parts** "
                   f"({sum(1 for r in t1 if r['joint'] in win and not r['ok'])} → {sum(1 for r in pf if r['joint'] in win)} on "
                   f"{', '.join(win)}; {len(pz)} reach-clamping zones; exposure is reported over the full range).")
        scan = people_near_scan(rb, tr, win)
        gpn_old, _ = evaluate(rb, tr, win, legacy=True)
        diff_pn = _rule_diff(gpn, gpn_old)
        pf_old = sum(1 for r in gpn_old if r["tier"] == 1 and not r["ok"])
        gpn_sp, _ = evaluate(rb, tr, win, sparse=True)
        diff_pn_sp = _rule_diff(gpn, gpn_sp)
        pf_sp = sum(1 for r in gpn_sp if r["tier"] == 1 and not r["ok"])
    sg_rows, sg_pn, sg_lines = [], [], []
    g_live = bool(rb.gmask.any())
    if rb.guards:
        gs, _ = evaluate(rb, tr, soft=True)
        smap = {_loc(r): r for r in gs}
        sg_rows = [r for r in gf if smap.get(_loc(r), {"ok": True})["ok"]]        # rigid fail, open or passing with the guard in
        if pn:
            gps, _ = evaluate(rb, tr, win, soft=True)
            spmap = {_loc(r): r for r in gps}
            sg_pn = [r for r in pf if spmap.get(_loc(r), {"ok": True})["ok"]]
        g = rb.guard_rule
        sg_lines = [f"**Soft-guarded (PIP_WEDGE_GUARD=skirt, item 7; not rigid passes): {len(sg_rows)} of the {len(gf)} joint-nip fails"
                    + (f" ({len(sg_pn)} of {len(pf)} with people near)" if pn else "")
                    + f" are closed to the probe only by the TPU skirt; {len(gf) - len(sg_rows)} open with no guard"
                    + (f" ({len(pf) - len(sg_pn)} with people near)" if pn else "") + ". "
                    + (f"Second barrier: the {g['joint']} joint's collision trip (threshold + rel·|τ|, sw/collision.py) must stay "
                       f"≤ {g['tau_budget']:.1f} N·m with people near ({F_PINCH:.0f} N at r {g['r_min']:.0f} mm, the skirt's closest root to the axis)."
                       if g_live else "The skirt fails its rule and is taken out of the model (it guards nothing)."), ""]
    tiers = evaluate.__doc__[evaluate.__doc__.index("Tier 1"):evaluate.__doc__.index("window:")]
    L = ["# Pinch, shear and draw-in check (generated by `python -m rnd.pinch`)", "",
         __doc__.split("\n\n", 1)[1].strip(), "", "**Tiers.** " + " ".join(tiers.split()), "",
         f"**Result: {len(gf)} joint-nip gap fails, {len(ef)} exposed belt / pulley / motor parts. R17 needs 0 and 0.** "
         f"Also listed: {sum(1 for r in t2 if not r['ok'])} reach-clamping zones (tier 2) and "
         f"{sum(1 for r in expo if not r['hard'])} exposed shafts (warnings).", ""] + ([pn_line, ""] if pn_line else []) + sg_lines + [
         f"Swept: {', '.join(joints_done)}" + (f"; not swept: {', '.join(skipped)}" if skipped else "")
         + f". Reference pose {json.dumps(REF)} at lift {REF_LIFT} m. {'Quick (coarse) steps. ' if quick else ''}Run time {t_run / 60:.1f} min.", "",
         "## Exposed drive parts (accessible to the Ø12 probe at some step)", "",
         "| Part | Kind | Largest exposed patch (mm²) | Worst at | |", "|---|---|---|---|---|"]
    L += [f"| {r['part']} | {r['kind']} | {r['area']:.0f} | {r['joint']} {r['at']:.4g} | {'❌' if r['hard'] else '⚠️ shaft'} |" for r in expo]
    if not expo:
        L.append("| none | | | | ✅ |")
    L += ["", "## Compliant covers (TPU 95A boots; rule in item 4 above)", "",
          f"Wall ≥ {TPU_WALL_MIN} mm and every free span within ±{TPU_STRAIN:.0%} of its as-printed length over the joint's range. "
          "A boot that fails is taken out of the model; a design study (no part) shows what a boot there would need.", "",
          "| Cover | Part | Joint (range) | Wall (mm) | Worst span | Free (mm) | Min … max (mm) | Compression / extension | | Note |",
          "|---|---|---|---|---|---|---|---|---|---|"]
    for r in rb.compliant:
        L.append(f"| {r['name']} | {r['part'] or 'study'} | {r['joint']} ({r['range'][0]:g}…{r['range'][1]:g}°) | {r['wall']:.1f} | {r['span']} | "
                 f"{r['free']:.0f} | {r['min']:.0f} … {r['max']:.0f} | {r['comp']:.0%} / {r['ext']:.0%} | "
                 f"{'✅ closes' if r['ok'] else ('❌ taken out' if r['part'] else '❌ not buildable')} | {r['note']} |")
    if not rb.compliant:
        L.append("| none | | | | | | | | | |")
    if rb.unjudged:
        L += ["", f"Soft parts with no declared spans (kept as drawn, not judged): {', '.join(rb.unjudged)}."]
    if rb.guard_rule:
        g = rb.guard_rule
        L += ["", "## Soft guards (item 7; TPU 95A, not counted as rigid passes)", "",
              "| Guard | Joint (range) | Wall / slot (mm) | Root points: live / trimmed / crushed | Stack margin (mm) | Largest tip opening (mm) "
              "| Deepest fin intrusion (mm, fin length) | Fin force per 10 mm (N, ESTIMATE) | Trip budget (N·m at r mm) | Mass (g) | |",
              "|---|---|---|---|---|---|---|---|---|---|---|",
              f"| {g['part']} | {g['joint']} ({g['range'][0]:g}…{g['range'][1]:g}°) | {g['wall']:.1f} / {g['slot']:.1f} | {g['live']} / {g['trimmed']} / {g['crushed']} "
              f"| {g['stack_margin']:.1f} | {g['tip_open']:.1f} | {g['intrusion']:.1f} ({g['fin_len']:.1f}) | {g['fin_force_10mm']:.1f} "
              f"| {g['tau_budget']:.1f} at {g['r_min']:.0f} | {g['mass_g']:.0f} | {'✅ judged' if g['ok'] else '❌ taken out'} |", "",
              "Soft-guarded rows (fail with the guard taken out, unreachable by the probe with it in):", ""]
        L += [f"- {r['joint']}: {r['moving']} × {r['static']} ({r['min']:.1f} … {_mx(r['max'])} mm)" for r in sg_rows] or ["- none"]
    L += ["", "## Tier 1: joint nips (reachable, < 25 mm at some step; counted)", "",
          "Min/max over the sweep for the worst 20 mm cell of the moving part against the nearest part of the parent link.", ""]
    L += _gap_table(t1, pn)
    L += ["", "## Tier 2: clamping at reach (listed; planner keep-outs + force limit, D23 (5))", ""]
    L += _gap_table([r for r in t2 if not r["ok"]], pn)
    fmt = lambda c: "—" if c is None else f"{c['min']:.1f} … {_mx(c['max'])} at {c['at']:.4g} {c['mark']}"
    L += ["", "## W32a aggregation rule: rows that differ from the pre-W32a rule (item 3)", "",
          f"Same sweep, two aggregations: tier-1 gap fails {nf_old} → {len(gf)} over the full ranges"
          + (f", {pf_old} → {len(pf)} with people near" if pn else "") + ". '—': no row (the cell has no reachable sample "
          "under 25 mm). Only cells that had samples the probe never touches can differ.", "",
          "| Range | Joint | Moving part | Static part | Tier | Pre-W32a: min … max (mm) | W32a: min … max (mm) |", "|---|---|---|---|---|---|---|"]
    L += [f"| {lab} | {x['joint']} | {x['moving']} | {x['static']} | {x['tier']} | {fmt(x['old'])} | {fmt(x['new'])} |"
          for lab, dl in (("full", diff), ("people near", diff_pn if pn else [])) for x in dl] or ["| — | none | | | | | |"]
    rf = "; ".join(f"{j} {v['cells']:,} cells against {len(v['parts'])} parts (largest correction {v['shift']:.2f} mm)" for j, v in tr.refined.items())
    L += ["", "## W33c adaptive static-side sampling: rows that differ from the sparse static samples (item 3)", "",
          f"Same sweep, W32a rule, gaps on the sparse static samples vs refined at {REFINE:g} × the density round each cell whose verdict "
          f"depends on its numbers: tier-1 gap fails {nf_sp} → {len(gf)} over the full ranges"
          + (f", {pf_sp} → {len(pf)} with people near" if pn else "") + f". Refined: {rf or 'nothing'}.", "",
          "| Range | Joint | Moving part | Static part | Tier | Sparse: min … max (mm) | Refined: min … max (mm) |", "|---|---|---|---|---|---|---|"]
    L += [f"| {lab} | {x['joint']} | {x['moving']} | {x['static']} | {x['tier']} | {fmt(x['old'])} | {fmt(x['new'])} |"
          for lab, dl in (("full", diff_sp), ("people near", diff_pn_sp if pn else [])) for x in dl] or ["| — | none | | | | | |"]
    for j, rows in scan.items():
        lo, hi = win[j]
        L += ["", f"## People-near limit scan: {j} (D25)", "",
              f"Tier-1 {j} fails over L…{hi:g}° for each lower limit L the sweep has a pose at (the soft limit in use: {lo:g}°).", "",
              "| Lower limit L (°) | Tier-1 fails | Still failing (min … max mm) |", "|---|---|---|"]
        for q in rows:
            fl = "; ".join(f"{x['moving']} × {x['static']} {x['min']:.1f} … {_mx(x['max'])}" for x in q["rows"])
            L.append(f"| {q['lower']:g}{' ← in use' if abs(q['lower'] - lo) < 1e-6 else ''} | {q['fails']} | {fl or '—'} |")
    (DOCS / "pinch.md").write_text("\n".join(L) + "\n")
    js = {"gap_fails": len(gf), "exposed_fails": len(ef), "fails": len(gf) + len(ef), "reach_zones": sum(1 for r in t2 if not r["ok"]),
          "joints": joints_done, "skipped": skipped, "quick": quick,
          "rule": {"closed_mm": CLOSED, "open_mm": OPEN, "probe_d_mm": 2 * PROBE_R},
          "gaps": [{**r, "sides": sorted(r["sides"])} for r in gaps], "exposed": expo,
          "compliant": rb.compliant, "compliant_rule": {"wall_min_mm": TPU_WALL_MIN, "strain": TPU_STRAIN},
          "dropped": rb.dropped, "soft_unjudged": rb.unjudged,
          "rule_change": {"rule": "W32a: a cell's gap over its reachable samples only (item 3)", "legacy_gap_fails": nf_old,
                          "legacy_people_near_gap_fails": pf_old if pn else None, "changed": diff, "changed_people_near": diff_pn if pn else []},
          "refine": {"rule": "W33c: gaps re-measured against static parts resampled at REFINE x the density for cells whose verdict depends on their numbers (item 3)",
                     "factor": REFINE, "pad_mm": REFINE_PAD, "sparse_gap_fails": nf_sp, "sparse_people_near_gap_fails": pf_sp if pn else None,
                     "joints": tr.refined, "changed": diff_sp, "changed_people_near": diff_pn_sp if pn else []}}
    if rb.guards:
        js["soft_guard"] = {"rule": rb.guard_rule, "live": g_live, "soft_guarded": len(sg_rows), "unguarded": len(gf) - len(sg_rows),
                            "rows": [dict(joint=r["joint"], moving=r["moving"], static=r["static"], min=r["min"], max=r["max"]) for r in sg_rows],
                            "people_near_soft_guarded": len(sg_pn), "people_near_unguarded": (len(pf) - len(sg_pn)) if pn else None}
    if pn:
        js["people_near"] = {"ranges": win, "gap_fails": len(pf), "exposed_fails": len(ef), "reach_zones": len(pz),
                             "gaps": [{**r, "sides": sorted(r["sides"])} for r in gpn], "scan": scan}
    (DOCS / "pinch.json").write_text(json.dumps(js, indent=1, default=float))
    return L, len(gf), len(ef)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true", help="coarse steps (about 2× faster)")
    ap.add_argument("--joints", default="", help="comma list to sweep: pitch,elbow,wrist,roll,yaw,pan,tilt,lift")
    ap.add_argument("--step", default="", help="step overrides, e.g. roll=2.5,tilt=5 (deg)")
    ap.add_argument("--out", default="", help="write pinch.md / pinch.json here instead of docs/rnd (exploratory runs)")
    ap.add_argument("--diag", action="store_true", help="also write pinch_diag.md: where each tier-1 fail is (worst cell, its gap per step, "
                    "the nearest reachable samples, in the roll-module frame for roll / yaw); diagnostics only, the gate is unchanged")
    a = ap.parse_args(argv)
    global DOCS
    if a.out:
        DOCS = Path(a.out)
        DOCS.mkdir(parents=True, exist_ok=True)
    wanted = {j for j in a.joints.split(",") if j}
    t0 = time.time()
    log = lambda s: print(s, flush=True)
    ranges = _ranges()
    step = {"pitch": 20, "elbow": 15, "wrist": 20, "roll": 15, "yaw": 30, "pan": 30, "tilt": 10}
    if a.quick:
        step = {k: v * 2 for k, v in step.items()}
    step.update({k: float(v) for k, v in (kv.split("=") for kv in a.step.split(",") if kv)})
    pn = people_near()
    from .params import BASELINE
    u = BASELINE.upper
    lifts = [u.lift_min, REF_LIFT, u.lift_max] if a.quick else [u.lift_min, (u.lift_min + REF_LIFT) / 2, REF_LIFT, (REF_LIFT + u.lift_max) / 2, u.lift_max]
    with _Memo():
        rb = Robot(log)
        tr = Tracker(rb)
        if a.diag:
            tr.bufs = {}
        rot, skipped = rotary_joints(rb, ranges, None)              # the whole tree, even when sweeping a subset
        rot += swept_joints(rb, ranges, None)
        for key, bodies, _ in rot:
            for side, mem, *_ in bodies:
                tr.sets[(key, side)] = set(mem)
        memb = lift_membership(rb, tr, lifts)
        done = []
        for key, bodies, (lo, hi) in rot:
            if not bodies:
                skipped.append(key)
                continue
            if wanted and key not in wanted:
                continue
            log(f"  sweep {key} {lo}…{hi}")
            angles = _steps(lo, hi, step[key])
            angles = sorted({round(v, 6) for v in angles} | {round(float(v), 6) for v in pn.get(key, ()) if lo <= v <= hi})   # the soft limits are poses
            run_joint(rb, tr, key, bodies, angles, a.quick)
            done.append(key)
        if not wanted or "lift" in wanted:
            log("  sweep lift")
            run_lift(rb, tr, lifts, memb)
            done.append("lift")
    L, ng, ne = report(rb, tr, done, skipped, time.time() - t0, a.quick)
    if a.diag:
        diagnose(rb, tr)
    print("\n".join(L[L.index("## Exposed drive parts (accessible to the Ø12 probe at some step)"):]))
    print(f"\npinch: {ng} joint-nip gap fails, {ne} exposed drive parts")
    return ng + ne


if __name__ == "__main__":
    sys.exit(0 if main() == 0 else 1)
