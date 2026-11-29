"""Fastener audit (RND_PLAN §4 item 10(c), standing check).  python -m rnd.fastener_audit [--contacts]

The clash checks prove that parts don't overlap; nothing asked what holds each part on, so a part could sit in the CAD
touching its neighbours with no screw, clip or bond between them and every check passed (the owner found the base had
none, 2026-11-29). This check asks it of every part pair in the robot:

1. **Contacts.** On the robot CAD the harness and the guide use (rnd/out/web/*.stl: robot.build(covers=True), lift 0.75,
   the guide poses; `python -m rnd.video.web_export_cad --parts` if missing), every pair of parts closer than TOUCH mm
   (touching, stacked or interfering) is found from surface samples of each part tested against the other's mesh.
2. **Joints.** Each pair must be covered by a declared joint: the module files' `JOINTS` tables (rnd/parts/roll.py,
   shoulder.py, arm.py, upper.py, covers.py; `(part a, part b, kind, how)` with fnmatch patterns on the part names
   without the l_/r_ prefix) and, read-only here, the base's fastener list (rnd/parts/base.py fasteners(): each screw
   joins the parts its shank passes through, found geometrically) and BASE_JOINTS / HAND_JOINTS below for the base and
   hand owners' non-screw joints. Kinds: screw (any threaded fastener, with its count), clip (snap, tab, push-in pin),
   press (press / interference fit, pressed bearing), bond (adhesive, bonded insert, Loctite retaining), captured
   (trapped between parts that are themselves held, e.g. a bearing race between a shoulder and a cap), fused (one print or
   one CAD body drawn as two), bearing / slide / mesh (a running joint: bearing on a journal, carriage on a mast, belt on a
   pulley; it carries the part only together with its axial capture), and clear (the pair only looks close: a running
   gap or a cable path; must say why).
3. **Held.** Every part must reach the module's ground (the base deck; the arms through the torso) through declared
   joints: a part whose only contacts are undeclared is unsupported.

Report: docs/rnd/fastener_audit.md + .json. Exit 1 if a pair in a track-owned file (roll, shoulder, arm, upper, covers
non-base) has no joint; base and hand gaps are listed for their owners (OWNER_GAPS_OK) and do not fail the check until
their owners declare them.
"""
from __future__ import annotations

import fnmatch
import json
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
DOCS = ROOT / "docs" / "rnd"
WEB = ROOT / "rnd" / "out" / "web"
TOUCH = 0.5            # mm: closer than this is a contact (touching, stacked or interfering)
DENSITY = 0.25         # surface samples per mm² (one per 4 mm²), capped per part
CAP = 60000

# ---------------------------------------------------------------------------------------------------- modules / owners
MODULES = [  # (module, owner file, name patterns without the side prefix); first match wins
    ("hand", "rnd/parts/hand.py", ["arm_hand_*", "arm_wrist_*"]),
    ("arm", "rnd/parts/arm.py", ["arm_*"]),
    ("roll + yaw", "rnd/parts/roll.py", ["roll_*"]),
    ("shoulder pitch", "rnd/parts/shoulder.py", ["sh_*"]),
    ("covers (lift / torso / head)", "rnd/parts/covers.py", ["collar_*", "spine_pod", "back_plate", "mast_cap*", "belt_duct"]),
    ("base", "rnd/parts/base.py", ["*"]),       # fallback: refined in module_of
]
UPPER = ("mast", "ratchet", "lift_*", "carriage", "torso_shell", "ai_bay", "e_*", "estop", "chest_light", "head_*", "handle",
         "belt_idler", "pan_sleeve", "yoke", "tilt_*", "visor", "eye_*", "hub_tray*", "torso_*")
BASE_COVERS = ("belly*", "liner_*", "battery_tray*")


def strip(n):
    return n[2:] if n[:2] in ("l_", "r_") else n


def module_of(n):
    m = strip(n)
    if any(fnmatch.fnmatch(m, p) for p in UPPER):
        return ("torso / mast / head", "rnd/parts/upper.py")
    if any(fnmatch.fnmatch(m, p) for p in BASE_COVERS):
        return ("base", "rnd/parts/base.py")
    for mod, f, pats in MODULES:
        if any(fnmatch.fnmatch(m, p) for p in pats):
            if m.startswith(("arm_cover", "roll_cover")):
                return ("covers (arm)", "rnd/parts/covers.py")
            return mod, f
    return ("base", "rnd/parts/base.py")


# ---------------------------------------------------------------------------------------------------------- contacts
def load_meshes(log=print):
    """{name: trimesh} of the robot CAD (rnd/out/web, built if missing) and the names in robot.build order."""
    import trimesh
    if not (WEB / "parts.txt").exists():
        log("rnd/out/web/parts.txt missing: exporting the robot CAD (python -m rnd.video.web_export_cad --parts)")
        from .video import web_export_cad
        web_export_cad.export_parts()
    names = [l.split()[0] for l in (WEB / "parts.txt").read_text().split("\n") if l.strip()]
    M = {}
    for n in names:
        m = trimesh.load(WEB / f"{n}.stl", force="mesh")
        if not m.is_watertight:
            trimesh.repair.fill_holes(m)
        M[n] = m
    return M, names


def _samples(m, seed):
    """Vertices + area-weighted surface samples of a mesh."""
    import trimesh
    n = int(min(CAP, max(500, m.area * DENSITY)))
    pts, _ = trimesh.sample.sample_surface(m, n, seed=seed)
    return np.vstack([m.vertices, pts])


def contacts(M, names, left_only=True, log=print):
    """[(a, b, gap mm)] for every part pair closer than TOUCH (the smaller gap of the two directions; negative = interference
    depth). With left_only, the right arm (a mirror of the left) is skipped."""
    import trimesh
    use = [n for n in names if not (left_only and n.startswith("r_"))]
    box = {n: M[n].bounds for n in use}
    S, PQ = {}, {}
    out = []
    t0 = time.time()
    for i, a in enumerate(use):
        lo_a, hi_a = box[a]
        for b in use[i + 1:]:
            lo_b, hi_b = box[b]
            if (lo_a > hi_b + TOUCH).any() or (lo_b > hi_a + TOUCH).any():
                continue
            lo, hi = np.maximum(lo_a, lo_b) - TOUCH, np.minimum(hi_a, hi_b) + TOUCH
            best = None
            for p, q in ((a, b), (b, a)):
                if p not in S:
                    S[p] = _samples(M[p], hash(p) % 2 ** 31)
                P = S[p]
                P = P[((P >= lo) & (P <= hi)).all(1)]
                if not len(P):
                    continue
                if q not in PQ:
                    PQ[q] = trimesh.proximity.ProximityQuery(M[q])
                d = -PQ[q].signed_distance(P)            # > 0 outside q
                g = float(d.min())
                best = g if best is None else min(best, g)
            if best is not None and best < TOUCH:
                out.append((a, b, round(best, 2)))
    log(f"{len(out)} contact pairs among {len(use)} parts in {time.time() - t0:.0f} s")
    return out


# ---------------------------------------------------------------------------------------------------- fasteners → parts
def fastener_list():
    """Every drawn fastener as {label, joint, kind, d, L, head (world), axis (toward the driver), module}: the drive train's
    (rnd/video/web_export_cad.fasteners(): ears, rear caps, stubs, seat caps, ties, …), the base's (rnd/parts/base.py
    fasteners()) and the track modules' own lists (`FASTENERS()` in roll / shoulder / arm / upper / covers, world frame)."""
    from .video import web_export_cad as wx
    out = []
    for e in wx.fasteners():
        out.append(dict(label=e["label"], joint=e["joint"], kind=e["kind"], d=e["d"], L=e["L"], head=e["head"], axis=e["axis"], side=e["side"]))
    from .parts import base
    for e in base.fasteners():
        out.append(dict(label=e["label"], joint=e["joint"], kind=e["kind"], d=e["d"], L=e["L"], head=e["head"], axis=e["axis"], side=""))
    from .parts import arm, covers, roll, shoulder, upper
    for mod in (roll, shoulder, arm, upper, covers):
        f = getattr(mod, "FASTENERS", None)
        if f:
            out += f()
    return out


def shank_parts(M, fx, box):
    """Parts a fastener's shank passes through: sample two rings (d/2 + 1.0, d/2 + 2.2) along the shank (head − axis ·
    [0.8, L + 0.5·d]); a part with ≥ 2 samples inside it is on the shank (holes are cut, so the axis itself is in air)."""
    import trimesh
    h, a = np.asarray(fx["head"], float), np.asarray(fx["axis"], float)
    a = a / np.linalg.norm(a)
    u = np.cross(a, [0, 0, 1.0]) if abs(a[2]) < 0.9 else np.cross(a, [1.0, 0, 0])
    u /= np.linalg.norm(u)
    v = np.cross(a, u)
    d, L = float(fx["d"]), float(fx["L"])
    ts = np.arange(0.8, L + 0.5 * d + 1e-6, 1.0)
    P = []
    for r in (d / 2 + 1.0, d / 2 + 2.2):
        for k in range(8):
            t = 2 * np.pi * k / 8
            P.append(h[None] - np.outer(ts, a) + r * (np.cos(t) * u + np.sin(t) * v)[None])
    P = np.vstack(P)
    lo, hi = P.min(0), P.max(0)
    on = []
    for n, (a0, b0) in box.items():
        if (a0 > hi).any() or (b0 < lo).any():
            continue
        Q = P[((P >= a0) & (P <= b0)).all(1)]
        if len(Q) < 2:
            continue
        if (M[n].contains(Q) if M[n].is_watertight else trimesh.proximity.ProximityQuery(M[n]).signed_distance(Q) > 0).sum() >= 2:
            on.append(n)
    return on


# -------------------------------------------------------------------------------------------------------------- joints
KINDS = ("screw", "clip", "press", "bond", "captured", "fused", "bearing", "slide", "mesh", "clear")


def declared(log=print):
    """All JOINTS tables: [(a pattern, b pattern, kind, how, owner file)]."""
    from .parts import arm, covers, roll, shoulder, upper
    out = []
    for mod, f in ((roll, "rnd/parts/roll.py"), (shoulder, "rnd/parts/shoulder.py"), (arm, "rnd/parts/arm.py"), (upper, "rnd/parts/upper.py"),
                   (covers, "rnd/parts/covers.py")):
        for j in getattr(mod, "JOINTS", ()):
            out.append((*j, f))
    out += [(*j, "rnd/parts/base.py (audit's reading)") for j in BASE_JOINTS] + [(*j, "rnd/parts/hand.py (audit's reading)") for j in HAND_JOINTS]
    for j in out:
        assert j[2] in KINDS, j
    return out


def _match(p, n):
    return fnmatch.fnmatch(strip(n), p)


def joint_of(a, b, rules):
    for pa, pb, kind, how, f in rules:
        if (_match(pa, a) and _match(pb, b)) or (_match(pa, b) and _match(pb, a)):
            return kind, how, f
    return None
