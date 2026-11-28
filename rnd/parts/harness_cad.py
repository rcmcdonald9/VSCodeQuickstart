"""CAD harness (W24c; RND_PLAN §4 item 10b, rule 7a).  python -m rnd.parts.harness_cad [--route ID] [--quick]

Every lead in the robot as a swept tube along the assembled CAD, with connector bodies at their real sizes, tie-down
points and service loops, and three checks against the robot (robot.build(covers=True), default lift 0.75 m and arm
poses, the same CAD and pose the web build guide shows):

1. **No cable through a solid part.** The tube's centreline is sampled every 2 mm and its signed distance to every part
   it passes is taken; inside a part (or closer than the cable's radius − 0.3 mm) is a clash. A route may cross a part
   only where that part has (or must get) a hole: those crossings are declared per route (`via`) and reported as the
   mounting features the part's owner has to add; anything else is a FAIL.
2. **Bend radius.** Each corner of a route is a circular fillet as large as its two neighbouring segments allow; the
   smallest is compared with the cable's minimum: flexing runs (clock springs, rolling loops, service loops)
   10 × OD (R15, rnd/harness.py BEND_K), fixed runs 5 × OD for shielded / multi-core cables and 3 × OD for single wires
   (IPC/WHMA-A-620 practice; ESTIMATE until the cable datasheets).
3. **Moving joints over their range** (rnd/harness.py's approach: the twin's joint ranges, rnd/twin.py JR, the head's
   upper.PAN_RANGE / TILT_RANGE and the lift's stroke). Every part and every route sample belongs to a frame (base, lift,
   shoulder, pitch output, roll output, upper arm, forearm, hand, gripper, head pan, head tilt). Each joint is swept in
   steps over its range; the samples on its moving side are checked against the parts on the static side and back
   (≥ 2 mm, R15 moving; ≥ 1 mm hard). The clock-spring ribbons inside their cassettes and the rolling loops are checked
   by their own models (rnd/harness.py capacity, the loop geometry here), not by the sweep.

Outputs: docs/rnd/harness_cad.json (routes, lengths, check results; read by rnd/harness.py), docs/rnd/harness_guide.json
(pigtails, connectors and routes keyed to the build guide's steps and sub-steps), and rnd/out/web/harness/*.stl (tubes,
connector bodies, ties) for renders and the next guide update. The robot meshes come from rnd/out/web/*.stl
(`python -m rnd.video.web_export_cad --parts`, ≈ 4 min), built here if missing.
"""
from __future__ import annotations

import json
import math
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
DOCS = ROOT / "docs" / "rnd"
WEB = ROOT / "rnd" / "out" / "web"
OUT = WEB / "harness"
POSES = {"l": dict(pitch=-15, elbow=-70, wrist=-20), "r": dict(pitch=-70, elbow=-45, wrist=-25)}   # robot.py / web_export_cad defaults
LIFT = 0.75
STEP = 2.0                 # centreline sample spacing (mm)
EMBED = 0.3                # a cable lying on a surface may sink this far into a coarse STL (mm)
MOVE_MIN, MOVE_HARD = 2.0, 1.0


# ---------------------------------------------------------------------------------------------------------------- frames
def _M(loc):
    t = loc.wrapped.Transformation()
    m = np.eye(4)
    for i in range(3):
        for j in range(4):
            m[i, j] = t.Value(i + 1, j + 1)
    return m


def _rot(axis, deg, origin=(0, 0, 0)):
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    th = math.radians(deg)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    R = np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K
    m = np.eye(4)
    m[:3, :3] = R
    o = np.asarray(origin, float)
    m[:3, 3] = o - R @ o
    return m


def _tr(x, y, z):
    m = np.eye(4)
    m[:3, 3] = (x, y, z)
    return m


class Kin:
    """World transforms of every frame for a joint state. State keys: lift (m), pan, tilt (deg), and per side
    s ∈ {l, r}: s.pitch, s.roll, s.yaw, s.elbow, s.wrist, s.wroll (deg). robot.build draws roll = yaw = wroll = 0."""

    def __init__(self):
        from build123d import Pos, Rot
        from ..params import BASELINE as D
        from . import arm, roll, shoulder, upper
        self.D, self.arm, self.roll, self.shoulder, self.upper = D, arm, roll, shoulder, upper
        self.Pos, self.Rot = Pos, Rot
        self.ref = {"lift": LIFT, "pan": 0.0, "tilt": 0.0}
        for s, P in POSES.items():
            self.ref.update({f"{s}.pitch": P["pitch"], f"{s}.roll": 0.0, f"{s}.yaw": 0.0, f"{s}.elbow": P["elbow"],
                             f"{s}.wrist": P["wrist"], f"{s}.wroll": 0.0})
        self.pan_axis = ((upper.MAST_X, 0.0, 0.0), (0, 0, 1))          # pan about the mast axis (upper.head: Rot(0, 0, pan) at MAST_X)
        self.tilt_axis = self._tilt_axis()

    def _tilt_axis(self):
        """Tilt axis (upper.head): along Y through (MAST_X + px, ·, yz + 40 + pz), the D22 pivot."""
        from . import cartridge_s as cs
        u = self.upper
        px, pz, _ = u.head_pivot()
        yz = u.Z_TOP + 24 + cs.stack_height() + u.PAN_RISER
        return (u.MAST_X + px, 0.0, yz + 40 + pz), (0, 1, 0)

    def frames(self, st=None):
        st = dict(self.ref, **(st or {}))
        D, arm, roll, shoulder, Pos, Rot = self.D, self.arm, self.roll, self.shoulder, self.Pos, self.Rot
        F = {"world": np.eye(4), "base": np.eye(4)}
        F["lift"] = _tr(0, 0, (st["lift"] - LIFT) * 1000)
        o, a = self.pan_axis
        F["head"] = np.eye(4)
        F["pan"] = _rot(a, st["pan"], o)
        o2, a2 = self.tilt_axis
        F["tilt"] = F["pan"] @ _rot(a2, st["tilt"], o2)
        for s in ("l", "r"):
            sg = 1 if s == "l" else -1
            S = np.diag([1.0, sg, 1.0, 1.0])
            sh = F["lift"] @ _M(Pos(D.arm.shoulder_x * 1000, sg * D.arm.shoulder_y * 1000, LIFT * 1000))
            F[f"{s}.sh"] = sh @ S                                                  # shoulder module (the shp frame), rides the lift
            piv = sh @ _M(Rot(0, st[f"{s}.pitch"], 0))
            F[f"{s}.pitch"] = piv @ S                                              # pitch output = the roll-module frame
            F[f"{s}.rollout"] = F[f"{s}.pitch"] @ _rot((1, 0, 0), st[f"{s}.roll"], (0, roll.ROLL_Y, 0))
            F[f"{s}.yawout"] = F[f"{s}.rollout"] @ _rot((0, 0, 1), st[f"{s}.yaw"], (0, roll.ROLL_Y, 0))
            F[f"{s}.arm"] = F[f"{s}.yawout"] @ _M(Pos(0, roll.ROLL_Y, -roll.YAW_DROP))
            F[f"{s}.fore"] = F[f"{s}.arm"] @ _M(Pos(0, 0, -arm.ELBOW_Z) * Rot(0, st[f"{s}.elbow"], 0))
            F[f"{s}.hand"] = F[f"{s}.fore"] @ _M(Pos(0, 0, -arm.FORE_L) * Rot(0, st[f"{s}.wrist"], 0))
            F[f"{s}.grip"] = F[f"{s}.hand"] @ _rot((0, 0, 1), st[f"{s}.wroll"])
        return F


# Part → frame. Parts drawn in a different state than the reference (the pitch shaft and hub are drawn at pitch 0 by
# robot.build) carry that state: their mesh is mapped into their frame through it.
_PITCH_PARTS = ("sh_shaft", "sh_pitch_hub", "sh_pitch_hub_crank")
_LIFT_PARTS = ("carriage", "lift_pawl", "torso_shell", "ai_bay", "e_tray", "e_pi5", "e_dcdc", "estop", "chest_light",
               "collar_bot", "collar_top", "spine_pod", "back_plate")
_STATIC_HEAD = ("head_bracket", "handle", "belt_idler", "pan_sleeve", "mast_cap")
_PAN = ("yoke", "tilt_sleeve", "tilt_bearing")
_TILT = ("head_shell", "head_pivot_stub", "head_drive_stub", "visor", "head_screen", "eye_l", "eye_r", "head_cam")
_FORE = ("e_shaft40", "e_hub_core", "enc_magnet_holder", "enc_magnet", "forearm", "cf_fore", "wrist_can", "wrist_motor",
         "wrist_adapter", "cover_forearm_f", "cover_forearm_r", "cover_elbow_cap", "cover_wrist_f", "cover_wrist_r")
_HAND = ("hand_palm", "hand_wr_sleeve", "hand_wr_cap", "hand_wr_brg_U", "hand_wr_brg_L")


def part_frame(name):
    """(frame key, drawn-state overrides) for a part name of robot.build."""
    s = name[:1]
    if name.startswith(("l_", "r_")):
        n = name[2:]
        if n.startswith("sh_"):
            return (f"{s}.pitch", {f"{s}.pitch": 0.0}) if n in _PITCH_PARTS else (f"{s}.sh", None)
        if n.startswith("roll_"):
            from .roll import ROLL_OUT
            m = n[5:]
            if m in ("yaw_shaft", "yaw_flange"):
                return f"{s}.yawout", None
            if m in ROLL_OUT or m.startswith("yaw_") or m.startswith("cover_yaw"):
                return f"{s}.rollout", None
            return f"{s}.pitch", None
        if n.startswith("arm_"):
            m = n[4:]
            if m in _FORE:
                return f"{s}.fore", None
            if m in _HAND:
                return f"{s}.hand", None
            if m.startswith("hand_"):
                return f"{s}.grip", None
            return f"{s}.arm", None
    if name in _LIFT_PARTS:
        return "lift", None
    if name in _PAN:
        return "pan", None
    if name in _TILT:
        return "tilt", None
    return "world", None


# ------------------------------------------------------------------------------------------------------------ the robot
class Robot:
    """Meshes of robot.build(LIFT, POSES, covers=True) by part, each with its frame and its frame-local vertices."""

    def __init__(self, log=print):
        import trimesh
        self.log = log
        self.kin = Kin()
        if not (WEB / "parts.txt").exists():
            log("rnd/out/web/parts.txt missing: exporting the robot CAD (python -m rnd.video.web_export_cad --parts, ≈ 4 min)")
            from ..video import web_export_cad
            web_export_cad.export_parts()
        self.names = [l.split()[0] for l in (WEB / "parts.txt").read_text().split("\n") if l.strip()]
        F0 = self.kin.frames()
        self.mesh, self.frame, self.local = {}, {}, {}
        for n in self.names:
            m = trimesh.load(WEB / f"{n}.stl", force="mesh")
            if not m.is_watertight:
                trimesh.repair.fill_holes(m)
            k, drawn = part_frame(n)
            Fd = self.kin.frames(drawn)[k] if drawn else F0[k]
            self.frame[n] = k
            self.local[n] = m.apply_transform(np.linalg.inv(Fd))           # frame-local mesh (state independent)
        self._pq = {}
        self._cache_state = None
        self.pose()

    def pose(self, st=None):
        """World meshes and AABBs for a joint state (cached per state)."""
        key = json.dumps(st or {}, sort_keys=True)
        if key == self._cache_state:
            return
        F = self.kin.frames(st)
        self.F = F
        self.world = {}
        self.aabb = {}
        for n in self.names:
            m = self.local[n].copy()
            m.apply_transform(F[self.frame[n]])
            self.world[n] = m
            self.aabb[n] = m.bounds
        self._pq = {}
        self._cache_state = key

    def sdist(self, n, P):
        """Signed distance of points P to part n (positive inside), current state."""
        import trimesh
        if n not in self._pq:
            self._pq[n] = trimesh.proximity.ProximityQuery(self.world[n])
        return self._pq[n].signed_distance(P)

    def near(self, P, pad):
        lo, hi = P.min(0) - pad, P.max(0) + pad
        return [n for n, (a, b) in self.aabb.items() if (a <= hi).all() and (b >= lo).all()]


# ------------------------------------------------------------------------------------------------------------ geometry
def fillet_path(P, r_want):
    """Polyline P (N×3) → dense centreline with circular fillets of radius ≤ r_want (limited by half of each neighbouring
    segment, the full end segments). Returns (points, [achieved radius per corner])."""
    P = np.asarray(P, float)
    keep = [P[0]]
    for q in P[1:]:
        if np.linalg.norm(q - keep[-1]) > 1e-6:
            keep.append(q)
    P = np.array(keep)
    if len(P) < 3:
        return _dense(P), []
    out, radii = [P[0]], []
    seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
    for i in range(1, len(P) - 1):
        a = (P[i] - P[i - 1]) / seg[i - 1]
        b = (P[i + 1] - P[i]) / seg[i]
        th = math.acos(max(-1.0, min(1.0, float(a @ b))))
        if th < 1e-3:
            out.append(P[i])
            continue
        lim_in = seg[i - 1] * (1.0 if i == 1 else 0.5)
        lim_out = seg[i] * (1.0 if i == len(P) - 2 else 0.5)
        t = math.tan(th / 2)
        d = min(r_want * t, lim_in, lim_out)
        r = d / t
        radii.append(r)
        p0, p1 = P[i] - a * d, P[i] + b * d
        n = b - a
        n /= np.linalg.norm(n)
        c = P[i] + n * (r / math.cos(th / 2))
        u0, u1 = p0 - c, p1 - c
        k = max(2, int(math.ceil(th * r / STEP)) + 1)
        ax = np.cross(u0, u1)
        ax /= np.linalg.norm(ax)
        for j in range(k):
            ang = th * j / (k - 1)
            v = u0 * math.cos(ang) + np.cross(ax, u0) * math.sin(ang) + ax * (ax @ u0) * (1 - math.cos(ang))
            out.append(c + v)
    out.append(P[-1])
    return _dense(np.array(out)), radii


def _dense(P):
    out = [P[0]]
    for a, b in zip(P[:-1], P[1:]):
        L = np.linalg.norm(b - a)
        n = max(1, int(math.ceil(L / STEP)))
        for j in range(1, n + 1):
            out.append(a + (b - a) * j / n)
    return np.array(out)


def length(P):
    return float(np.linalg.norm(np.diff(P, axis=0), axis=1).sum())


def tube_mesh(P, r, sides=10):
    """Swept circle along the centreline P (parallel-transport frames), capped."""
    import trimesh
    P = np.asarray(P, float)
    T = np.gradient(P, axis=0)
    T /= np.linalg.norm(T, axis=1)[:, None] + 1e-12
    a = np.array([0, 0, 1.0]) if abs(T[0][2]) < 0.9 else np.array([1.0, 0, 0])
    N = np.cross(T[0], a)
    N /= np.linalg.norm(N)
    rings = []
    for i in range(len(P)):
        if i:
            N = N - T[i] * (N @ T[i])
            N /= np.linalg.norm(N) + 1e-12
        B = np.cross(T[i], N)
        ang = np.linspace(0, 2 * math.pi, sides, endpoint=False)
        rings.append(P[i] + r * (np.outer(np.cos(ang), N) + np.outer(np.sin(ang), B)))
    V = np.concatenate(rings + [P[:1], P[-1:]])
    Fc = []
    n = len(P)
    for i in range(n - 1):
        for j in range(sides):
            a0, a1 = i * sides + j, i * sides + (j + 1) % sides
            b0, b1 = a0 + sides, a1 + sides
            Fc += [[a0, b0, a1], [a1, b0, b1]]
    c0, c1 = n * sides, n * sides + 1
    for j in range(sides):
        Fc.append([c0, (j + 1) % sides, j])
        Fc.append([c1, (n - 1) * sides + j, (n - 1) * sides + (j + 1) % sides])
    return trimesh.Trimesh(V, np.array(Fc), process=False)


def box_mesh(c, axis, dims):
    """Connector body: box dims (L along axis, W, H) centred at c, long side along axis."""
    import trimesh
    ax = np.asarray(axis, float)
    ax /= np.linalg.norm(ax)
    up = np.array([0, 0, 1.0]) if abs(ax[2]) < 0.9 else np.array([1.0, 0, 0])
    w = np.cross(up, ax)
    w /= np.linalg.norm(w)
    h = np.cross(ax, w)
    m = trimesh.creation.box(extents=dims)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = ax, w, h, c
    return m.apply_transform(T)


# ------------------------------------------------------------------------------------------------------------- routes
TREE = {"world": None, "base": "world", "lift": "world", "head": "world", "pan": "head", "tilt": "pan"}
for _s in ("l", "r"):
    TREE.update({f"{_s}.sh": "lift", f"{_s}.pitch": f"{_s}.sh", f"{_s}.rollout": f"{_s}.pitch", f"{_s}.yawout": f"{_s}.rollout",
                 f"{_s}.arm": f"{_s}.yawout", f"{_s}.fore": f"{_s}.arm", f"{_s}.hand": f"{_s}.fore", f"{_s}.grip": f"{_s}.hand"})
JOINT_CHILD = {"lift": "lift", "pan": "pan", "tilt": "tilt"}
for _s in ("l", "r"):
    JOINT_CHILD.update({f"{_s}.pitch": f"{_s}.pitch", f"{_s}.roll": f"{_s}.rollout", f"{_s}.yaw": f"{_s}.yawout",
                        f"{_s}.elbow": f"{_s}.fore", f"{_s}.wrist": f"{_s}.hand", f"{_s}.wroll": f"{_s}.grip"})


def downstream(frame, joint):
    c = JOINT_CHILD[joint]
    f = frame
    while f is not None:
        if f == c:
            return True
        f = TREE[f]
    return False


def joint_ranges():
    """(lo, hi) per joint: the twin's ranges (rnd/twin.py JR, as rnd/harness.py), the head's limits, the lift stroke (m)."""
    from ..params import BASELINE as D
    from ..twin import JR
    from . import upper
    r = {"lift": (D.upper.lift_min, D.upper.lift_max), "pan": tuple(upper.PAN_RANGE), "tilt": tuple(upper.TILT_RANGE)}
    for s in ("l", "r"):
        r.update({f"{s}.pitch": JR["pitch"], f"{s}.roll": JR["roll"], f"{s}.yaw": JR["yaw"], f"{s}.elbow": JR["elbow"],
                  f"{s}.wrist": JR["wpitch"], f"{s}.wroll": JR["wroll"]})
    return {k: (float(a), float(b)) for k, (a, b) in r.items()}


class Route:
    """One lead or trunk segment. pts: [(frame, (x, y, z)), …] in frame-local mm (frame "world" = robot coordinates;
    "lift" = robot coordinates at lift 0.75). A step between two frames is a joint crossing, named in `cross`
    {segment index: "spring:<joint>" | "loop:<joint>"}: a spring segment lies inside a clock-spring cassette (drawn as
    the spiral, checked by rnd/harness.py's capacity model, not here); a loop is a free service loop, rebuilt and checked
    at every swept angle. via: {part-name fragment: feature} crossings that need a hole or slot the part's owner adds.
    skip: (mm at the start, mm at the end) not checked (the lead leaves a board or a connector inside its own part)."""

    def __init__(self, rid, cable, pts, r, bend, flex=False, via=None, skip=(4.0, 4.0), ties=(), cross=None, note="",
                 group=None):
        self.id, self.cable, self.pts, self.r, self.bend, self.flex = rid, cable, pts, r, bend, flex
        self.via, self.skip, self.ties, self.cross, self.note = via or {}, skip, list(ties), cross or {}, note
        self.group = group

    def polyline(self, F):
        return np.array([(F[f] @ np.r_[np.asarray(p, float), 1.0])[:3] for f, p in self.pts])

    def centreline(self, F):
        """Dense filleted centreline, per-sample label (its frame, or 'x:spring:<joint>' / 'x:loop:<joint>' on a
        crossing) and the corner radii."""
        P = self.polyline(F)
        C, radii = fillet_path(P, max(self.bend * 1.5, 10.0))
        fr = [f for f, _ in self.pts]
        seg = [fr[i] if fr[i] == fr[i + 1] and i not in self.cross else "x:" + self.cross.get(i, "loop:?") for i in range(len(P) - 1)]
        A, B = P[:-1], P[1:]
        AB = B - A
        L2 = (AB ** 2).sum(1) + 1e-9
        t = np.clip(((C[:, None, :] - A[None]) * AB[None]).sum(2) / L2[None], 0, 1)
        D = np.linalg.norm(C[:, None, :] - (A[None] + t[..., None] * AB[None]), axis=2)
        lab = [seg[i] for i in D.argmin(1)]
        return C, lab, radii


def check_route(R, rt, st=None, joint=None):
    """Clashes of route rt with the robot at state st: {part: (min clearance mm, sample index, kind)}, kind 'fail' or
    the via feature text. With `joint`, only sample/part pairs in relative motion under that joint (≥ MOVE_HARD)."""
    R.pose(st)
    C, lab, radii = rt.centreline(R.F)
    L = np.r_[0, np.cumsum(np.linalg.norm(np.diff(C, axis=0), axis=1))]
    ok = (L >= rt.skip[0]) & (L <= L[-1] - rt.skip[1]) & np.array([not l.startswith("x:spring") for l in lab])
    idx = np.nonzero(ok)[0]
    out = {}
    if not len(idx):
        return out, C, radii, lab
    P = C[idx]
    labs = [lab[i] for i in idx]
    for n in R.near(P, rt.r + 6.0):
        if joint:
            pf = R.frame[n]
            sel = np.array([l.startswith("x:") or downstream(l, joint) != downstream(pf, joint) for l in labs])
        else:
            sel = np.ones(len(idx), bool)
        a, b = R.aabb[n]
        sel &= ((P >= a - rt.r - 6) & (P <= b + rt.r + 6)).all(1)
        if not sel.any():
            continue
        J = np.nonzero(sel)[0]
        clr = -R.sdist(n, P[J]) - rt.r
        k = int(np.argmin(clr))
        lim = MOVE_HARD if joint else -EMBED
        if clr[k] < lim:
            kind = next((v for p, v in rt.via.items() if p in n), "fail")
            out[n] = (round(float(clr[k]), 2), int(idx[J[k]]), kind)
    return out, C, radii, lab
