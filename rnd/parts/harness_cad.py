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
        F["lift~0.5"] = _tr(0, 0, 0.5 * (st["lift"] - LIFT) * 1000)            # a rolling loop's U moves at half the lift speed
        o, a = self.pan_axis
        F["head"] = np.eye(4)
        F["pan"] = _rot(a, st["pan"], o)
        for f in (0.25, 0.5, 0.75):                                              # points along a free service loop round the pan axis
            F[f"pan~{f}"] = _rot(a, f * st["pan"], o)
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

def ensure_web_meshes(log=print, env="PIP_NO_EXPORT"):
    """Export the robot CAD to rnd/out/web when it is missing or older than the CAD sources (rnd/params.py, rnd/parts/*.py),
    so a check never reads stale geometry (W26a: on main, harness_cad reported rows a fresh export no longer had).
    The oldest mesh listed in parts.txt dates the set (a partial re-export rewrites parts.txt but leaves other meshes old; a
    missing mesh counts as stale). `env`=1 (or PIP_AUDIT_NO_EXPORT=1) skips the re-export and only warns. Returns True when
    the meshes were (re)built."""
    import os
    src = [ROOT / "rnd" / "params.py", *(f for f in (ROOT / "rnd" / "parts").glob("*.py") if f.name != "harness_cad.py")]   # (this file draws no part)
    pt = WEB / "parts.txt"
    stale = False
    if pt.exists():
        stl = [WEB / f"{l.split()[0]}.stl" for l in pt.read_text().split("\n") if l.strip()]
        oldest = min((f.stat().st_mtime if f.exists() else 0.0) for f in stl) if stl else 0.0
        stale = max(f.stat().st_mtime for f in src) > oldest
        from ..video.web_export_cad import design_switches
        sw = WEB / "switches.txt"
        if (sw.read_text() if sw.exists() else "") != design_switches():
            stale = True   # W42b: exported under other PIP_* switches (a missing stamp is a pre-stamp export: re-export once)
    skip = os.environ.get(env) == "1" or os.environ.get("PIP_AUDIT_NO_EXPORT") == "1"
    if not pt.exists() or (stale and not skip):
        log(f"rnd/out/web {'is older than the CAD' if pt.exists() else 'missing'}: exporting the robot CAD "
            "(python -m rnd.video.web_export_cad --parts, ≈ 5–10 min)")
        from ..video import web_export_cad
        web_export_cad.export_parts()
        return True
    if stale:
        log(f"WARNING: rnd/out/web is older than the CAD ({env}=1: not re-exported)")
    return False


class Robot:
    """Meshes of robot.build(LIFT, POSES, covers=True) by part, each with its frame and its frame-local vertices."""

    def __init__(self, log=print):
        import trimesh
        self.log = log
        self.kin = Kin()
        ensure_web_meshes(log)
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
        """Frames and part AABBs (from the local boxes' corners) for a joint state; the meshes stay frame-local."""
        key = json.dumps(st or {}, sort_keys=True)
        if key == self._cache_state:
            return
        F = self.kin.frames(st)
        self.F = F
        self.aabb = {}
        for n in self.names:
            lo, hi = self.local[n].bounds
            C = np.array([[x, y, z, 1.0] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
            W = (F[self.frame[n]] @ C.T).T[:, :3]
            self.aabb[n] = (W.min(0), W.max(0))
        self._cache_state = key

    def world_mesh(self, n):
        m = self.local[n].copy()
        return m.apply_transform(self.F[self.frame[n]])

    def sdist(self, n, P):
        """Signed distance of world points P to part n (positive inside) at the current state, queried in the part's
        own frame so each mesh's search tree is built once."""
        import trimesh
        if n not in self._pq:
            self._pq[n] = trimesh.proximity.ProximityQuery(self.local[n])
        Fi = np.linalg.inv(self.F[self.frame[n]])
        Q = (Fi @ np.c_[P, np.ones(len(P))].T).T[:, :3]
        return self._pq[n].signed_distance(Q)

    def near(self, P, pad):
        lo, hi = P.min(0) - pad, P.max(0) + pad
        return [n for n, (a, b) in self.aabb.items() if (a <= hi).all() and (b >= lo).all()]


# ------------------------------------------------------------------------------------------------------------ geometry
def fillet_path(P, r_want, full=()):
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
        lim_in = seg[i - 1] * (1.0 if i == 1 or (i - 1) in full else 0.5)          # a `full` segment has a straight end (a clamp)
        lim_out = seg[i] * (1.0 if i == len(P) - 2 or i in full else 0.5)
        t = math.tan(th / 2)
        d = min(r_want * t, lim_in, lim_out)
        r = d / t
        radii.append((i, r))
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
TREE = {"world": None, "base": "world", "lift": "world", "head": "world", "pan": "head", "tilt": "pan", "lift~0.5": "world",
        "pan~0.25": "head", "pan~0.5": "head", "pan~0.75": "head"}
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
                 group=None, bend_static=None, bend_fan=None, fan=(0.0, 0.0), full=()):
        self.id, self.cable, self.pts, self.r = rid, cable, pts, r
        self.via, self.skip, self.ties, self.cross, self.note = via or {}, skip, list(ties), cross or {}, note
        self.group, self.fan, self.full = group, fan, set(full)
        n = len(pts) - 1
        self.flexset = set(range(n)) if flex is True else set() if not flex else set(flex)
        self.flexset |= set(self.cross)
        self.bend_f, self.bend_s = bend, (bend_static if bend_static is not None else bend)
        self.bend_fan = bend_fan if bend_fan is not None else self.bend_s
        self.bend = self.bend_f if self.flexset else self.bend_s

    def corner_need(self, i, s=None, L=None):
        """Required radius at waypoint i: none next to a clock-spring segment (the spiral is the bend: rnd/harness.py);
        the flexing rule if both neighbouring segments flex; the single-core rule inside a connector's fan-out (the
        last `fan` mm at an end, where the ribbon's cores are separated); else the fixed rule."""
        if any(str(self.cross.get(k, "")).startswith("spring") for k in (i - 1, i)):
            return 0.0
        if (i - 1) in self.flexset and i in self.flexset:
            return self.bend_f
        if s is not None and (s <= self.fan[0] or L - s <= self.fan[1]):
            return self.bend_fan
        return self.bend_s

    def corners(self, radii, F=None):
        """[(waypoint, achieved r, needed r)] for every corner of the centreline."""
        if F is not None:
            P = self.polyline(F)
            cum = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
            return [(i, round(r, 1), self.corner_need(i, cum[i], cum[-1])) for i, r in radii]
        return [(i, round(r, 1), self.corner_need(i)) for i, r in radii]

    def polyline(self, F):
        return np.array([(F[f] @ np.r_[np.asarray(p, float), 1.0])[:3] for f, p in self.pts])

    def centreline(self, F):
        """Dense filleted centreline, per-sample label (its frame, or 'x:spring:<joint>' / 'x:loop:<joint>' on a
        crossing) and the corner radii."""
        P = self.polyline(F)
        C, radii = fillet_path(P, max(self.bend * 1.5, 10.0), self.full)
        fr = [f for f, _ in self.pts]
        seg = [fr[i] if fr[i] == fr[i + 1] and i not in self.cross else f"x:{self.cross.get(i, 'loop:?')}|{fr[i]}|{fr[i + 1]}" for i in range(len(P) - 1)]
        A, B = P[:-1], P[1:]
        AB = B - A
        L2 = (AB ** 2).sum(1) + 1e-9
        t = np.clip(((C[:, None, :] - A[None]) * AB[None]).sum(2) / L2[None], 0, 1)
        D = np.linalg.norm(C[:, None, :] - (A[None] + t[..., None] * AB[None]), axis=2)
        lab = [seg[i] for i in D.argmin(1)]
        return C, lab, radii


def _arc(c, r, z, a0, a1, n=None):
    """Points on a horizontal circle (world) from angle a0 to a1 (deg)."""
    n = n or max(2, int(abs(a1 - a0) / 15) + 1)
    return [(c[0] + r * math.cos(math.radians(a)), c[1] + r * math.sin(math.radians(a)), z) for a in np.linspace(a0, a1, n)]


def _rz(p, deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return (c * p[0] - s * p[1], s * p[0] + c * p[1], p[2])


def _mk(rid, wires, pts, flex=False, ribbon=False, frame="world", **kw):
    from .. import harness as H
    pts = [(frame, p) if not (isinstance(p, tuple) and isinstance(p[0], str)) else p for p in pts]
    return Route(rid, wires, pts, H.bundle_r(wires, ribbon), H.bend_min(wires, True), flex=flex,
                 bend_static=H.bend_min(wires, False), bend_fan=H.bend_fan(wires), **kw)


RING_R, RING_Z = 60.0, 140.0       # base trunk ring under the deck (deck underside z 149; battery top z 98; hangers r ≥ 73)
NODE_ROW = [(80.0, 100.0), (108.0, 108.0), (94.0, 94.0), (100.0, 80.0)]   # v5: B-CLF1 … 4 GH5 sites on the base node (tray top z 66), ≥ 15 mm apart (finger room)


def base_routes():
    """Base (world frame). The ring trunk runs r 60 at z 140 under the deck, tied to printed tie bars on the deck ribs."""
    R = []
    ring = _arc((0, 0), RING_R, RING_Z, -45, -320, 20)
    # W36c: the leads end on the W31a boards' terminals (docs/rnd/safety_board_kicad.md, base.PB_STUDS / LB_HEADERS): lugs on the
    # power board's studs (from above; under the logic board they are fitted before it goes on, the leads running between the boards
    # at z ≈ 66–76 and leaving the stack over the strip), plugs into the logic board's top-edge headers (from above, z 104)
    R.append(_mk("B-RING", {"14s": 2, "26tp": 1, "22e": 2, "26c": 2}, [(-13.4, -69.0, 57.0), (6.0, -57.4, 86.0), (20.0, -46.0, 96.0),
                 (38.0, -46.0, 104.0), (50.0, -30.0, 124.0)] + ring, group="base trunk",   # meets the ring start along its tangent
                 # W38a: the J20 / J21 lugs are fitted from inboard and above (up and +x, +y at ≈ 55° off the stud axis): straight up,
                 # the finger met the w270 hanger 45 mm over the studs; the lead rises inboard of the hanger, then over B-PLUG / B-SOL
                 # (lane separation in the strip-junction corridor x 25–46, y −40 … −64)
                 skip=(3.0, 2.0), note="VBUS_B pair (F 20 A, category-1 base channel: J20 / J21 lugs in the strip, under the w270 hanger) + CAN A, T-spliced drops"))
    R.append(_mk("B-PLUG", {"14s": 4, "18s": 4, "26c": 8, "26tp": 1}, [(102.5, -147.5, 54.0), (102.5, -147.5, 70.0), (84.0, -128.0, 74.0),
                 (62.0, -90.0, 76.0), (40.0, -68.0, 78.0), (31.0, -62.0, 88.0), (29.0, -52.0, 112.0),
                 (5.0, -15.0, 114.0), (-20.0, 0.0, 114.0), (-20.0, 0.0, 144.0)], group="base trunk", skip=(6.0, 16.0),   # W36c: from J11 / J12 (arm ±) under the logic board   # W31b: housing 4 mm up (its finger room cleared the battery top by −2 mm); its last 16 mm inside the plug
                 note="power board → mast-foot plug (base half): arm feeds, 12 V-input, logic, e-stop loop, safety signals, CAN A"))
    for k, ang in enumerate((0, 90, 180, 270)):
        a = ang + 25.0
        end = (RING_R * math.cos(math.radians(a)) * 0.92, RING_R * math.sin(math.radians(a)) * 0.92, RING_Z - 6)
        pts = [_rz((83.0, 0.0, 80.0), ang), _rz((80.0, 4.0, 84.0), ang), _rz((79.0, 32.0, 96.0), ang), _rz((70.0, 40.0, 122.0), ang), end]
        if ang == 180:                                     # W31b (guide v5 finger probe): its XT30 meets the drop from below / outboard of the
            a = 200.0                                      # battery corner, heading up and +y, so the finger room is clear of the right ballast cradle
            end = (RING_R * math.cos(math.radians(a)) * 0.92, RING_R * math.sin(math.radians(a)) * 0.92, RING_Z - 6)
            pts = pts[:3] + [(-74.0, -44.0, 104.0), (-48.3, -40.0, 112.7), end]
        if ang == 270:                                     # W38a: its XT30 end clear of the logic board's corner (46, −46) as the board is lowered
            pts[3] = (38.0, -57.0, 112.0)                  # its XT30 parks and is plugged from below / outboard, clear of the hanger
        R.append(_mk(f"B-W{ang:03d}", {"16s": 2, "26tp": 1}, pts, group="pigtail", skip=(3.0, 0.0)))
    from . import upper
    R.append(_mk("B-LIFT", {"16s": 2, "26tp": 1}, list(upper.LIFT_LEAD["pts"]) + [upper.LIFT_PLUG["front"]], group="pigtail", skip=(2.0, 0.0),   # W33b: behind the can, then outboard of its −Y lug to the plug pocket (upper.LIFT_PLUG)
                 via={"lift_cover": "lift cover: rear pocket for the lift pigtail's bend", "deck": "deck quarter: Ø12 grommet hole for the lift pigtail"}))
    R.append(_mk("B-SOL", {"18s": 2}, [(0.0, 52.0, 118.0), (30.0, 20.0, 116.0), (36.0, -34.0, 112.0), (40.0, -42.0, 96.0), (43.0, -52.0, 84.0), (44.0, -60.0, 70.0),
                 (48.0, -78.0, 64.0), (56.0, -100.0, 62.0), (64.4, -131.2, 62.0), (64.4, -131.2, 49.0)],   # W38a: the +x lane of the corridor, under B-PLUG between the boards
                 group="pigtail", note="caster-release solenoids (D29 four: one per caster guide cavity) → J24–J27 (JST-VH, one column under the logic "
                 "board, plugged before it goes on); drawn as one lead from the base centre to the column's top pair"))
    R.append(_mk("B-BMS", {"26tp": 1, "26c": 2}, [(55.0, 20.0, 99.5), (45.0, 36.0, 102.0), (18.9, 51.9, 103.0), (18.9, 51.9, RING_Z - 7)],
                 group="pigtail"))   # W31b (guide v5): its drop moves θ −40° → 70° (z 133), met straight from below beside the pack's +y face, so
    #                                  the finger room runs down past the pack (at θ −40° it hit the w0 can, its hanger, the pack, the w0 drop's mate
    #                                  and the lidar lead whichever way it came in)
    from . import base as _b
    xt = _b.XT90
    R.append(_mk("B-BAT", {"10s": 2}, [(48.0, 36.0, xt["z"]), (44.0, 46.0, xt["z"]), (30.0, xt["y"], xt["z"]), (xt["face"], xt["y"], xt["z"])],   # W38a: the XT90 pair over the tray's +y wall
                 group="pigtail", skip=(6.0, 0.0),
                 note="pack lead leaves the battery's +y face near its front, the XT90 pair lies flat over the battery tray's +y wall beside it "
                      "(base.XT90: the pack half plugs toward −x, mating face x −14; chassis half → F1's input stud and J3, 10 AWG, not drawn)"))
    R.append(_mk("B-NODE", {"26tp": 1, "18s": 2}, [(85.0, 85.0, 66.0), (84.0, 84.0, 100.0), (60.0, 62.0, 106.0), (44.0, 44.0, RING_Z - 5)], group="pigtail"))   # W36c: up first (W38a: the saddle is gone; kept)
    for k, a in enumerate((25.0, -25.0, 155.0, 205.0)):
        p0 = (215 * math.cos(math.radians(a)), 215 * math.sin(math.radians(a)), 33.0)
        sx, sy = (1 if abs(a) < 90 else -1), (1 if math.sin(math.radians(a)) > 0 else -1)
        p1 = (185.0 * sx, 95.0 * sy, 125.0) if a != 25.0 else (200.0, 100.0, 125.0)   # W36c: B-CLF1 rises outboard of clamp plate a's R2
        site = NODE_ROW[k]                                 # v5: its own GH5 on the base node (was one point for all four)
        mid = [(130.0, 100.0, 128.0)] if a == 25.0 else [(150.0, -70.0, 128.0), (112.0, 30.0, 128.0)] if a == -25.0 else \
            [(-169.0, 92.0 * sy, 134.0), (-159.0, 50.0 * sy, 134.0), (-40.0, 45.0, 118.0), (40.0, 74.0, 122.0)] if sy > 0 else \
            [(-169.0, 92.0 * sy, 134.0), (-159.0, 50.0 * sy, 131.0), (-40.0, -45.0, 126.0), (-8.0, -30.0, 124.0), (36.0, 66.0, 126.0)]
        R.append(_mk(f"B-CLF{k + 1}", {"sh4": 1, "26c": 1}, [p0, p1] + mid + [(site[0], site[1], 100.0), (site[0], site[1], 66.5)], group="pigtail",
                     via={"belly": "belly pan: 10 × 10 window under the cliff ToF"}))
    f1in = (_b.F1["c"][0] + _b.F1["studs"][0][0], _b.F1["c"][1] + _b.F1["studs"][0][1])
    R.append(_mk("B-DOCK", {"18s": 2, "26c": 1}, [(176.0, 168.0, 70.0), (205.0, 118.0, 72.0), (200.0, 112.0, 116.0), (160.0, 92.0, 118.0),
                 (100.0, 84.0, 116.0), (60.0, 112.0, 126.0), (0.0, 115.0, 128.0), (-60.0, 112.0, 130.0), (f1in[0], 120.0, 112.0),
                 (f1in[0], f1in[1], 82.0), (f1in[0], f1in[1], 68.5)],
                 group="pigtail", skip=(12.0, 1.0),   # W38a: over the w90 can (z ≥ 126, outboard of its hanger, inboard of the pod bridge) down to F1's input stud in the rear-left cell
                 note="dock pads (+, −, ID) → the supply input at F1 (power bracket, rear-left cell; ID → base node): W36c ESTIMATE of the charge path's entry, electrical owner to confirm"))
    R.append(_mk("B-LDR", {"26c": 4}, [(160.0, 0.0, 158.0), (147.0, 0.0, 155.0), (140.0, 0.0, 138.0), (136.0, 0.0, 130.0), (116.0, -10.0, 130.0), (108.0, -30.0, 134.0), (70.0, -30.0, 136.0),
                 (40.0, -20.0, 130.0), (20.0, -2.0, 134.0), (-8.0, 0.0, 134.0)], group="pigtail",   # W31b: its SM4 4 mm lower (finger room under the w0 hanger's tie tab)
                 via={"deck": "deck quarter: Ø8 grommet hole behind the lidar", "lidar": "lidar: cable exit"}, skip=(4.0, 4.0),
                 note="RPLIDAR C1 UART (5 V, GND, TX, RX) to the plug; the USB-UART adapter moves to the torso"))
    R.append(_mk("B-BLT", {"26c": 3}, [(126.0, 220.0, 48.0), (120.0, 205.0, 52.0), (126.0, 194.0, 112.0), (100.0, 140.0, 114.0), (92.0, 112.0, 80.0),
                 (92.0, 112.0, 70.0)],   # W36c: over the end of clamp plate b
                 group="pigtail", via={"skirt": "skirt quarter: Ø5 hole for the light-ring lead", "bumper_light": "light ring: lead exit"},
                 skip=(4.0, 1.0)))   # v5: its first 4 mm are in the ring's own lead exit
    # W41a: R5 (RH-50 pre-charge, standing on the power bracket in the rear-left cell) → J6 (2-way 5 mm terminal block under the logic
    # board's place, wire entry on its +y face): from R5's top terminal over the bracket wall, down the corridor between the left
    # ballast cradle (x ≤ −59) and the w90 can (x ≥ −43.3), diagonally over the battery top under B-ESB, down between the battery's
    # −y face and the board's +y edge, over band A's bar and under the logic board to J6. Fitted with the chassis leads before
    # the logic board (HOOKUP). The pair's second wire (R5's bottom terminal) runs up the resistor's −x face to join it (+≈ 60 mm).
    # Routed 0.33 m, over the ≈ 0.3 m guidance: R5 → J6 is 0.29 m straight, and the lead must climb over the battery (top z 98) and
    # drop past band A's bar under the logic board, so no route from the rear-left cell is ≤ 0.3 m; nearer belly cells are full
    # (K1, ballast cradles, the board L, the w270 / w0 cans) or over the logic board (blocks its removal). W41a report: accept for
    # this pulse-only lead, or move J6 to the strip's −x end in the next power-board revision (≈ 0.25 m).
    r5, j6 = _b.R5, _b.PB_J6
    zt = r5["z0"] + _b.NH50["body"][0] + (_b.NH50["L"] - _b.NH50["body"][0]) / 2     # top terminal tip
    j6y = j6["c"][1] + j6["s"][1] / 2                                                  # its +y (wire entry) face
    R.append(_mk("B-PCH", {"18s": 2}, [(r5["c"][0], r5["c"][1], zt - 3.0), (r5["c"][0], r5["c"][1], zt + 4.0), (-55.0, 118.0, 113.0),
                 (-47.0, 54.0, 107.0), (62.0, -41.5, 103.0), (63.0, -43.5, 80.0), (68.0, -56.0, 71.0), (82.0, -90.0, 54.0),
                 (j6["c"][0], j6y + 4.0, _b.PB_TOP + 9.0), (j6["c"][0], j6y - 2.0, _b.PB_TOP + 9.0)],
                 group="chassis lead", skip=(6.0, 4.0),
                 note="pre-charge pair R5 → J6 (K2_C, VBUS; 18 AWG: the 3.3 Ω pulse only); the base's ≈ 0.3 m chassis-lead guidance (safety_board_kicad.md)"))
    R.append(_mk("B-ESB", {"22e": 4, "26c": 1}, [(-205.0, 100.0, 158.0), (-205.0, 100.0, 136.0), (-175.0, 92.0, 138.0), (-165.0, 50.0, 138.0), (-120.0, 48.0, 138.0),
                 (-60.0, 32.0, 106.0), (24.0, -22.0, 104.0), (46.0, -32.0, 108.0), (70.0, -40.0, 118.0), (93.0, -54.0, 124.0), (93.0, -54.0, 104.5)], group="pigtail",   # W36c: to J15 (S2) on the logic board
                 via={"deck": "deck quarter: Ø10 hole under the base e-stop"}, skip=(3.0, 1.0),
                 note="base mushroom: not in the CAD; drawn on the deck at the rear left"))
    return R


# Lift crossing: two flat-ribbon rolling loops beside the static belt duct (covers.belt_duct, x −148.2 … −120.8, y −10 … 6),
# the umbilical on its +y face and the head lead on its −y face, the moving runs on the spine pod's side walls (which ride
# the lift). A hanging U moves at half the lift speed ("lift~0.5"). Umbilical: fixed end at mid-stroke (fold former at
# UMB_FOLD), Lr = run length between the ends; head lead: fixed end at the duct top.
DUCT_X = -135.0                       # ribbon centre line (x) on the duct faces (face x −148 … −121)
POD_BOT = -62.0                       # spine pod floor relative to the lift (covers.torso_frame zp = lift − 62)
UMB = dict(y_feed=8.1, y_fixed=20.1, y_move=58.8, fold=660.0, Lr=400.0)        # fold former r 6 → fixed run at y 20.1; pod wall |y| 63
HEADL = dict(y_fixed=-12.1, y_move=-58.8, top=1160.0, Lr=920.0)


# W33b (guide v5 checker, "hub board finger room", 31 rows): the v5 hub board stood on edge at y = 0 with headers on both
# faces plugging along ±y, which left 27 mm between a header and the pitch cans for a Ø20 finger plus the park travel. The
# hub board now lies FLAT on the tray floor (upper.HUB_TRAY, floor top at lift − 37.5) and every lead plugs DOWN into it on
# a 20 mm grid: columns x −4 / 16 / 36, rows y 0, ±20, ±40 (13 sites; (16, ±20) are the AI bay's posts at (24, ±12)); W40b
# (D20): re-laid as a hex grid inside |y| 35, see HUB_SITE.
# Above the board the torso is open to its top (z 853) but for the AI bay's ring walls (z ≥ 794, x ≥ 23), so each plug's
# finger column (Ø20, park + 30 mm over its rear face) is clear: the carriage (x ≤ −16), the deck's back flange (x ≤ −14,
# z ≤ 734), the cans (|y| ≥ 56.6), the Pi (x ≥ 47) and the posts (≥ 13.2 from a site) stay outside it, and a neighbour's
# connector (≤ 9 mm half-width) is ≥ 1 mm off it. Leads come in lanes: from the back (umbilical y 47, pawl y 53, head lead
# y −47) beside the carriage through the shoulder bracket's window (z 706 … 752), then along column x −4; the pitch drops
# straight off the cans' inboard faces; the pitch ribbons and encoder leads off the bracket tops; speaker, chest light and
# mic from the front (the mic down inside the AI bay's ring, under its walls); the torso e-stop from the top. In a column
# the lead to the site nearest its entry edge turns lowest and the farther ones pass over it, above its parked connector.
# Robot coordinates at lift 0.75 (frame "lift"); the board is not drawn (each site's socket box stands for its header).
# A route ends on the header's mating face (HUB_Z), so its connector body stands on it along +z.
HUB_Z = 713.0                                  # header mating face, 0.5 mm over the tray floor (lift − 37.5 = 712.5)
# W40b (D20): the GIM8108-8 pitch cans' rear faces stand at |y| 46.6 (GIM6010 56.6), so the ±40 row's Ø20 finger columns
# (PIT, PEN, TRKT: to |y| 50) ran 2–3.3 mm into the cans / caps (guide 15.2 / 15.3, 22 rows) and the tray (|y| ≤ 46) stopped
# the pitch swap. The board is re-laid inside |y| 35 (finger to 45: 1.6 mm off the can face) on a hex grid at 20 mm: rows
# 0 and ±35 at x −4 / 16 / 36, rows ±17.5 at x 6 / 26 (staggered 10 mm: 20.2 mm between neighbours, so a neighbour's
# connector (≤ 9 mm half-width) still stays ≥ 1 mm off a finger column). Same 13 sites and the same row per lead as the
# 20 mm grid (outer: pitch motor, encoder, arm ribbon; ±17.5: umbilical / speaker, head lead / chest light; centre: pawl,
# e-stop, mic); the AI bay's rear posts move out of the grid to (42.5, ±17.5) (upper.HUB_TRAY, now |y| ≤ 36).
HUB_SITE = {"PIT": (-4.0, 35.0), "UMB": (6.0, 17.5), "PWL": (-4.0, 0.0), "HLIFT": (6.0, -17.5),
            "PEN": (16.0, 35.0), "EST": (16.0, 0.0),
            "TRKT": (36.0, 35.0), "SPK": (26.0, 17.5), "MIC": (36.0, 0.0), "CHL": (26.0, -17.5)}   # (x, y); PIT / PEN / TRKT: left (+y), mirrored on the right


def _hub(key, z=HUB_Z):
    x, y = HUB_SITE[key]
    return (x, y, z)


def _hub_sh(key, z=HUB_Z):
    """A hub-board site (or the point straight over it at height z) in the left shoulder-module frame (the right arm's frame
    mirrors it)."""
    return _hub_sh_pt(_hub(key, z))


def _hub_sh_pt(p):
    from ..params import BASELINE as D
    return (p[0] - D.arm.shoulder_x * 1000, p[1] - D.arm.shoulder_y * 1000, p[2] - LIFT * 1000)


def _u_bottom(z_fix, Lr, lift=LIFT):
    """z of the U's tangent level for a hanging loop: fixed end z_fix, moving end at the pod floor."""
    z_m = lift * 1000 + POD_BOT
    return (z_fix + z_m - Lr) / 2


# W37a (D20): the GIM8108-8 pitch cans' rear faces stand at |y| 46.6 (GIM6010 56.6), so the torso leads' lanes beside the
# carriage (umbilical y 47, pawl y 53, head lead y −47) ran through them. From the shoulder tie's window (|y| 44 … 57) they
# now drop into the 3.6 mm between the carriage's side face (|y| 43) and the cans' rear faces, once past the tie (x > −70,
# where the cans' sleeves start at x −61 at that height): the umbilical (2.9 mm ribbon) and the pawl lead (Ø3.3) at Y_GAP,
# the pawl lead ≥ 20 mm above the umbilical; the head lead mirrored on −y.
Y_GAP = 44.8


def _d20_pitch():
    from . import cartridge_m as cm, shoulder
    return shoulder.MOT is cm.MOTOR_8108


def torso_routes():
    R = []
    zU = _u_bottom(UMB["fold"], UMB["Lr"])
    yc = (UMB["y_fixed"] + UMB["y_move"]) / 2
    rU = (UMB["y_move"] - UMB["y_fixed"]) / 2
    zp = LIFT * 1000 + POD_BOT
    umb = [("world", (-20.0, 0.0, 178.0)), ("world", (-20.0, 0.0, 200.0)), ("world", (-22.0, 45.0, 252.0)), ("world", (-100.0, 62.0, 252.0)),
           ("world", (-160.0, 30.0, 252.0)), ("world", (-147.0, UMB["y_feed"], 258.0)), ("world", (DUCT_X, UMB["y_feed"], 300.0)),
           ("world", (DUCT_X, UMB["y_feed"], UMB["fold"] + 6)), ("world", (DUCT_X, UMB["y_fixed"], UMB["fold"] + 6)),
           ("lift~0.5", (DUCT_X, UMB["y_fixed"], zU - rU)), ("lift~0.5", (DUCT_X, UMB["y_move"], zU - rU)),
           ("lift", (DUCT_X, UMB["y_move"], zp)), ("lift", (DUCT_X, UMB["y_move"], zp + 24)), ("lift", (-112.0, 52.0, zp + 28)),
           ("lift", (-98.0, 50.0, zp + 28))] + ([("lift", (-66.0, 50.0, zp + 28)), ("lift", (-58.0, Y_GAP, zp + 32)), ("lift", (-20.0, Y_GAP, 750.0)), ("lift", (-8.0, Y_GAP, 757.0))]
                                                if _d20_pitch() else [("lift", (-56.0, 47.0, zp + 28)), ("lift", (-8.0, 47.0, 757.0))]) + [("lift", (-4.0, 36.0, 757.0)),
           ("lift", _hub("UMB", 757.0)), ("lift", _hub("UMB"))]                # W33b: up past the bracket's window, over the pitch drop
    R.append(_mk("U-UMB", {"16e": 4, "18e": 4, "26tp": 1, "26c": 12}, umb, ribbon=True, group="lift umbilical",
                 cross={8: "loop:lift", 10: "loop:lift"}, flex=range(8, 11), full=(8, 10), skip=(8.0, 2.0),
                 via={"coupling": "coupling block: pocket for the upper plug half + ribbon exit", "spine_pod": "spine pod: side walls out to |y| 63 + floor slots for the ribbons, duct hole +4 mm on −y, +14 on +y (fold well)",
                      "collar": "torso collars: duct hole +4 mm on −y, +14 on +y (the umbilical fold and fixed leg)",
                      "torso_shell": "torso back wall: ribbon slot", "back_plate": "back plate: ribbon slot"},
                 note="flat ribbon (PET carrier): 4 × 16 AWG (arm feeds), 4 × 18 AWG (12 V-input, logic), CAN A, 12 signal cores; rolling loop R "
                      f"{rU:.1f} beside the belt duct, fold former at z {UMB['fold']:.0f}"))
    zH = _u_bottom(HEADL["top"], HEADL["Lr"])
    ycH = (HEADL["y_fixed"] + HEADL["y_move"]) / 2
    rH = (HEADL["y_fixed"] - HEADL["y_move"]) / 2
    oH = 2 if _d20_pitch() else 0                  # W37a: the D20 lane adds 2 points before the loop (its index keys below)
    head = [("lift", _hub("HLIFT")), ("lift", _hub("HLIFT", 757.0)), ("lift", (-4.0, -36.0, 757.0))] + (
            [("lift", (-8.0, -Y_GAP, 757.0)), ("lift", (-20.0, -Y_GAP, 750.0)), ("lift", (-58.0, -Y_GAP, zp + 32)), ("lift", (-66.0, -50.0, zp + 28))]
            if _d20_pitch() else [("lift", (-8.0, -47.0, 757.0)), ("lift", (-56.0, -47.0, zp + 28))]) + [
            ("lift", (-98.0, -50.0, zp + 28)), ("lift", (-112.0, -54.0, zp + 26)),
            ("lift", (DUCT_X, HEADL["y_move"], zp + 24)), ("lift", (DUCT_X, HEADL["y_move"], zp)),
            ("lift~0.5", (DUCT_X, HEADL["y_move"], zH - rH)), ("lift~0.5", (DUCT_X, HEADL["y_fixed"], zH - rH)),
            ("world", (DUCT_X, HEADL["y_fixed"], HEADL["top"])), ("world", (DUCT_X, -36.0, 1185.0)), ("world", (-128.0, -36.0, 1228.0)),
            ("world", (-110.0, -34.0, 1236.0)), ("world", (-110.0, -34.0, 1244.0))]
    R.append(_mk("H-LIFT", {"18e": 2, "22e": 2, "26tp": 1, "26c": 1, "usb3f": 1}, head, ribbon=True, group="head lead",
                 cross={8 + oH: "loop:lift", 10 + oH: "loop:lift"}, flex=range(8 + oH, 11 + oH), full=(8 + oH, 10 + oH), skip=(2.0, 2.0),   # W33b: the frame changes (were labelled 6 / 8, one off); W37a: + oH points
                 via={"spine_pod": "spine pod: side walls out to |y| 63 + floor slots for the ribbons, duct hole +4 mm on −y, +14 on +y (fold well)",
                      "collar": "torso collars: duct hole +4 mm on −y, +14 on +y (the umbilical fold and fixed leg)", "torso_shell": "torso back wall: ribbon slot",
                      "back_plate": "back plate: ribbon slot", "mast_cap": "mast cap: floor opening beside the duct (−y) + 6 × 24 ribbon slot in its top beside the head bracket"},
                 note=f"head lead across the lift: rolling loop R {rH:.1f} on the duct's −y face, fixed end at z {HEADL['top']:.0f}"))
    # torso pigtails (lift frame = robot coordinates at lift 0.75)
    # W33b: down through the e-stop's Ø22 panel hole (upper.ESTOP), over the shoulder cans' tops, then straight down onto the board
    R.append(_mk("T-EST", {"22e": 4, "26c": 2}, [("lift", (-30.0, 80.0, 856.0)), ("lift", (-30.0, 80.0, 846.0)), ("lift", (6.0, 36.0, 836.0)),
                 ("lift", _hub("EST", 800.0)), ("lift", _hub("EST"))], group="pigtail", skip=(3.0, 1.0),
                 via={"torso_shell": "torso top: the e-stop's Ø22 panel hole (upper.ESTOP)"}))
    # W40b: the speaker and chest-light leads come in between the AI bay's rear post (42.5, ±17.5) and the arm ribbon's parked
    # XT60 on the board's outer row (36, ±35; guide 7.2 / 7.11 / 15.3: across the old (46, ±40) corner they ran through it)
    R.append(_mk("T-CHL", {"26c": 3}, [("lift", (128.0, -60.0, 720.0)), ("lift", (112.0, -68.0, 730.0)), ("lift", (100.0, -68.0, 752.0)),
                 ("lift", (60.0, -62.0, 752.0)), ("lift", (52.0, -30.0, 752.0)), ("lift", (40.0, -24.0, 752.0)), ("lift", _hub("CHL", 752.0)), ("lift", _hub("CHL"))],
                 group="pigtail", skip=(1.0, 1.0)))
    R.append(_mk("T-SPK", {"22e": 2}, [("lift", (110.0, 50.0, 690.0)), ("lift", (110.0, 82.0, 700.0)), ("lift", (60.0, 82.0, 746.0)), ("lift", (52.0, 30.0, 752.0)), ("lift", (40.0, 24.0, 752.0)),
                 ("lift", _hub("SPK", 752.0)), ("lift", _hub("SPK"))],
                 group="pigtail", note="speaker (3 W, Ø40): not in the CAD; drawn behind the chest at the lower front"))
    R.append(_mk("T-MIC", {"usb2": 1}, [("lift", (100.0, 0.0, 851.0)), ("lift", (100.0, 0.0, 785.0)), ("lift", _hub("MIC", 785.0)), ("lift", _hub("MIC"))],
                 group="pigtail", note="USB mic array: not in the CAD; drawn under the torso top at the front; W33b: down inside the AI bay's ring and under its rear wall"))
    pwl = ([("lift", (-76.0, 53.0, 744.0)), ("lift", (-63.5, Y_GAP, 748.0)), ("lift", (-30.0, Y_GAP, 766.0))] if _d20_pitch() else
           [("lift", (-56.0, 53.0, 744.0)), ("lift", (-28.0, 53.0, 764.0))])   # W37a D20: in the carriage / can gap above the umbilical
    R.append(_mk("T-PWL", {"18s": 2}, [("lift", (-110.0, 23.0, 741.0)), ("lift", (-108.0, 47.0, 744.0)), ("lift", (-98.0, 53.0, 744.0))] + pwl + [
                 ("lift", _hub("PIT", 764.0)), ("lift", _hub("PWL", 764.0)), ("lift", _hub("PWL"))],
                 group="pigtail", skip=(4.0, 1.0),
                 via={"torso_shell": "torso back wall: ribbon slot", "back_plate": "back plate: ribbon slot"}))
    return R


# W33b (guide v5 checker, "head", 9 rows): where the head's plugs mate (pan / tilt frames = robot coordinates at pan = tilt = 0).
# screen: the head lead's SM4 on a header on the screen board's back face (x 73.5) near its top, plugging +x: behind it the
#   finger column (x 2 … 49, z 1410 … 1430) is inside the round back, over the cross-tube, the bosses and the yoke (it used to
#   plug +y beside the −Y pivot stub, its column into the stub and the shell's side wall, and its parked body in the wall).
# cam: the camera's USB-C on its back face (x 53), the FPC branch leaving the head lead between the stub exit and neck_via.
# tilt_socket: the tilt servo's bus socket, in the tilt sleeve's top window (cartridge_s: x 11.3 … 25.3, y 74.5 … 82.5 here);
#   ttl: the TTL branch's socket on top of the cross-tube at y 40 (the stock lead's plug goes DOWN onto it, finger room above).
# pan: the pan servo lead's plug, down onto the head lead's TTL break on the mast cap's top (z 1239), beside the head bracket.
HEAD_SITE = dict(neck_via=(36.0, -84.0, 1418.0), screen=(73.0, -60.0, 1420.0), cam_branch=(41.75, -98.0, 1401.5), cam=(52.3, -30.0, 1316.0),
                 tilt_socket=(18.3, 78.5, 1380.5), ttl=(36.0, 40.0, 1386.0), pan=(-98.0, -32.0, 1239.5))


def head_routes():
    """Head lead past the pan joint (free loop, rebuilt at every pan angle) and through the neck to the head."""
    R = []
    pts = [("world", (-110.0, -34.0, 1244.0)), ("pan~0.25", (-100.0, -44.0, 1262.0)), ("pan~0.5", (-84.0, -44.0, 1277.0)),
           ("pan~0.75", (-68.0, -34.0, 1289.0)), ("pan", (-58.0, -21.0, 1298.0)), ("pan", (-40.0, 0.0, 1312.0)),
           ("pan", (25.0, 0.0, 1353.0)), ("pan", (47.5, -20.0, 1367.4)), ("pan", (47.5, -62.0, 1367.4)),
           ("tilt", (47.5, -104.0, 1367.4)), ("tilt", (47.5, -112.0, 1385.0)), ("tilt", HEAD_SITE["neck_via"]), ("tilt", (30.0, -60.0, 1420.0)),
           ("tilt", HEAD_SITE["screen"])]   # W33b: the SM4 plugs +x into a header on the screen board's back, near its top (finger room behind it)
    R.append(_mk("H-NECK", {"18e": 2, "22e": 2, "26tp": 1, "26c": 1, "usb3f": 1}, pts, ribbon=True, group="head lead",
                 cross={0: "loop:pan", 1: "loop:pan", 2: "loop:pan", 3: "loop:pan", 8: "loop:tilt"}, flex=range(0, 9), skip=(2.0, 2.0),
                 via={"yoke": "yoke: Ø10 cable bore along the neck bar + its entry at the riser hub", "head_pivot_stub": "−Y pivot stub: Ø17 bore (exists) + Ø8 side exit 12 mm inboard of its flange"},
                 note="pan ±90°: free loop ≈ 120 mm; tilt −10…+15°: torsion on the −Y pivot axis"))
    # W33b: the camera's USB-C on its back face; the plug comes in from above-behind (15° down), so the finger column behind it
    # stays inside the head's round back and clear of the neck saddle (a level one reached r 81.6 about the tilt axis: the saddle is at r 78.6)
    R.append(_mk("H-CAM", {"usb3f": 1}, [("tilt", HEAD_SITE["cam_branch"]), ("tilt", (66.0, -88.0, 1385.0)), ("tilt", (64.0, -80.0, 1350.0)),
                 ("tilt", (30.0, -48.0, 1330.0)), ("tilt", (23.5, -30.0, 1323.8)), ("tilt", HEAD_SITE["cam"])],
                 group="pigtail", skip=(1.0, 1.0), note="Gemini 2 USB 3.0 on the flat FPC (USB-C at the camera's back)"))
    # W33b: the tilt servo's stock lead, from its bus socket (cartridge_s: the sleeve's window on its top face) over the +Y boss to
    # the head lead's TTL branch, which leaves the cross-tube through a Ø8 hole in its top (upper.TTL_HOLE) and is plugged there
    R.append(_mk("H-TLT", {"sts3": 1}, [("pan", HEAD_SITE["tilt_socket"]), ("pan", (18.3, 78.5, 1396.0)), ("pan", (30.0, 56.0, 1410.0)),
                 ("pan", (HEAD_SITE["ttl"][0], HEAD_SITE["ttl"][1], 1410.0)), ("pan", HEAD_SITE["ttl"])],
                 group="pigtail", skip=(3.0, 0.0), via={"tilt_sleeve": "tilt cartridge sleeve: its bus-connector window (cartridge_s)"}))
    # W33b: the pan servo's lead plugs DOWN onto the head lead's TTL break lying on the mast cap's top (it plugged −x into the head
    # bracket's corner: the finger column ran 1.6 mm into the bracket)
    R.append(_mk("H-PAN", {"sts3": 1}, [("world", (-60.0, -14.0, 1262.0)), ("world", (-82.0, -26.0, 1272.0)), ("world", (HEAD_SITE["pan"][0], HEAD_SITE["pan"][1], 1272.0)),
                 ("world", HEAD_SITE["pan"])], group="pigtail", skip=(1.0, 0.0)))
    return R


# Arm trunk (D14 ribbon: 2 × 16 AWG ETFE, CAN B1 + B2 pairs, slim USB; one per arm) in the arm's own frames, so the same
# local points serve both sides (the right arm's frames carry the mirror). Through the printed links it runs in internal
# channels the link owners cut (the `via` list); it never crosses a motor, bearing, shaft, belt or pulley.
ARM_RIBBON = {"16e": 2, "26tp": 2, "usb2": 1}
ARM_VIA = {"roll_link": "roll link: internal ribbon channel 12 × 4 mm (ferrule bore → neck → along the spring bar)",
           "ferrule_m": "arm-side ferrule: pocket for the arm half of the detach plug (Ø24 bore, 16 mm deep)",
           "pitch_hub": "pitch hub: pocket for the torso half of the detach plug in the Ø24 bore + the ribbon from the side window",
           "yaw_block": "yaw block: ribbon channel 12 × 4 mm down the +X clevis arm to the yaw band",
           "roll_spring_hub": "roll spring hub: ribbon slot through its disc (the spiral's inner end) into the clevis channel",
           "roll_spring_ring": "roll clock-spring ring: move the ribbon exit window to the −y side at the bar (y 30, z 0)",
           "yaw_spring_ring": "yaw clock-spring ring: ribbon window on its +X side (x 44, z −82)",
           "yaw_band": "yaw band: 12 × 4 slot for the ribbon at x 50–58",
           "yaw_plate_bot": "bottom yaw plate: ribbon slot into the cassette",
           "yaw_shaft": "yaw shaft: side window at the hub level into its Ø16 bore (the ribbon's inner end, harness.md)",
           "upper_bone": "upper bone: ribbon channel on the +Y wall from the neck tube to the elbow cassette",
           "cf_neck": "neck tube: the elbow node and the ribbon ride inside it (Ø38 bore); slot at its bottom end",
           "bone_tie": "neck tube: slot at its bottom end",
           "forearm": "forearm ends: ribbon channel into / out of the CF tube",
           "cf_fore": "CF forearm tube: the ribbon runs inside (Ø28 bore); end slots",
           "cover_wrist": "wrist covers: 3 mm relief over the DM-J4310 rear and the CSI bridge",
           "sh_bracket": "shoulder bracket inner wall: Ø8 hole for the pitch-encoder lead",
           "torso_shell": "torso shell: (see the arm trunk's torso run)"}


# W33c: the shoulder node's plug sites (roll-module frame = rollout at roll 0): each plug's front face on the node board (it lies
# on the band's shelf, roll.NODE_SHELF, top z −52.4; board 1.6 mm), axis −z (pushed down into the board's socket from above)
# W36a: y −60.5 → −55.5, so the XT30's socket (14.5 wide in y) clears the bay cover pod's chamfered top −Y edge by 1.5 mm
ELBOW_PLUGS = {"ELB": (-3.0, -55.5, -62.0), "EEN": (1.0, -55.5, -62.0)}   # W33c: plug front faces on the elbow node board (arm frame); ELB axis +X, EEN −X
# W37a (guide 11.7: the plugs' Ø20 finger columns ran 2.1–2.8 mm into the D20 housing top / can, top z −63 / −65.7, which the
# GIM6010 housing had at −74.7): on D20 the node board's two sockets sit higher, EEN + 5.5 mm, ELB + 4 mm and 1 mm toward +y
# (its 22 × 14.5 × 6.8 body otherwise met the pod's W36a chamfer, inner face z −54 at y −63, as the cover slid on: guide 16.2;
# its finger column stays 0.5 mm off the node fence, y ≥ −44)
if __import__("rnd.parts.arm", fromlist=["D20"]).D20:
    ELBOW_PLUGS = {"ELB": (-3.0, -54.5, -58.0), "EEN": (1.0, -55.5, -56.5)}
from .arm import WRP_PLUG          # W33c: the DM-J4310 plug's front face (forearm frame), axis −z, beside the wrist can's +X side
from .roll import YAW_DX as _YDX   # W42b (PIP_YAW_AFT=on): the node bay and the yaw cartridge move aft by this (0 off)
NODE_PLUGS = {"YAW": (-145.0 - _YDX, 52.0, -50.4), "SND": (-145.0 - _YDX, 78.0, -50.4), "YEN": (-145.0 - _YDX, 104.0, -50.4)}


# W37a: D20 waypoints (arm frame) of the arm ribbon over cassette plates A / B and of the elbow-node lead over the housing top
# (arm.HX holds their filleted centrelines, the channels cut in the bone and the neck tube)
TRK_A_D20 = [(0.0, 0.0, -20.0), (0.0, 3.0, -45.0), (0.0, 6.0, -66.0), (0.0, 24.0, -74.0), (0.0, 49.0, -88.0), (0.0, 49.0, -146.0)]
TRK_E_D20 = [(-1.0, -60.0, -63.0), (0.0, -46.0, -59.0), (0.0, -40.0, -59.5), (0.0, -30.0, -61.0), (0.0, -24.0, -61.1), (0.0, -12.0, -60.5),
             (0.0, 0.0, -58.0)]


def arm_routes(s):
    """One arm's harness (s = 'l' or 'r'). Frames: s.sh (torso side of pitch), s.pitch (pitch output = roll stator),
    s.rollout (roll output = yaw stator), s.yawout / s.arm (upper arm), s.fore, s.hand, s.grip."""
    S = s.upper()
    f = lambda k: f"{s}.{k}"
    R = []
    # torso run: hub tray → riser at the bracket's inboard side → over the bracket top → down outboard of its outer wall
    # into the pitch clock-spring ring's top window (shoulder-module frame: pitch axis = Y through the origin)
    R.append(_mk(f"{S}-TRK-T", ARM_RIBBON, [(f("sh"), p) for p in [_hub_sh("TRKT"), _hub_sh("TRKT", 780.0), _hub_sh_pt((44.0, 52.0, 788.0)),
                 _hub_sh_pt((52.0, 74.0, 812.0)), (0.0, -112.0, 70.0),
                 (0.0, -100.0, 94.0), (0.0, -28.0, 96.0), (0.0, -22.0, 74.0), (0.0, -22.0, 50.0)]], ribbon=True, group="arm trunk",
                 skip=(2.0, 2.0), fan=(15.0, 0.0), via={"spring_ring": "pitch clock-spring ring: ribbon window at the top (z 46, y −22, 11 × 4)"},
                 note="torso run of the arm ribbon, tied to the bracket top (2 printed tie bars)"))
    # pitch crossing (clock spring) → hub side window → Ø24 bore → torso half of the detach plug (pitch-output frame)
    R.append(_mk(f"{S}-TRK-P", ARM_RIBBON, [(f("sh"), (0.0, -22.0, 50.0)), (f("pitch"), (24.0, -23.0, 0.0)), (f("pitch"), (0.0, -23.0, 0.0)),
                 (f("pitch"), (0.0, -14.0, 0.0))], ribbon=True, group="arm trunk", cross={0: "spring:pitch"}, skip=(0.0, 1.0), fan=(0.0, 15.0),
                 via=ARM_VIA))
    # arm side of the plug → roll link neck → under the spring bar → roll ring (−y window)
    # (W33c: straight out of the plug along +Y; its half sat 9° tilted in the Ø24 bore)
    roll_in = [(0.0, 14.0, 0.0), (0.0, 20.0, 0.0), (25.0, 20.0, 3.0), (52.0, 20.0, 3.0), (64.0, 25.0, 2.0), (70.7, 30.0, 0.0)]
    R.append(_mk(f"{S}-TRK-R", ARM_RIBBON, [(f("pitch"), p) for p in roll_in], ribbon=True, group="arm trunk", skip=(1.0, 2.0), via=ARM_VIA,
                 fan=(15.0, 0.0)))
    # roll crossing → hub bore → down the +X clevis arm → yaw band → yaw ring (+X window) → yaw crossing → yaw-shaft bore
    yaw = [(f("pitch"), (70.7, 30.0, 0.0)), (f("rollout"), (66.0, 70.0, -23.0)), (f("rollout"), (58.0, 72.0, -32.0)),
           (f("rollout"), (56.0, 74.0, -56.0)), (f("rollout"), (52.0, 72.0, -74.0)), (f("rollout"), (45.0, 70.0, -82.0)),
           (f("yawout"), (22.0, 70.0, -82.0)), (f("yawout"), (0.0, 70.0, -82.0)), (f("yawout"), (0.0, 70.0, -119.3))]
    R.append(_mk(f"{S}-TRK-Y", ARM_RIBBON, yaw, ribbon=True, group="arm trunk", cross={0: "spring:roll", 5: "spring:yaw"},
                 skip=(0.0, 0.0), via=ARM_VIA))
    # upper arm: down the neck tube (elbow node inside it) → over the cartridge → +Y wall channel → elbow cassette
    up = [(0.0, 0.0, -20.0), (0.0, 4.0, -45.0), (0.0, 8.0, -70.0), (0.0, 30.0, -80.0), (0.0, 49.0, -94.0), (0.0, 49.0, -146.0)]
    from . import arm
    if arm.D20:                                    # W37a: under the D20 housing's top over cassette plates A and B (arm.HX["bone_ribbon"])
        up = list(TRK_A_D20)
    R.append(_mk(f"{S}-TRK-A", {**ARM_RIBBON, "sts3": 1, "sh4": 1}, [(f("arm"), p) for p in up], ribbon=True, group="arm trunk",
                 skip=(0.0, 1.0), via=ARM_VIA, note="below the elbow node the ribbon also carries 12 V + TTL (servos) and the I²C pair (tactile, ToF)"))
    # elbow crossing → forearm's elbow end → CF tube → wrist end (DM-J4310 drop, CSI bridge)
    from . import arm
    fore = [(f("arm"), (0.0, 49.0, -146.0)), (f("fore"), (0.0, 80.0, -30.0)), (f("fore"), (0.0, 97.5, -46.0)), (f("fore"), (0.0, 97.5, -236.0)),
            (f("fore"), (0.0, 96.0, -250.0)), (f("fore"), (0.0, 96.5, -262.0))]
    R.append(_mk(f"{S}-TRK-F", {**ARM_RIBBON, "sts3": 1, "sh4": 1}, fore, ribbon=True, group="arm trunk", cross={0: "spring:elbow"},
                 skip=(0.0, 1.0), via=ARM_VIA))
    # wrist: from the bridge (CSI FFC, 12 V/TTL, I²C) across wrist pitch into the palm, wrist-roll servo, across wrist roll
    from ..params import GRIPPER
    rackg = GRIPPER != "pivot"                    # W25b: with a rack gripper the camera is a USB board on the gripper (gripper_rack.CAMS): its lead replaces the CSI FFC in the roll trunk
    wr = [(f("fore"), (0.0, 96.5, -300.0)), (f("hand"), (6.0, 26.0, -28.0)), (f("hand"), (6.0, 22.0, -40.0)), (f("hand"), (6.0, 22.0, -74.0)),
          (f("hand"), (20.0, 8.0, -77.0))]
    if GRIPPER == "rack1":                        # W33a: the spring's inner end turns straight down the dog / spindle bore (1.5 mm off the axis, so
        from .gripper_rack import HARNESS_R1     # the R 12 turn into the plate groove clears the bore's exit chamfer), then the groove under the
        t = HARNESS_R1["trk"]                    # spindle face and the cap, the through-slot, and its end in the breakout bay
        wr += [(f("grip"), (1.5, 0.0, -77.0)), (f("grip"), (1.5, 0.0, -79.5)), (f("grip"), (1.5, 0.0, t["z"])), (f("grip"), (t["x_end"] + 2.0, 0.0, t["z"]))]
        wvia = {"wp_cassette_face": "wrist-pitch cassette face: ribbon window (hand.wp_cassette_face)"}
    else:
        wr += [(f("grip"), (8.0, 0.0, -80.0)), (f("grip"), (0.0, 0.0, -88.0)), (f("grip"), (0.0, 0.0, -106.0))]
        wvia = {"palm": "palm: wrist-roll cassette r 12–24 × 13 mm under the servo (not in the CAD)",
                "wr_spindle": "wrist-roll spindle: Ø8 wire bore (exists) + side window at its top",
                "wr_dog": "wrist-roll dog: Ø8 bore", "grip_base": "gripper base: Ø8 wire pass (exists)",
                "wr_cap": "wrist-roll cap: centre hole",
                "wp_cassette_face": "wrist-pitch cassette face: ribbon window (hand.wp_cassette_face)"}
    R.append(_mk(f"{S}-TRK-W", {"sts3": 1, "sh4": 1, "usb2f": 1, "26c": 1} if rackg else {"sts3": 1, "sh4": 1, "csi": 1}, wr, ribbon=True, group="arm trunk", cross={0: "spring:wrist", 4: "spring:wroll"},
                 skip=(0.0, 1.0), via=wvia))
    # motor and sensor pigtails
    from . import shoulder as _sh, cartridge_m as _cm
    d20p = _sh.MOT is _cm.MOTOR_8108               # W37a: the D20 pitch can's rear face is 10 mm further in (|y| 46.6, was 56.6)
    R.append(_mk(f"{S}-PIT", {"16s": 2, "26tp": 1}, [(f("sh"), p) for p in [(-70.0, -154.0 if d20p else -144.0, 0.0), _hub_sh("PIT", 750.0), _hub_sh("PIT")]],
                 group="pigtail", skip=(2.0, 2.0)))                              # W33b: off the can's inboard face straight down onto the board
    R.append(_mk(f"{S}-PEN", {"sh4": 1, "26c": 1}, [(f("sh"), p) for p in [(-8.0, -82.0, 14.0), (-8.0, -96.0, 22.0), (-10.0, -120.0, 30.0),
                 ] + ([(-16.0, -154.0, 14.0), _hub_sh_pt((30.0, 42.0, 760.0))] if d20p else [(-16.0, -150.0, 14.0), _hub_sh_pt((28.0, 50.0, 762.0))])
                 + [_hub_sh("PEN", 744.0), _hub_sh("PEN")]], group="pigtail", skip=(1.0, 0.0), via=ARM_VIA,
                 note="pitch encoder (AS5048A, SPI) → torso node: it is on the torso side of the detach plug"))
    # W33c: the roll motor's plug sits on the motor's outboard top in front of the link's bridge, plugged along +X once the motor
    # is in (roll.ROL_WAY); the shoulder ribbon's roll drop comes up through the bridge to the socket (L-TRK-RD, roll.ROL_DROP_WAY)
    from . import roll as _roll
    R.append(_mk(f"{S}-ROL", {"16e": 2, "26tp": 1}, [(f("pitch"), p) for p in _roll.ROL_WAY], group="pigtail", skip=(2.0, 0.0), via=ARM_VIA,
                 note="GIM8108-36: lead leaves the driver's rear rim radially, up through the link's rear-ring slot and forward over "
                      "the housing's outboard top into the roll drop's XT30 (W33c)"))
    R.append(_mk(f"{S}-TRK-RD", {"16e": 2, "26tp": 1}, [(f("pitch"), p) for p in _roll.ROL_DROP_WAY], group="arm trunk", skip=(4.0, 0.0), via=ARM_VIA,
                 note="shoulder ribbon's roll drop (24 V + CAN B1): from the ribbon's T in the link channel up through the bridge "
                                           "to its outboard face, then beside the pair into the socket's back (W33c)"))
    R.append(_mk(f"{S}-REN", {"26c": 1}, [(f("pitch"), p) for p in [(74.0, 72.0, 7.5), (78.0, 70.0, 20.0), (78.0, 50.0, 32.0), (78.0, 34.0, 10.0), (72.0, 30.0, 3.0)]], group="pigtail",
                 skip=(1.0, 0.0), via=ARM_VIA, note="roll encoder PWM (1 core; 3V3 from an LDO on the 24 V pair) joins the ribbon at the ring"))
    # W33c: the shoulder node sits in the yaw hood's rear bay (covers.HOOD_BAY, on the band's shelf roll.NODE_SHELF) and its three
    # plugs go into it from above (NODE_PLUGS): the yaw pigtail over the can's cap under the raised hood top, the yaw encoder lead
    # along the can's +Y side (through the hood front wall's foot notch), the node feed (the shoulder ribbon's B1 tap) through
    # the W26a node_lead / +Y-wall channels and on under the plate (roll.SND_WAY)
    yx, sx, ex = NODE_PLUGS["YAW"], NODE_PLUGS["SND"], NODE_PLUGS["YEN"]
    R.append(_mk(f"{S}-YAW", {"16e": 2, "26tp": 1}, [(f("rollout"), p) for p in [(-81.5 - _YDX, 70.0, 15.0), (-81.5 - _YDX, 70.0, 21.0), (-122.0 - _YDX, 66.0, 21.0),
                 (-136.0 - _YDX, yx[1] + 4.0, 19.0), (yx[0], yx[1], 4.0), yx]],
                 group="pigtail", skip=(3.0, 0.0), via=ARM_VIA,
                 note="yaw cartridge: lead out of the rear cap, over the cap under the hood top (raised 4.5 mm, W33c) back into the hood's "
                      "rear bay and down into the shoulder node's XT30 (24 V + CAN B1 through the node board)"))
    R.append(_mk(f"{S}-YEN", {"sh4": 1}, [(f("rollout"), p) for p in [(6.0, 103.0, -50.2), (6.0, 108.0, -49.8), (-20.0, 114.8, -49.8),
                 (-110.0 - _YDX, 114.8, -49.8), (-118.0 - _YDX, 111.6, -49.8), (-128.0 - _YDX, 111.4, -40.0), (-136.0 - _YDX, 110.0, -10.0), (ex[0], ex[1], -10.0), ex]],
                 group="pigtail", skip=(2.0, 0.0), flex=(2, 3, 4), via={**ARM_VIA, "cover_yaw": "yaw hood: 3 × 3.6 mm notch in the front wall's foot (covers.HOOD_NOTCH)"},
                 note="yaw AS5048A (top plate) → the shoulder node in the hood's rear bay, along the can's +Y side on the top plate (loose in the "
                      "3 mm gap between the can and the hood wall there, under the wall foot's fillet: no tie, the hood holds it; `flex` only drops "
                      "those ties); it turns in from under the fillet at z −49.8 before it rises (W33c: the hood comes down 8 mm behind its seat)"))
    import numpy as np
    from . import roll
    way = [tuple(p) for p in roll.SND_WAY] + [(-132.0 - _YDX, 94.0, -26.0), (-136.0 - _YDX, sx[1] + 10.0, -6.0), (sx[0], sx[1], -6.0), sx]
    R.append(_mk(f"{S}-SND", {"26tp": 1, "16e": 2}, [(f("rollout"), p) for p in way],
                 group="pigtail", skip=(8.0, 0.0), via={**ARM_VIA, "yaw_block": "yaw block: node-feed channel (roll.SND_WAY: node_lead → +Y wall under the plate → up inside the hood)"},
                 note="shoulder node feed: the shoulder ribbon's B1 tap (24 V + CAN B1; the node is the B1 end, 120 Ω, and carries the yaw "
                      "cartridge's XT30) from the clevis arm through the yaw block to the node in the hood's rear bay"))
    # W33c: the elbow node sits on the housing's top edge on the −Y side, under the bay cover's pod (covers.ELBOW_POD); its two
    # plugs go in along ±X from either side of the node board with the bay open (ELBOW_PLUGS), the node joins the arm ribbon in
    # the neck through the W26a elbow-lead channel under the housing top (L-TRK-E)
    ex, nx = ELBOW_PLUGS["ELB"], ELBOW_PLUGS["EEN"]
    elb = [(0.0, -66.0, -129.5), (0.0, -67.5, -125.0), (-22.0, -67.5, -104.0), (-25.0, -67.5, -92.0), (-33.0, -66.0, -83.0), (-40.0, -65.0, -74.0)]
    elb_flex = (1, 2, 3)
    een = [(0.0, -70.0, -189.0), (12.0, -67.5, -175.0), (12.0, -67.5, -110.0), (24.0, -67.5, -94.0), (30.0, -66.0, -84.0), (36.0, -65.0, -74.0)]
    if arm.D20:   # W37a: the D20 can's rear face is at y −75.4 (GIM6010 −65.4): both leads go up the 4 mm between it and the dome's end
        yb = -77.0  # wall (y −79.4) inside r 51 (the dome's bosses stand at r 56), then out past the can's top into the pod at |x| 40
        # ELB loose behind the can (flex: no tie ring there, Ø5.9 in a 4 mm gap); its one tie there is at the turn out of the gap,
        # leaning along the lead's +y run (guide 16.2: the dome slid over a tie ring 0.24 mm proud)
        elb_flex = (0, 1, 2, 3)
        elb = [(0.0, -76.0, -117.0), (-6.0, yb, -112.0), (-20.0, yb, -96.0), (-30.0, yb, -88.0), (-41.5, yb, -79.0), (-40.0, -66.0, -77.0)]
        een = [(0.0, -70.0, -189.0), (12.0, -67.5, -175.0), (12.0, yb, -171.0), (20.0, yb, -120.0), (30.0, yb, -88.0), (40.0, yb, -80.0), (40.0, -66.0, -77.0)]
    R.append(_mk(f"{S}-ELB", {"18e": 2, "26tp": 1}, [(f("arm"), p) for p in elb + [(-40.0, ex[1], ex[2] - 6.0), (-32.0, ex[1], ex[2]), ex]], group="pigtail", skip=(2.0, 0.0), via=ARM_VIA, ribbon=True, flex=elb_flex,
                 note="elbow cartridge: lead out of the rear cap, up the bay into the bay cover's pod and +X into the elbow node (W33c; loose in "
                      "the 4.8 mm between the can cap and the bay cover up the bay: `flex` only drops the two ties there)"))
    R.append(_mk(f"{S}-EEN", {"sh4": 1}, [(f("arm"), p) for p in een + [(een[-1][0], nx[1], nx[2] - 6.0), (28.0, nx[1], nx[2]), nx]], group="pigtail", skip=(6.0, 0.0), via=ARM_VIA,
                 note="elbow AS5048A: lead up the bay into the pod and −X into the elbow node (W33c)"))
    trke = [(-1.0, -58.0, -66.0), (0.0, -61.0, -80.4), (0.0, -44.0, -80.4), (0.0, -30.7, -80.0), (0.0, -13.6, -77.1), (0.0, 4.0, -74.0), (0.0, 7.0, -73.5)]
    if arm.D20:                                    # W37a: out through the node fence, over the housing top, into the neck tube (arm.HX["elb_lead"])
        trke = list(TRK_E_D20)
    R.append(_mk(f"{S}-TRK-E", {"16e": 2, "26tp": 1, "sts3": 1, "sh4": 1}, [(f("arm"), p) for p in trke], ribbon=True, group="arm trunk",
                 skip=(1.0, 2.0), via=ARM_VIA, note="elbow-node lead: the node (pod) ↔ the arm ribbon in the neck: 24 V + CAN B2 in, 12 V / TTL + I²C out "
                                                    "(W33c; in the W26a elbow-lead channel under the housing top)"))
    # W33c: the forearm ribbon's DM-J4310 drop (24 V + CAN B2, its bus end) leaves the ribbon at the CSI bridge's tap and runs
    # round the can's +X side under its socket (L-TRK-D, laid with the pigtail once the can is in, guide 12.5); the pigtail's
    # XT30 goes down into it from above (WRP_PLUG)
    R.append(_mk(f"{S}-TRK-D", {"16e": 2, "26tp": 1}, [(f("fore"), p) for p in arm.WRP_DROP_WAY], group="arm trunk", skip=(6.0, 0.0), via=ARM_VIA,
                 note="forearm ribbon's DM-J4310 drop: from the bridge tap round the can's +X side to the wrist-pitch plug's socket (W33c)"))
    R.append(_mk(f"{S}-WRP", {"16e": 2, "26tp": 1}, [(f("fore"), p) for p in arm.WRP_WAY],
                 group="pigtail", skip=(2.0, 0.0), via=ARM_VIA,
                 note="DM-J4310: end of CAN B2 (120 Ω in its plug); W33c: lead from the can's rear over to its +X side, its XT30 pushed down "
                      "into the forearm ribbon's tail socket beside the can (plugged at once, the forearm open; the wrist covers close over it)"))
    if GRIPPER == "rack1":                        # W33a: out of the sleeve's bus window through the palm's +Y wall (hand.WRR_SLOT), down its face,
        R.append(_mk(f"{S}-WRR", {"sts3": 1}, [(f("hand"), p) for p in [(30.0, 12.5, -44.5), (30.0, 23.0, -44.5), (24.0, 24.5, -67.5), (11.0, 25.5, -67.5),  # a service loop
                     (11.0, 46.0, -67.5), (-1.0, 46.0, -67.5), (-1.0, 27.5, -67.5)]],                                                     # out and back in (under the wrist cover's path)
                     group="pigtail", skip=(2.0, 2.0), note="plugs from +Y into the ribbon's TTL tail in front of the palm, below the wrist-pitch cassette"))
    else:
        R.append(_mk(f"{S}-WRR", {"sts3": 1}, [(f("hand"), p) for p in [(26.0, 0.0, -40.0), (14.0, 16.0, -38.0), (6.0, 24.0, -40.0)]],
                     group="pigtail", skip=(2.0, 0.0), via={"palm": "palm: lead path from the servo pocket", "wr_sleeve": "servo sleeve: lead exit"}))
    if GRIPPER == "rack1":
        R += _hand_routes_rack(S, f)
        return R
    R.append(_mk(f"{S}-GRP", {"sts3": 1}, [(f("grip"), p) for p in [(0.0, 0.0, -106.0), (-10.0, 6.0, -110.0), (-14.0, 10.0, -118.0)]],
                 group="pigtail", skip=(0.0, 3.0), via={"grip_base": "gripper base: lead path", "grip_servo": "servo lead exit"}))
    R.append(_mk(f"{S}-TOF", {"sh4": 1}, [(f("grip"), p) for p in [(0.0, 0.0, -106.0), (30.0, 18.0, -108.0), (46.0, 26.0, -116.0)]],
                 group="pigtail", skip=(0.0, 3.0), via={"grip_base": "gripper base: lead groove to the ToF", "palm_tof": "ToF board"}))
    R.append(_mk(f"{S}-TAC", {"sh4": 1}, [(f("grip"), p) for p in [(0.0, 0.0, -106.0), (24.0, -10.0, -110.0), (30.0, -12.0, -132.0),
                 (30.0, -12.0, -150.0)]], group="pigtail", skip=(0.0, 3.0),
                 via={"grip_base": "gripper base: lead groove", "finray": "fixed finger: lead channel to the tactile pad", "jaw_fixed": "fixed jaw: lead channel",
                      "pad_fixed": "tactile pad", "finger_hook": "finger hook: lead channel"},
                 note="fixed-jaw tactile pad; the moving-jaw pad's lead follows the moving jaw (Qwiic daisy chain)"))
    R.append(_mk(f"{S}-CAM", {"csi": 1}, [(f("grip"), p) for p in [(0.0, 0.0, -106.0), (30.0, 16.0, -107.0), (46.0, 14.0, -112.0), (50.0, 4.0, -115.0)]],
                 group="pigtail", skip=(0.0, 3.0), via={"grip_base": "gripper base: FFC slot", "wrist_cam": "camera FFC socket"}))
    return R


def _hand_routes_rack(S, f):
    """W33a (rnd/parts/gripper_rack.py HARNESS_R1, rack1 drawn fully open as in arm.assembly): one lane per lead, every plug
    where a Ø20 finger reaches it. The servo, ToF and tactile leads start at their part (plugged or soldered there on the
    bench) and plug DOWN into the hand ribbon's breakout bay behind the palm from above, each through a service loop; the
    camera lead is the ribbon's USB tail and plugs into the camera's back. (W25b's routes shared one lane from the wire pass
    (ToF, tactile, camera) and ran through the plate's uncut material.)"""
    from .gripper_rack import r1_geom, HARNESS_R1, LOOP, TAC_CH, camera_back
    g = r1_geom()
    H = HARNESS_R1
    F, zb = g["F"], g["zb"]
    zbay = zb - g["plate_thin"] + 1.2                    # bay floor (the lightening pocket's 1.2 mm floor)
    zs = zbay + 0.25                                     # socket faces on the bay floor
    gw, gd = H["groove"]
    zg = zb - gd + 1.2                                   # the ToF lead's centre in its lane groove (drawn r 0.8 by the guide)
    zt_ = zb + 1.0                                       # the tactile lead lying on the plate top
    L = g["zp"] - g["loop"] / 2                          # loop layer centre (z −109.4)
    xm = F - STROKE_R1 - LOOP["mov_in"]                  # the loop's moving end on the carriage (drawn fully open)
    xf, yf = LOOP["x_fix"], LOOP["y_fix"]
    out = []
    sx, sy = H["sock"]["GRP"]
    out.append(_mk(f"{S}-GRP", {"sts3": 1}, [(f("grip"), p) for p in [(xm, 0.0, -120.0), (xm, 0.0, L), (-108.0, 0.0, L), (-115.0, -3.0, L), (-120.0, -13.0, L),
                   (-115.0, -23.0, L), (-105.0, yf, L), (xf, yf, L), (xf, yf, -73.0), (sx, sy, -73.0), (sx, sy, zs)]],
                   group="pigtail", skip=(3.0, 2.0), via={"grip_servo": "servo lead exit"},
                   note="plugged into the servo on the bench; rolling loop lying flat in the 6 mm layer under the plate (fixed run y −26, moving run y 0, R 13, "
                        "±55 mm; drawn fully open), up through the riser slot behind the palm and a service loop down into the bay's STS socket"))
    (hx, hy) = H["tof"]["hole"]
    ty = H["tof"]
    sx, sy = H["sock"]["TOF"]
    out.append(_mk(f"{S}-TOF", {"sh4": 1}, [(f("grip"), p) for p in [(hx, hy, -116.8), (hx, hy, zg - 10.0), (hx, hy, zg), (hx, hy + 10.0, zg), (hx, ty["y"], zg), (sx, ty["y"], zg),
                   (sx, ty["y"], -78.0), (sx, sy, -78.0), (sx, sy, zs)]],
                   group="pigtail", skip=(2.0, 2.0), via={"palm_tof": "ToF board"},
                   note="its own Ø3.2 hole up through the end block, a plate-top groove to the +Y lane, a service loop down into the bay"))
    tx = H["tac"]
    sx, sy = H["sock"]["TAC"]
    yc = sum(TAC_CH) / 2
    out.append(_mk(f"{S}-TAC", {"sh4": 1}, [(f("grip"), p) for p in [(F + 5.4, yc, -158.0), (F + 5.4, yc, -153.5), (tx["x"], yc, -147.0), (tx["x"], yc, zt_ - 10.0),
                   (tx["x"], yc, zt_), (tx["x"], yc + 10.0, zt_), (tx["x"], tx["y"], zt_), (sx, tx["y"], zt_), (sx, tx["y"], -78.0), (sx, sy, -78.0), (sx, sy, zs)]],
                   group="pigtail", skip=(6.0, 2.0), via={"pad_fixed": "tactile pad", "finray_fixed": "tactile pad"},
                   note="static: the pad is on the fixed finger (a′); up the finger's back channel beside the hook screws and through the end block, along "
                        "the plate's +Y edge outboard of the ToF lane, a service loop into the bay"))
    back, n = camera_back("rack1")                        # its USB header on the camera's back face (outward normal n)
    back, v = np.array(back, float), -np.array(n, float)
    cy, xu = H["cam"]["y"], H["cam"]["x_up"]
    zc = zb + 1.26 + 0.15                                # the camera lead (r 1.26) on the plate top
    pts = [(H["trk"]["x_end"] - 1.0, -4.0, zbay + 1.5), (-40.5, -14.5, zc), (-33.0, cy, zc), (xu, cy, zc), (xu, cy - 10.8, -52.0),
           tuple(back - v * 40.0), tuple(back - v * 0.3)]
    out.append(_mk(f"{S}-CAM", {"usb2": 1}, [(f("grip"), tuple(float(x) for x in p)) for p in pts],
                   group="pigtail", skip=(3.0, 2.0), via={"wrist_cam": "camera USB header"},
                   note="the hand ribbon's USB tail (it leaves the breakout bay), along the plate's open −Y lane, up and over the camera into its back"))
    return out


STROKE_R1, FINGER_T = 110.0, 10.0


def all_routes():
    return base_routes() + torso_routes() + head_routes() + arm_routes("l") + arm_routes("r")


def _joint_of(frame):
    """The joint a fractional frame follows ('lift~0.5' → 'lift'), else None."""
    return frame.split("~")[0] if "~" in frame else None


def _moves(label, part_frame, joint):
    """Is a route sample (label) in relative motion with a part (frame) when `joint` turns? A loop segment between two
    frames moves against parts in neither end frame (a run taped to the duct does not move against the duct); a
    fractional frame moves only with its own joint."""
    if label.startswith("x:"):
        kind, a, b = label[2:].split("|")
        if kind.split(":")[-1] not in (joint.split(".")[-1], joint, "?") and kind.startswith("loop"):
            return downstream(a, joint) != downstream(part_frame, joint) or downstream(b, joint) != downstream(part_frame, joint)
        return part_frame not in (a, b)
    if "~" in label:
        return _joint_of(label) == joint and part_frame != label
    return downstream(label, joint) != downstream(part_frame, joint)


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
            if joint == "lift" and pf.startswith(("l.", "r.")) and not pf.endswith(".sh"):
                continue                                            # arm links keep the guide pose (they meet the base at 0.35)
            sel = np.array([_moves(l, pf, joint) for l in labs])
        else:
            sel = np.ones(len(idx), bool)
        a, b = R.aabb[n]
        sel &= ((P >= a - rt.r - 6) & (P <= b + rt.r + 6)).all(1)
        if not sel.any():
            continue
        J = np.nonzero(sel)[0]
        clr = -R.sdist(n, P[J]) - rt.r
        k = int(np.argmin(clr))
        lim = MOVE_MIN if joint else -EMBED
        if clr[k] < lim:
            kind = next((v for p, v in rt.via.items() if p in n), "fail")
            out[n] = (round(float(clr[k]), 2), int(idx[J[k]]), kind)
    return out, C, radii, lab


# ------------------------------------------------------------------------------------------------------------ the checks
SWEEP_STEP = {"lift": 0.05, "pan": 15.0, "tilt": 5.0, "pitch": 20.0, "roll": 15.0, "yaw": 25.0, "elbow": 15.0, "wrist": 20.0, "wroll": 30.0}
OWNER = [  # part-name fragment → the file whose owner adds the feature
    (("sh_",), "rnd/parts/shoulder.py"), (("roll_link", "roll_spring", "ferrule", "yaw_", "roll_gim", "roll_outflange", "roll_arm"), "rnd/parts/roll.py"),
    (("cover", "belly", "liner", "spine_pod", "collar", "back_plate", "mast_cap", "belt_duct", "lift_cover"), "rnd/parts/covers.py"),
    (("hand_",), "rnd/parts/hand.py"), (("arm_",), "rnd/parts/arm.py"),
    (("torso_shell", "carriage", "yoke", "head_", "e_tray", "pan_sleeve", "tilt_"), "rnd/parts/upper.py"),
    (("deck", "skirt", "plug", "coupling", "lidar", "bumper", "torque_hanger", "base_electronics", "power_", "logic_board"), "rnd/parts/base.py")]


def owner_of(part):
    n = part[2:] if part[:2] in ("l_", "r_") else part
    for keys, f in OWNER:
        if any(k in n for k in keys):
            return f
    return "?"


def _links_collide(R, frame, part):
    """Do the parts riding `frame` (the link a lead lies on) themselves penetrate `part` at the current state? Then a
    lead clash there is the robot's own pose collision (a joint sweep with the others at the guide pose), not the harness's."""
    if frame.startswith("x:") or "~" in frame:
        return False
    a, b = R.aabb[part]
    for m in R.names:
        if R.frame[m] != frame:
            continue
        lo, hi = R.aabb[m]
        if (lo > b).any() or (hi < a).any():
            continue
        V = R.local[m].vertices
        V = V[:: max(1, len(V) // 1500)]
        W = (R.F[frame] @ np.c_[V, np.ones(len(V))].T).T[:, :3]
        inb = ((W >= a - 1) & (W <= b + 1)).all(1)
        if inb.any() and R.sdist(part, W[inb]).max() > 0.5:
            return True
        # W25b: the other way round too (the moving part's vertices inside a part on the lead's link): the 194 mm rack1
        # hand meets the base deck / skirt at l.yaw −150° and l.pitch +40° (others at the guide pose) — robot poses that
        # the twin's convex-hull model (rnd/parts/collision.py hand hulls) also forbids, as W24c's yaw −125° hand × mast.
        Vp = R.local[part].vertices
        Vp = Vp[:: max(1, len(Vp) // 1500)]
        Wp = (R.F[R.frame[part]] @ np.c_[Vp, np.ones(len(Vp))].T).T[:, :3]
        inp = ((Wp >= lo - 1) & (Wp <= hi + 1)).all(1)
        if inp.any() and R.sdist(m, Wp[inp]).max() > 0.5:
            return True
    # W26a (merged rack1 + W24b base: L-GRP × rim / skirt0 at l.pitch +40°, × coupling at l.yaw −125°, where only the lead
    # penetrates): judge the pose the way the planner does, with the twin's convex-hull model (rnd/parts/collision.py
    # builds one hull per link from the CAD): the link is the convex hull of every part riding the lead's frame; if the part
    # reaches more than 0.5 mm into that hull, the planner's collision model already forbids the pose (the lead lies inside
    # the hull), so it is a robot pose, not a harness clash. The same rule for every route and joint.
    if _hull_hits(R, frame, part):
        return True
    return False


_HULLS = {}


def _hull_hits(R, frame, part, depth=0.5):
    import trimesh
    if frame not in _HULLS:
        V = [R.local[m].vertices for m in R.names if R.frame[m] == frame]
        _HULLS[frame] = trimesh.convex.convex_hull(np.vstack(V)) if V else None
    H = _HULLS[frame]
    if H is None:
        return False
    Fi = np.linalg.inv(R.F[frame])
    Vp = R.local[part].vertices
    Vp = Vp[:: max(1, len(Vp) // 3000)]
    Q = (Fi @ R.F[R.frame[part]] @ np.c_[Vp, np.ones(len(Vp))].T).T[:, :3]
    lo, hi = H.bounds
    sel = ((Q >= lo - 1) & (Q <= hi + 1)).all(1)
    if not sel.any():
        return False
    return float(trimesh.proximity.signed_distance(H, Q[sel]).max()) > depth


def sweep(R, routes, log=print, quick=False):
    """Every joint over its range: {joint: {(route, part): (min clearance, at value, kind)}} for pairs under MOVE_MIN,
    plus the loops' bend radius and length over the range."""
    rng = joint_ranges()
    res, loops = {}, {}
    for J, (lo, hi) in rng.items():
        key = J.split(".")[-1]
        step = SWEEP_STEP[key] * (2 if quick else 1)
        vals = list(np.arange(lo, hi, step)) + [hi]
        side = J[0] if "." in J else None
        if J == "lift":                                            # the torso against the static structure (arm links excluded:
            cand = [rt for rt in routes if any(f in ("world", "lift", "lift~0.5") or f.endswith(".sh") for f, _ in rt.pts)]   # their guide pose meets the base at 0.35)
        elif side:                                                 # an arm joint: that arm's routes and the torso / base ones
            cand = [rt for rt in routes if not all(f.startswith(("l.", "r.")) and f[0] != side for f, _ in rt.pts)]
        elif J in ("pan", "tilt"):                                 # the head: routes with a point above the mast cap's floor
            cand = [rt for rt in routes if any(f.startswith(("pan", "tilt")) or (f == "world" and p[2] > 1150) for f, p in rt.pts)]
        else:
            cand = routes
        worst = {}
        t0 = time.time()
        for v in vals:
            st = {J: float(v)}
            for rt in cand:
                out, C, radii, lab = check_route(R, rt, st, joint=J)
                for n, (c, i, kind) in out.items():
                    if kind == "fail" and _links_collide(R, lab[i], n):
                        kind = "pose"                              # the link carrying the lead hits that part itself at this angle
                    k = (rt.id, n)
                    if k not in worst or c < worst[k][0]:
                        worst[k] = (c, round(float(v), 3), kind)
                if any(l.startswith("x:loop") or "~" in l for l in lab):
                    L = length(C)
                    rc = rt.corners(radii, R.F)
                    m = min((r / max(need, 1e-6) for _, r, need in rc if need > 0), default=9.9)
                    d = loops.setdefault(rt.id, dict(L_min=L, L_max=L, bend_ratio_min=m, at=None))
                    d["L_min"], d["L_max"] = min(d["L_min"], L), max(d["L_max"], L)
                    if m < d["bend_ratio_min"]:
                        d["bend_ratio_min"], d["at"] = m, f"{J} {float(v):.2f}"
        res[J] = worst
        log(f"  {J:9s} {lo:7.2f} … {hi:7.2f} in {len(vals):2d} steps: {sum(1 for c in worst.values() if c[2] == 'fail' and c[0] < MOVE_HARD)} hard, "
            f"{sum(1 for c in worst.values() if c[2] == 'fail')} under {MOVE_MIN:.0f} mm ({time.time() - t0:.0f} s)")
    R.pose()
    return res, loops


SPRINGS = {  # joint: (static frame, axis origin, axis, r_in, r_out, cavity centre along the axis) — the cassettes as drawn here
    "pitch": ("sh", (0.0, 0.0, 0.0), (0, 1, 0), 25.5, 45.0, -28.0),     # v5: cavity y −34.3 … −21.5 in the drawn ring (was −22, on its floor)
    "roll": ("pitch", (0.0, 70.0, 0.0), (1, 0, 0), 25.0, 35.0, 71.6),     # v5: r_in 22 → 23 (the drawn spiral touched the spring hub); W33c: → 25: the
                                                                         # guide moves the hub in along the pitch frame's x, 15–70° off its own axis at the guide poses (10.1: 0.95 mm): drawn
                                                                         # partly wound (r_out 35, 0.9 mm further from the hub's disc)
    "yaw": ("rollout", (0.0, 70.0, 0.0), (0, 0, 1), 22.5, 42.5, -82.5),
    "elbow": ("arm", (0.0, 0.0, -200.7), (0, 1, 0), 35.0, 52.0, 66.5),   # v5: W26a cassette cavity y 58.1 … 74.9 (arm.ESPRING)
    "wrist": ("fore", (0.0, 0.0, -280.0), (0, 1, 0), 32.7, 50.0, 61.5),  # v5: W26a cassette behind the rim, r 32.7 … 50, y 49.5 … 73.5 (arm.WRIST_CASS)
    "wroll": ("hand", (0.0, 0.0, 0.0), (0, 0, 1), 12.0, 24.0, -77.0)}


def spiral_mesh(F, joint, side, t=2.3, turns=3.0):
    """Clock-spring ribbon drawn as a spiral at mid-fill in its cassette (visual; capacity: rnd/harness.py)."""
    return tube_mesh(spiral_points(F, joint, side, turns), t / 2, sides=6)


def spiral_points(F, joint, side, turns=3.0):
    """The spiral's centreline in robot coordinates (mm): the build guide sweeps it as a harness piece (v5)."""
    fr, o, ax, ri, ro, c = SPRINGS[joint]
    ax = np.asarray(ax, float)
    u = np.array([1.0, 0, 0]) if abs(ax[0]) < 0.9 else np.array([0, 0, 1.0])
    u = u - ax * (u @ ax)
    u /= np.linalg.norm(u)
    v = np.cross(ax, u)
    base = np.asarray(o, float) + ax * (c - np.asarray(o, float) @ ax)
    th = np.linspace(0, 2 * math.pi * turns, int(120 * turns))
    r = ri + 1.5 + (ro - ri - 3.0) * th / th[-1]
    P = base + np.outer(r * np.cos(th), u) + np.outer(r * np.sin(th), v)
    return (F[f"{side}.{fr}"] @ np.c_[P, np.ones(len(P))].T).T[:, :3]


def run(quick=False, log=print):
    from .. import harness as H
    t0 = time.time()
    R = Robot(log)
    routes = all_routes()
    log(f"{len(routes)} routes, robot {len(R.names)} parts loaded in {time.time() - t0:.0f} s")
    rows, feats = {}, []
    R.pose()
    for rt in routes:
        out, C, radii, lab = check_route(R, rt)
        rc = rt.corners(radii, R.F)
        bend_bad = [(i, r, need) for i, r, need in rc if r < need - 0.05]
        rows[rt.id] = dict(group=rt.group, wires=rt.cable, length_mm=round(length(C), 1), r_env=rt.r, bend_static=rt.bend_s,
                           bend_flex=rt.bend_f, bend_fan=rt.bend_fan, corners_min=min(((r, need) for _, r, need in rc if need > 0),
                                                                                      key=lambda x: x[0] / x[1], default=None),
                           bend_fail=bend_bad, fails=[(n, c) for n, (c, i, k) in out.items() if k == "fail"],
                           crossings=sorted({l[2:] for l in lab if l.startswith("x:")}), note=rt.note)
        for n, (c, i, k) in out.items():
            if k != "fail":
                Fl = R.F[R.frame[n]]
                loc = (np.linalg.inv(Fl) @ np.r_[C[i], 1])[:3]
                feats.append(dict(route=rt.id, part=n, owner=owner_of(n), feature=k, depth=round(-c, 1),
                                  at_world=[round(float(x), 1) for x in C[i]], at_part_frame=[round(float(x), 1) for x in loc], frame=R.frame[n]))
    n_fail = sum(bool(r["fails"]) for r in rows.values())
    r15 = [0, 0]                                                   # R15 read as 10 × OD on every bend (fixed runs too)
    for rt in routes:
        _, rr = fillet_path(rt.polyline(R.F), rt.bend_f * 1.5, rt.full)
        for i, r, need in rt.corners(rr, R.F):
            if need > 0:
                r15[1] += 1
                r15[0] += int(r < rt.bend_f - 0.05)
    n_bend = sum(bool(r["bend_fail"]) for r in rows.values())
    log(f"static: {n_fail} routes through a solid part (not a declared feature), {n_bend} below their bend radius, "
        f"{len(feats)} feature crossings ({len({(f['part'][2:] if f['part'][:2] in ('l_', 'r_') else f['part'], f['feature']) for f in feats})} distinct)")
    sw, loops = sweep(R, routes, log, quick)
    sweep_rows = []
    for J, d in sw.items():
        for (rid, n), (c, v, kind) in d.items():
            sweep_rows.append(dict(joint=J, route=rid, part=n, clearance=c, at=v, kind="hard" if (kind == "fail" and c < MOVE_HARD) else
                                   "under 2 mm" if kind == "fail" else "robot pose (the link itself meets that part)" if kind == "pose" else "feature: " + kind))
    hard = [r for r in sweep_rows if r["kind"] == "hard"]
    soft = [r for r in sweep_rows if r["kind"] == "under 2 mm"]
    log(f"sweep: {len(hard)} pairs under {MOVE_HARD:.0f} mm, {len(soft)} between {MOVE_HARD:.0f} and {MOVE_MIN:.0f} mm, "
        f"{sum(1 for r in sweep_rows if r['kind'].startswith('feature'))} at planned features, {sum(1 for r in sweep_rows if r['kind'].startswith('robot'))} where the link itself meets the part (robot pose, not harness); loops: "
        + ", ".join(f"{k} bend ×{v['bend_ratio_min']:.2f} L {v['L_min']:.0f}–{v['L_max']:.0f}" for k, v in loops.items()))
    out = dict(meta=dict(cad="rnd/parts/robot.py build(covers=True), lift 0.75, poses " + json.dumps(POSES), step_mm=STEP, embed_mm=EMBED,
                         move_min=MOVE_MIN, move_hard=MOVE_HARD, generated_by="python -m rnd.parts.harness_cad"),
               summary=dict(routes=len(routes), static_fail=n_fail, bend_fail=n_bend, features=len(feats), sweep_hard=len(hard), sweep_soft=len(soft),
                            corners=r15[1], corners_under_10xOD_everywhere=r15[0]),
               routes=rows, features=feats, sweep=sweep_rows, loops=loops)
    (DOCS / "harness_cad.json").write_text(json.dumps(out, indent=1, default=float))
    export(R, routes)
    log(f"done in {time.time() - t0:.0f} s → docs/rnd/harness_cad.json, rnd/out/web/harness/")
    return out


def export(R, routes):
    """STL per route (tube), per connector body, the tie bands and the clock-spring spirals; plus the guide JSON."""
    import trimesh
    from .. import harness as H
    OUT.mkdir(parents=True, exist_ok=True)
    R.pose()
    guide = H.guide_export(R, routes, sys.modules[__name__])
    for rt in routes:
        C, lab, radii = rt.centreline(R.F)
        keep = np.array([not l.startswith("x:spring") for l in lab])
        tube_mesh(C[keep] if keep.sum() > 1 else C, max(rt.r - (0.5 if rt.r > 1 else 0), 0.4)).export(OUT / f"{rt.id}.stl")
    for item in guide["connectors"]:
        box_mesh(item["pos"], item["axis"], item["dims"]).export(OUT / f"conn_{item['id']}.stl")
    tie_meshes = []
    for t in guide["ties"]:
        m = trimesh.creation.annulus(r_min=t["r"], r_max=t["r"] + 1.2, height=2.5)
        T = trimesh.geometry.align_vectors([0, 0, 1], t["axis"])
        T[:3, 3] = t["pos"]
        tie_meshes.append(m.apply_transform(T))
    if tie_meshes:
        trimesh.util.concatenate(tie_meshes).export(OUT / "ties.stl")
    sp = [spiral_mesh(R.F, j, s) for j in SPRINGS for s in ("l", "r")]
    trimesh.util.concatenate(sp).export(OUT / "clock_springs.stl")
    (DOCS / "harness_guide.json").write_text(json.dumps(guide, indent=1, default=float))


def main(argv):
    if "--route" in argv:
        rid = argv[argv.index("--route") + 1]
        R = Robot()
        for rt in all_routes():
            if rid in rt.id:
                out, C, radii, lab = check_route(R, rt)
                print(rt.id, round(length(C)), rt.corners(radii, R.F), out)
        return 0
    res = run(quick="--quick" in argv)
    s = res["summary"]
    return int(s["static_fail"] > 0 or s["bend_fail"] > 0 or s["sweep_hard"] > 0)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
