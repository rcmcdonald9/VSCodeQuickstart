"""MuJoCo pole-tool trials on the (a′) gripper of rnd/hand_sim (imported read-only).

    python -m rnd.tool_sim.sim --n 50            # every case; resumable JSON-lines log in rnd/out/tool_sim/log.jsonl
    python -m rnd.tool_sim.sim --n 5 --only vacuum

Question: is the grip the limit for pole tools, or the wrist and the posture? Each tool is held by two (a′) hands on its
pole (the arm is hand_sim's compliant 6-DoF stand-in, ≈ 3 N/mm, here capped at 80 N and 7 N·m = the DM-J4310 peak, so
the moment the posture needs is measured instead of clipped at 3 N·m) and stroked along the floor against a drag on the
head that opposes its motion. Hold modes:
- friction: the plain (a′) grip, pole seated in the root V-groove, fixed finger touching (best case of hand_sim's grasp);
- rigid: the same plus a weld between each hand and the pole (a perfect grip: the upper bound for any adapter);
- adapter: the concept of docs/rnd/pole_adapter.md (flats W, ridges in the root V-groove, ears either side of the
  fingers), docked with a small residual error; the grip is still the jaw's 25–30 N.
Postures: side = fingers horizontal, across the stroke plane (hand_sim's vacuum posture, φ = 0); under = the hand turned
90° about the pole, fingers in the stroke plane pointing up at the pole from below it (φ = 90°).
Docking: the parked tool is fixed; the hand approaches from 90 mm out with ± 8 mm / ± 8° (yaw) / ± 4° (tilt) error, descends onto the
housing stop with the fixed finger 10 mm off, closes, relaxes its targets; seated = within 2 mm and 3° of the docked pose.
Wrist moments are the constraint forces (contacts + weld) the tool puts on each hand, about the wrist-pitch-axis origin,
in the hand frame: y = wrist pitch (DM-J4310 3 N·m rated / 7 peak), z = wrist roll, x = bearing tilt.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np

os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco  # noqa: E402
from scipy.spatial.transform import Rotation  # noqa: E402

from rnd.hand_sim.grippers import GRIPPERS, _f, hand_mount, _prism  # noqa: E402  (read-only reuse)
from rnd.hand_sim.trials import _mj  # noqa: E402

from .concept import W_BLOCK  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
OUTD = ROOT / "rnd" / "out" / "tool_sim"
GK = "parallel_fixed1"
DT = 0.001
MM = 1e-3
V_MID = -136.0

TOOLS = dict(
    vacuum=dict(theta=60, head=((0.12, 0.05, 0.022), 0.6),
                segs=[("capsule", 0.03, 0.70, 0.016, 0.25), ("cylinder", 0.70, 0.86, 0.045, 1.4), ("capsule", 0.87, 0.99, 0.018, 0.25)],
                hands=((0.38, 0.016), (0.93, 0.018)), drag=25.0, strokes=[(0, 0.15), (0, -0.15)], lift=0.05),
    mop=dict(theta=55, head=((0.20, 0.06, 0.012), 0.5), segs=[("capsule", 0.02, 1.30, 0.012, 0.4)],
             hands=((0.70, 0.012), (1.15, 0.012)), drag=35.0, strokes=[(0, 0.12), (0, -0.12), (0, 0.12), (0, -0.12)], lift=0.0),
    mop_lateral=dict(theta=55, head=((0.20, 0.06, 0.012), 0.5), segs=[("capsule", 0.02, 1.30, 0.012, 0.4)],
                     hands=((0.70, 0.012), (1.15, 0.012)), drag=35.0, strokes=[(1, 0.10), (1, -0.10), (1, 0.10), (1, -0.10)], lift=0.0),
    broom=dict(theta=50, head=((0.15, 0.035, 0.03), 0.35), segs=[("capsule", 0.02, 1.30, 0.012, 0.25)],
               hands=((0.70, 0.012), (1.15, 0.012)), drag=15.0, strokes=[(1, 0.15), (1, -0.15), (0, 0.15), (0, -0.15)], lift=0.0),
)
HEAD_X = 0.45
MODES = ("friction", "rigid", "adapter")
POSTURES = dict(side=0.0, under=90.0)
T_STROKE, T_GAP, T0 = 1.0, 0.25, 1.0


def frames(theta_deg):
    th = math.radians(theta_deg)
    u = np.array([-math.cos(th), 0, math.sin(th)])
    n = np.array([math.sin(th), 0, math.cos(th)])
    return u, n


def tool_point(t, s):
    (hx, hy, hz), _ = t["head"]
    u, _ = frames(t["theta"])
    return np.array([HEAD_X, 0, 2 * hz]) + s * u


def hand_R(t, phi_deg, psi_deg=0.0):
    """Hand rotation for a grasp across the pole: hand y = −u (along the pole), hand z = from the pole to the wrist."""
    u, n = frames(t["theta"])
    ph = math.radians(phi_deg)
    w = math.cos(ph) * np.array([0, 1.0, 0]) - math.sin(ph) * n
    y = -u
    x = np.cross(y, w)
    R = np.column_stack([x, y, w])
    if psi_deg:
        R = R @ Rotation.from_euler("x", psi_deg, degrees=True).as_matrix()
    return R


def tcp_local(mode, r):
    """Hand-frame point (mm) where the pole axis sits: friction/rigid = seated in the fixed finger's root V
    (4 mm deep, 16° flanks: centre at x = −4.5 + 1.04 r, + 0.5 mm clearance); adapter = mid-block."""
    if mode == "adapter":
        return np.array([W_BLOCK / 2 - 0.5, 0.0, V_MID])
    return np.array([-4.5 + 1.04 * r * 1000 + 0.5, 0.0, V_MID])


def adapter_geoms(name, R, p_h, mat_mu=0.5, slot=24.0):
    """The adapter concept as geoms in world coordinates (it is built on the tool body at the origin), from the hand
    frame at the docked pose (R, p_h): block between the flats, a ridge on each flat into the root V-groove, two ears
    with 30° lead-ins either side of the fingers."""
    W = W_BLOCK
    q = Rotation.from_matrix(R).as_quat()
    quat = _f(q[3], q[0], q[1], q[2])
    pos = _f(*p_h)
    cls = f'friction="{mat_mu} 0.01 0.0005" condim="4" rgba=".95 .6 .1 1" mass="0.004"'
    assets, geoms = "", ""

    def prism_xz(nm, xz, y0, y1):
        nonlocal assets, geoms
        assets += _prism(nm, xz, y0, y1)
        geoms += f'<geom type="mesh" mesh="{nm}" pos="{pos}" quat="{quat}" {cls}/>'

    def prism_yz(nm, yz, x0, x1):                       # extruded along x
        nonlocal assets, geoms
        v = []
        for x in (x0, x1):
            for y, z in yz:
                v += [x * MM, y * MM, z * MM]
        assets += f'<mesh name="{nm}" vertex="{_f(*v)}"/>'
        geoms += f'<geom type="mesh" mesh="{nm}" pos="{pos}" quat="{quat}" {cls}/>'
    prism_xz(f"{name}_blk", [(-0.5, -158), (W - 0.5, -158), (W - 0.5, -113), (-0.5, -113)], -12, 12)
    prism_xz(f"{name}_rf", [(-0.5, -124), (-0.5, -148), (-4.0, -136)], -10, 10)           # ridge, fixed side
    prism_xz(f"{name}_rm", [(W - 0.5, -124), (W + 3.0, -136), (W - 0.5, -148)], -10, 10)  # ridge, moving side
    a = slot / 2
    for sgn, tag in ((1, "p"), (-1, "n")):
        yz = [(a, -158), (a + 5, -158), (35, -113), (30, -113), (a, -140)]       # 18 mm straight slot, then a flare to ± 30
        yz = [(sgn * y, z) for y, z in yz]
        if sgn < 0:
            yz = yz[::-1]
        # the ears flank the FIXED finger only (its stand-off + x error included) and stop at the moving flat: the axial
        # lock rides on the rigid finger, and the moving finger (70 mm away, so ± 10 mm in y at ± 8° yaw) only clamps
        prism_yz(f"{name}_ear{tag}", yz, -32.5, W - 0.5)
    return assets, geoms


def tool_xml(t, adapters=(), fixed=False):
    (hx, hy, hz), hm = t["head"]
    P = lambda s: tool_point(t, s)
    g = f'<geom name="head" type="box" size="{_f(hx, hy, hz)}" pos="{_f(HEAD_X, 0, hz)}" mass="{hm}" friction="0.35 0.005 0.0001" rgba=".4 .4 .45 1"/>'
    for kind, s0, s1, r, m in t["segs"]:
        g += (f'<geom type="{kind}" fromto="{_f(*P(s0))} {_f(*P(s1))}" size="{r}" mass="{m}" friction="0.6 0.01 0.0005" condim="4" '
              f'rgba=".7 .2 .6 1"/>')
    assets = ""
    for a, gg in adapters:
        assets += a
        g += gg
    free = "" if fixed else '<freejoint name="obj"/>'
    return f'<body name="obj" pos="0 0 0">{free}{g}</body>', assets


def build(t, hands, adapters=(), welds=(), fixed=False):
    """hands: [(prefix, pose6)]; returns the model XML. The scene floor is z = 0. fixed: the tool is a static body."""
    gr = GRIPPERS[GK]
    wb, act, eq, assets = "", "", "", ""
    for p, _ in hands:
        w, a, e, s = hand_mount(p, gr, pos=(0, 0, 0), mu=0.6, f_lin=80.0, t_rot=7.0)
        wb, act, eq, assets = wb + w, act + a, eq + e, assets + s
    tb, ta = tool_xml(t, adapters, fixed)
    eqx = ("" if fixed else '<weld name="park" body1="obj" active="true"/>') + "".join(
        f'<weld name="{p}weld" body1="{p}hand" body2="obj" active="false"/>' for p in welds) + eq
    return (f'<mujoco model="tool"><compiler angle="degree" autolimits="true"/>'
            f'<option timestep="{DT}" integrator="implicitfast" cone="elliptic" impratio="10" jacobian="dense"><flag multiccd="enable"/></option>'
            f'<size memory="96M"/><default>{gr.defaults(0.6)}</default><asset>{assets}{ta}</asset>'
            f'<worldbody><light pos="0 -0.5 1.5" dir="0 0.3 -1"/>'
            f'<geom name="floor" type="box" size="2 2 0.02" pos="0 0 -0.02" friction="0.35 0.005 0.0001" rgba=".55 .45 .35 1"/>{tb}{wb}</worldbody>'
            f'<actuator>{act}</actuator>' + (f'<equality>{eqx}</equality>' if eqx else "") + '</mujoco>')


AX = ("x", "y", "z", "yaw", "pitch", "roll")
EQ = int(mujoco.mjtConstraint.mjCNSTR_EQUALITY)
CONTACT = {int(mujoco.mjtConstraint.mjCNSTR_CONTACT_ELLIPTIC), int(mujoco.mjtConstraint.mjCNSTR_CONTACT_PYRAMIDAL),
           int(mujoco.mjtConstraint.mjCNSTR_CONTACT_FRICTIONLESS)}


def pose6(R, p):
    return np.concatenate([p, Rotation.from_matrix(R).as_euler("ZYX")])


class Hands:
    """Bookkeeping for the hands in a model: joint/actuator ids, subtree bodies, moment extraction."""

    def __init__(self, m, prefixes):
        self.m = m
        self.p = prefixes
        jid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
        aid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, n)
        self.qadr = {p: [m.jnt_qposadr[jid(f"{p}{a}")] for a in AX] for p in prefixes}
        self.dof = {p: [m.jnt_dofadr[jid(f"{p}{a}")] for a in AX] for p in prefixes}
        self.jrot = {p: [jid(f"{p}{a}") for a in AX[3:]] for p in prefixes}
        self.act = {p: [aid(f"{p}a_{a}") for a in AX] for p in prefixes}
        self.grip = {p: aid(f"{p}grip") for p in prefixes}
        self.slide = {p: m.jnt_qposadr[jid(f"{p}slide_a")] for p in prefixes}
        self.hb = {p: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f"{p}hand") for p in prefixes}
        self.sub = {p: {b for b in range(m.nbody) if self._under(b, self.hb[p])} for p in prefixes}
        self.ob = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "obj")
        self.weld = {p: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_EQUALITY, f"{p}weld") for p in prefixes}

    def _under(self, b, root):
        while b > 0:
            if b == root:
                return True
            b = self.m.body_parentid[b]
        return False

    def moments(self, d):
        """Moment (hand frame, N·m) the tool's constraints put on each hand, about the hand origin."""
        m = self.m
        if d.nefc == 0:
            return {p: np.zeros(3) for p in self.p}
        J = d.efc_J.reshape(d.nefc, m.nv)
        out = {}
        for p in self.p:
            rows = []
            for i in range(d.nefc):
                ty, idx = int(d.efc_type[i]), int(d.efc_id[i])
                if ty == EQ:
                    if idx == self.weld[p] and idx >= 0:
                        rows.append(i)
                elif ty in CONTACT:
                    c = d.contact[idx]
                    b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
                    if (b1 in self.sub[p] and b2 == self.ob) or (b2 in self.sub[p] and b1 == self.ob):
                        rows.append(i)
            if not rows:
                out[p] = np.zeros(3)
                continue
            q = J[rows][:, self.dof[p][3:]].T @ d.efc_force[rows]
            A = np.array([d.xaxis[j] for j in self.jrot[p]])          # rows = hinge axes (world)
            Mw = np.linalg.solve(A, q)
            out[p] = d.xmat[self.hb[p]].reshape(3, 3).T @ Mw
        return out


def set_weld(m, d, eqid, b1, b2):
    R1 = d.xmat[b1].reshape(3, 3)
    m.eq_data[eqid, 3:6] = R1.T @ (d.xpos[b2] - d.xpos[b1])
    qc, rq = np.zeros(4), np.zeros(4)
    mujoco.mju_negQuat(qc, d.xquat[b1])
    mujoco.mju_mulQuat(rq, qc, d.xquat[b2])
    m.eq_data[eqid, 6:10] = rq
    m.eq_data[eqid, 0:3] = 0


# ---------------------------------------------------------------- hold trials
def hold_trial(tk, mode, posture, seed=-1, record=None):
    t = TOOLS[tk]
    r_ = np.random.default_rng(7000 + seed) if seed >= 0 else None
    big = mode != "adapter"
    hands, adapters, grasp = [], [], {}
    for k, (s, r) in enumerate(t["hands"]):
        p = "h_" if k == 0 else "g_"
        ds = (r_.uniform(-1, 1) * (0.008 if big else 0.001)) if r_ is not None else 0.0
        dphi = (r_.uniform(-1, 1) * (8.0 if big else 2.0)) if r_ is not None else 0.0
        R = hand_R(t, POSTURES[posture] + dphi)
        c = tool_point(t, s + ds)
        tl = tcp_local(mode, r) * MM
        ph = c - R @ tl
        hands.append((p, pose6(R, ph)))
        grasp[p] = (s + ds, c)
        if mode == "adapter":                            # the adapter sits where the person clipped it (nominal)
            Rn = hand_R(t, POSTURES[posture])
            cn = tool_point(t, s)
            adapters.append(adapter_geoms(f"ad{k}", Rn, cn - Rn @ tl))
    welds = [p for p, _ in hands] if mode == "rigid" else []
    xml = build(t, hands, adapters, welds)
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    H = Hands(m, [p for p, _ in hands])
    tgt = {p: q.copy() for p, q in hands}
    w_open = {}
    for p, q in hands:
        for k, a in enumerate(H.qadr[p]):
            d.qpos[a] = q[k]
        r = t["hands"][0 if p == "h_" else 1][1]
        w_open[p] = (W_BLOCK + 2.0) * MM if mode == "adapter" else (tcp_local(mode, r)[0] + r * 1000 + 3.0) * MM
        d.qpos[H.slide[p]] = w_open[p]
    mujoco.mj_forward(m, d)
    park = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_EQUALITY, "park")
    gr = GRIPPERS[GK]
    (hx, hy, hz), _ = t["head"]
    head_local = np.array([HEAD_X, 0, 0.0])
    # stroke schedule
    segs, t_ = [], T0
    for ax_, dist in t["strokes"]:
        segs.append((t_, t_ + T_STROKE, ax_, dist))
        t_ += T_STROKE + T_GAP
    t_lift0 = t_
    T_end = t_ + (1.6 if t["lift"] else 0.2)

    def disp(tt):
        v = np.zeros(3)
        for a0, a1, ax_, dist in segs:
            v[ax_] += dist * _mj((tt - a0) / (a1 - a0))
        if t["lift"]:
            v[2] += t["lift"] * _mj((tt - t_lift0) / 0.6) - t["lift"] * _mj((tt - t_lift0 - 0.9) / 0.6)
        return v
    ob = H.ob

    def in_hand(p):
        s, _ = grasp[p]
        w = d.xpos[ob] + d.xmat[ob].reshape(3, 3) @ tool_point(t, s)
        return d.xmat[H.hb[p]].reshape(3, 3).T @ (w - d.xpos[H.hb[p]])

    h0 = rot0 = None
    slip = {p: 0.0 for p in tgt}
    rot = {p: 0.0 for p in tgt}
    Ms = {p: [] for p in tgt}
    frames_ = []
    for i in range(int(T_end / DT)):
        tt = i * DT
        if mode == "rigid" and abs(tt - 0.55) < DT / 2:
            for p in tgt:
                set_weld(m, d, H.weld[p], H.hb[p], ob)
                d.eq_active[H.weld[p]] = 1
        if tt >= 0.6:
            d.eq_active[park] = 0
        dv = disp(tt)
        d.xfrc_applied[ob] = 0
        if T0 <= tt <= segs[-1][1] + 0.1:
            hp = d.xpos[ob] + d.xmat[ob].reshape(3, 3) @ head_local
            vel = np.zeros(6)
            mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, ob, vel, 0)
            vh = vel[3:] + np.cross(vel[:3], hp - d.xpos[ob])
            vh[2] = 0
            F = -t["drag"] * vh / math.sqrt(vh @ vh + 0.02 ** 2)
            com = d.xipos[ob]
            d.xfrc_applied[ob, :3] = F
            d.xfrc_applied[ob, 3:] = np.cross(hp - com, F)
        for p in tgt:
            q = tgt[p].copy()
            q[:3] += dv
            for k, a in enumerate(H.act[p]):
                d.ctrl[a] = q[k]
            d.ctrl[H.grip[p]] = gr.cmd_close() if tt > 0.05 else w_open[p]
        mujoco.mj_step(m, d)
        if record is not None and i % 40 == 0:
            frames_.append(record(m, d))
        if abs(tt - 0.9) < DT / 2:
            h0 = {p: in_hand(p) for p in tgt}
            rot0 = {p: d.xmat[H.hb[p]].reshape(3, 3).T @ d.xmat[ob].reshape(3, 3) for p in tgt}
        if tt > 0.9:
            for p in tgt:
                slip[p] = max(slip[p], float(np.linalg.norm(in_hand(p) - h0[p])))
                Rr = d.xmat[H.hb[p]].reshape(3, 3).T @ d.xmat[ob].reshape(3, 3)
                rot[p] = max(rot[p], math.degrees(Rotation.from_matrix(rot0[p].T @ Rr).magnitude()))
            if i % 10 == 0 and T0 <= tt <= T_end:
                M = H.moments(d)
                for p in tgt:
                    Ms[p].append(np.abs(M[p]))
    res = dict(tool=tk, mode=mode, posture=posture, seed=seed,
               ok=bool(max(slip.values()) < 0.010 and max(rot.values()) < 5.0),
               slip_mm=round(1000 * max(slip.values()), 1), rot_deg=round(max(rot.values()), 2),
               dropped=bool(max(slip.values()) > 0.05))
    for k, nm in ((1, "pitch"), (2, "roll"), (0, "tilt")):
        arr = {p: np.array([v[k] for v in Ms[p]]) for p in tgt}
        res[f"{nm}_p50"] = round(max(float(np.median(a)) for a in arr.values()), 2)
        res[f"{nm}_p90"] = round(max(float(np.percentile(a, 90)) for a in arr.values()), 2)
        res[f"{nm}_max"] = round(max(float(a.max()) for a in arr.values()), 2)
    return (res, frames_) if record is not None else res


# ---------------------------------------------------------------- docking trials
DOCK_NOISE = dict(brief=dict(xy=8.0, z=4.0, yaw=8.0, tilt=4.0),       # the brief's ± 8 mm / ± 8° (tilt ESTIMATE)
                  tag=dict(xy=8.0, z=4.0, yaw=3.0, tilt=2.0))          # orientation from the AprilTag (ESTIMATE ± 2–3°)


def dock_trial(seed=-1, noise="brief", slot=24.0, record=None, compliant=True):
    """The parked tool (broom pole Ø24, fixed) with the adapter; one hand docks from 90 mm out along its approach.
    Seated: the jaw closed on the flats within 2 mm in x and z, inside the slot's play + 1 mm in y, and within 3°."""
    t = TOOLS["broom"]
    s, r = t["hands"][1]
    Rn = hand_R(t, POSTURES["side"])
    cn = tool_point(t, s)
    tl = tcp_local("adapter", r) * MM
    pn = cn - Rn @ tl
    N = DOCK_NOISE[noise]
    if seed >= 0:
        g_ = np.random.default_rng(9000 + seed)
        e = g_.uniform(-1, 1, 6) * np.array([N["xy"], N["xy"], N["z"], N["tilt"], N["tilt"], N["yaw"]])
    else:
        e = np.zeros(6)
    Re = Rn @ Rotation.from_euler("xyz", e[3:], degrees=True).as_matrix()
    off = Rn @ (e[:3] * MM)
    stand = Re @ np.array([-0.010, 0, 0])                   # fixed finger 10 mm off on the way in
    up = Re @ np.array([0, 0, 0.090])                      # the 70 mm fingers clear the 45 mm ears before they enter
    p_goal = pn + off
    p_start = p_goal + stand + up
    hands = [("h_", pose6(Re, p_start))]
    xml = build(t, hands, [adapter_geoms("ad", Rn, pn, slot=slot)], fixed=True)      # parked in a rigid wall clip
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    H = Hands(m, ["h_"])
    for k, a in enumerate(H.qadr["h_"]):
        d.qpos[a] = hands[0][1][k]
    d.qpos[H.slide["h_"]] = 0.099
    mujoco.mj_forward(m, d)
    gr = GRIPPERS[GK]
    press = Re @ np.array([0, 0, -0.003])
    T = 3.2
    tgt = pose6(Re, p_start)
    relax_q = None
    fr = []
    for i in range(int(T / DT)):
        tt = i * DT
        if tt < 1.0:                                         # descend onto the housing stop (+3 mm press, compliant)
            a = _mj((tt - 0.2) / 0.8)
            q = pose6(Re, p_start + a * (p_goal + stand + press - p_start))
            gc = 0.099
        elif tt < 2.0:
            gc = 0.099 + min(1.0, (tt - 1.0) / 0.6) * (gr.cmd_close() - 0.099)
            if compliant:                                    # compliant mode: targets follow the hand, plus a 3 mm press
                cur = np.array([d.qpos[a_] for a_ in H.qadr["h_"]])
                Rc = d.xmat[H.hb["h_"]].reshape(3, 3)
                q = cur.copy()
                q[:3] += Rc @ np.array([0, 0, -0.003])
            else:                                            # stiff arm: blend x back to the planner's estimate
                a = _mj((tt - 1.0) / 0.6)
                q = pose6(Re, p_goal + stand * (1 - a) + press)
        else:                                                # relax: targets follow the hand (impedance → zero spring force)
            if relax_q is None:
                relax_q = np.array([d.qpos[a_] for a_ in H.qadr["h_"]])
            q = relax_q
            gc = gr.cmd_close()
        for k, a_ in enumerate(H.act["h_"]):
            d.ctrl[a_] = q[k]
        d.ctrl[H.grip["h_"]] = gc
        mujoco.mj_step(m, d)
        if record is not None and i % 40 == 0:
            fr.append(record(m, d))
    Rh = d.xmat[H.hb["h_"]].reshape(3, 3)
    dp = Rn.T @ (d.xpos[H.hb["h_"]] + Rh @ tl - cn) * 1000          # the TCP (mid-block) error, in the docked frame
    ang = math.degrees(Rotation.from_matrix(Rn.T @ Rh).magnitude())
    play = (slot - 22.0) / 2
    jaw = d.qpos[H.slide["h_"]] * 1000 - (W_BLOCK - 1.0)               # 0 = the moving finger on the moving flat
    ok = bool(abs(dp[0]) < 2.0 and abs(dp[2]) < 2.0 and abs(dp[1]) < play + 1.0 and ang < 3.0 and abs(jaw) < 1.5)
    res = dict(seed=seed, noise_kind=noise, slot=slot, compliant=compliant, ok=ok, err_mm=[round(float(v), 2) for v in dp],
               ang_deg=round(ang, 2), jaw_mm=round(float(jaw), 2), noise=[round(float(v), 2) for v in e])
    return (res, fr) if record is not None else res


# ---------------------------------------------------------------- reference: hand_sim's own vacuum case, re-run
def ref_vacuum(seed):
    from rnd.hand_sim.trials import vacuum_trial
    r = vacuum_trial(GK, seed)
    r.update(tool="vacuum_ref", mode="hand_sim", posture="side")
    return r


def _job(args):
    kind, key, seeds = args
    if kind == "hold":
        tk, mode, post = key.split("|")
        return kind, key, [hold_trial(tk, mode, post, s) for s in seeds]
    if kind == "dock":
        nz, slot, comp = key.split("|")
        return kind, key, [dock_trial(s, nz, float(slot), compliant=comp == "compliant") for s in seeds]
    return kind, key, [ref_vacuum(s) for s in seeds]


DOCK_CASES = ("brief|24|compliant", "tag|24|compliant", "brief|30|compliant", "tag|30|compliant", "tag|30|stiff")


def jobs_for(n, only=None):
    seeds = [-1] + list(range(n))
    chunks = [seeds[i::2] for i in range(2)]
    js = []
    for tk in TOOLS:
        if only and tk not in only:
            continue
        for mode in MODES:
            for post in POSTURES:
                js += [("hold", f"{tk}|{mode}|{post}", c) for c in chunks]
    if not only or "dock" in only:
        js += [("dock", k, c) for k in DOCK_CASES for c in chunks]
    if not only or "ref" in only:
        js += [("ref", "vacuum", c) for c in chunks]
    return js


def run(n=50, only=None, procs=3, log=OUTD / "log.jsonl"):
    OUTD.mkdir(parents=True, exist_ok=True)
    done = {}
    if Path(log).exists():
        for line in Path(log).read_text().splitlines():
            r = json.loads(line)
            done[r["job"]] = r
    js = [j for j in jobs_for(n, only) if f"{j[0]}|{j[1]}|{j[2][0]}|{len(j[2])}" not in done]
    t0 = time.time()
    with Pool(procs) as pool:
        for kind, key, out in pool.imap_unordered(_job, js):
            jid = f"{kind}|{key}|{min(r['seed'] for r in out)}|{len(out)}"
            done[jid] = dict(job=jid, kind=kind, key=key, out=out)
            with open(log, "a") as f:
                f.write(json.dumps(done[jid]) + "\n")
            print(f"{kind:4s} {key:28s} {sum(r['ok'] for r in out)}/{len(out)}  ({time.time() - t0:.0f} s)", flush=True)
    return summarise(done)


def summarise(done):
    cells = {}
    for r in done.values():
        cells.setdefault(f"{r['kind']}|{r['key']}", []).extend(r["out"])
    S = {}
    for k, rs in cells.items():
        noisy = [r for r in rs if r["seed"] >= 0]
        nom = next((r for r in rs if r["seed"] == -1), None)
        e = dict(n=len(noisy), rate=round(sum(r["ok"] for r in noisy) / max(1, len(noisy)), 2), nominal=nom)
        if k.startswith("hold"):        # 'secure': not lost, the play bounded (< 10 mm, < 10°); 'rate' is hand_sim's strict 10 mm / 5°
            e["rate_secure"] = round(sum(r["slip_mm"] < 10 and r["rot_deg"] < 10 for r in noisy) / max(1, len(noisy)), 2)
        if k.startswith("hold") or k.startswith("ref"):
            for f in ("slip_mm", "rot_deg", "pitch_p50", "pitch_p90", "pitch_max", "roll_p90", "tilt_p90", "m_pitch", "slip", "rot"):
                v = [r[f] for r in noisy if f in r]
                if v:
                    e[f + "_med"] = round(float(np.median(v)), 2)
                    e[f + "_p90"] = round(float(np.percentile(v, 90)), 2)
            e["dropped"] = sum(r.get("dropped", False) for r in noisy)
        if k.startswith("dock"):
            e["fails"] = [dict(noise=r["noise"], err=r["err_mm"], ang=r["ang_deg"]) for r in noisy if not r["ok"]][:12]
        S[k] = e
    return S


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=50)
    ap.add_argument("--only", default="")
    ap.add_argument("--procs", type=int, default=3)
    a = ap.parse_args()
    S = run(a.n, [x for x in a.only.split(",") if x] or None, a.procs)
    for k, v in sorted(S.items()):
        print(k, {kk: vv for kk, vv in v.items() if kk not in ("nominal", "fails")})
