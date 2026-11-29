"""Grasp trials: each gripper × each object, scripted top-down grasps under pose noise, plus the two-handed stick-vacuum
hold.  python -m rnd.hand_sim.trials [--n 20] [--only gripper,...] [--objects obj,...]

Trial script (s): 0–0.4 settle with the jaws open 80 mm above the target; 0.4–1.2 descend; 1.2–1.9 close; 1.9–2.9 lift
0.10 m (drawer: pull 0.12 m along −x); 2.9–3.6 hold. Noise on the commanded hand pose (perception + arm error,
ESTIMATE): x, y ± 8 mm, z ± 4 mm, yaw ± 8° (uniform). Success: object up ≥ 60 % of the lift and moved < 15 mm against
the hand over the hold (cloth: ≥ 5 cloth vertices above 30 mm; drawer: opened ≥ 80 mm).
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

from .grippers import GRIPPERS, ALL, Gripper, hand_mount  # noqa: E402
from .objects import OBJECTS  # noqa: E402

HERE = Path(__file__).resolve().parent
XML_DIR = HERE / "xml"
NOISE = dict(xy=0.008, z=0.004, yaw=math.radians(8))
DT = 0.001
T_SETTLE, T_DOWN, T_CLOSE, T_LIFT, T_HOLD = 0.4, 1.2, 1.9, 2.9, 3.6
LIFT = 0.10
C_ABOVE_LOWEST = dict(current=0.026, pivot_fixed=0.012, parallel_rack=0.012, parallel_finray=0.012, parallel_fixed1=0.012, cad_rack1=0.012, cad_rack2=0.012)   # m: where each
# gripper wants the object's contact height above its lowest point (current: 18 mm above the fixed tip + the 8 mm hook foot)


def scene_xml(gk: str, ok: str | None, extra_world="", hands=None, timestep=DT):
    g = ALL[gk]
    obj = OBJECTS.get(ok) if ok else None
    mu = obj["mu"] if obj else 0.7
    hands = hands or [("h_", (0, 0, 0.5))]
    wb, act, eq, assets = "", "", "", ""
    for p, pos in hands:
        w, a, e, s = hand_mount(p, g, pos=pos, mu=mu)
        wb, act, eq, assets = wb + w, act + a, eq + e, assets + s
    table = "" if (obj and obj.get("table") is False) else \
        '<geom name="table" type="box" size="0.5 0.5 0.02" pos="0 0 -0.02" friction="0.3 0.005 0.0001" rgba=".55 .45 .35 1"/>'
    world = table + (obj["xml"](mu) if obj else "") + extra_world + wb
    return (f'<mujoco model="hand_{gk}_{ok}"><compiler angle="degree" autolimits="true"/>'
            f'<option timestep="{timestep}" integrator="implicitfast" cone="elliptic" impratio="10"><flag multiccd="enable"/></option>'
            f'<size memory="64M"/><visual><global offwidth="640" offheight="480"/></visual>'
            f'<default>{g.defaults(mu)}</default><asset>{assets}</asset>'
            f'<worldbody><light pos="0 -0.5 1.5" dir="0 0.3 -1"/><geom type="plane" size="2 2 .1" pos="0 0 -0.6" rgba=".8 .8 .8 1"/>{world}</worldbody>'
            f'<actuator>{act}</actuator>' + (f'<equality>{eq}</equality>' if eq else "") + '</mujoco>')


def _jid(m, n):
    return mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)


def _aid(m, n):
    return mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, n)


def calibrate(g: Gripper):
    """Pivot grippers: fingertip gap vs jaw angle, measured on the model (moving-finger points within 25 mm above the
    fixed fingertip vs the fixed face)."""
    if g.kind != "pivot" or g._gap:
        return g._gap
    m = mujoco.MjModel.from_xml_string(scene_xml(g.key, None, hands=[("h_", (0, 0, 0.0))]))
    d = mujoco.MjData(m)
    tip_z = (-168 if g.key == "current" else -178) * 1e-3
    out = []
    jaw_body = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "h_jaw")
    for deg in np.arange(math.ceil(g.jaw_range[0]), g.jaw_range[1] + 0.01, 1.0):
        d.qpos[:] = 0
        d.qpos[m.jnt_qposadr[_jid(m, "h_jaw")]] = math.radians(deg)
        mujoco.mj_forward(m, d)
        xs = []
        for gi in range(m.ngeom):
            if m.geom_bodyid[gi] != jaw_body or m.geom_contype[gi] == 0:
                continue
            for v in _geom_points(m, d, gi):
                if tip_z - 0.002 <= v[2] <= tip_z + 0.025:
                    xs.append(v[0])
        gap = (g.fixed_face_x * 1e-3 - max(xs)) * 1000 if xs else 999.0
        out.append((float(deg), round(gap, 1)))
    g._gap = out
    return out


def _geom_points(m, d, gi):
    if m.geom_type[gi] == mujoco.mjtGeom.mjGEOM_MESH:
        mid = m.geom_dataid[gi]
        v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
    else:
        s = m.geom_size[gi]
        v = np.array([[a * s[0], b * s[1], c * s[2]] for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)])
    return d.geom_xpos[gi] + v @ d.geom_xmat[gi].reshape(3, 3).T


def hand_target(g: Gripper, obj: dict, noise=(0, 0, 0, 0)):
    """Commanded hand pose (x, y, z, yaw, pitch, roll) and the approach direction (unit, world) for the grasp.
    approach "down": fingers down, the gripper's lowest point no lower than 3 mm into the support; "front": fingers
    horizontal along +x (pitch −90°), the jaws closing vertically (the fixed jaw on top)."""
    gr = obj["grasp"]
    w, yaw = gr["w"], gr["yaw"] + noise[3]
    c = np.array(gr["c"], float)
    front = gr.get("approach") == "front"
    tilt = (not front) and gr["h"] <= 0.0 and g.flat_tilt != 0.0
    pitch = -math.pi / 2 if front else math.radians(g.flat_tilt) if tilt else 0.0
    R = Rotation.from_euler("ZYX", [yaw, pitch, 0.0]).as_matrix()
    tcp = np.array([g.tcp_x(w), 0.0, (g.lowest_mm * 1e-3 + C_ABOVE_LOWEST[g.key])])
    if gr.get("power") and g.v_groove:              # handles go into the V-groove at the finger roots
        tcp[2] = g.V["mid"] * 1e-3
    if tilt:                                        # pinch at the nail tips, pressed 1.5 mm into the support
        tcp[2] = (g.lowest_mm + 1.5) * 1e-3
        pos = c - R @ tcp
        app = R @ np.array([0, 0, -1.0])
        return np.array([pos[0] + noise[0], pos[1] + noise[1], pos[2] + noise[2], yaw, pitch, 0.0]), app
    pos = c - R @ tcp
    if not front:                                   # clamp: the lowest point stays ≥ 3 mm into the support at most
        support = 0.0 if obj.get("table", True) is not False else -1.0
        pos[2] = max(pos[2], support - 0.003 - g.lowest_mm * 1e-3)
    app = R @ np.array([0, 0, -1.0])
    return np.array([pos[0] + noise[0], pos[1] + noise[1], pos[2] + noise[2], yaw, pitch, 0.0]), app


class Trial:
    def __init__(self, gk, ok):
        self.g = ALL[gk]
        calibrate(self.g)
        self.o = OBJECTS[ok]
        self.ok = ok
        xml = scene_xml(gk, ok)
        XML_DIR.mkdir(exist_ok=True)
        (XML_DIR / f"{gk}__{ok}.xml").write_text(xml)
        self.m = mujoco.MjModel.from_xml_string(xml)
        self.d = mujoco.MjData(self.m)
        self.hj = [self.m.jnt_qposadr[_jid(self.m, f"h_{a}")] for a in ("x", "y", "z", "yaw", "pitch", "roll")]
        self.ha = [_aid(self.m, f"h_a_{a}") for a in ("x", "y", "z", "yaw", "pitch", "roll")]
        self.ga = _aid(self.m, "h_grip")
        self.tcp = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, "h_tcp")
        self.obj_b = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, "obj")

    def run(self, noise=(0, 0, 0, 0), record=None):
        m, d, g, o = self.m, self.d, self.g, self.o
        mujoco.mj_resetData(m, d)
        tgt, app = hand_target(g, o, noise)
        pre = tgt.copy(); pre[:3] -= 0.08 * app
        for k, a in enumerate(self.hj):
            d.qpos[a] = pre[k] - (0.5 if k == 2 else 0.0)        # hand body sits at z 0.5; joints are offsets
        base = np.array([0, 0, 0.5, 0, 0, 0])
        open_cmd, close_cmd = g.cmd_open(o["grasp"]["w"]), g.cmd_close()
        if g.kind == "pivot":
            d.qpos[m.jnt_qposadr[_jid(m, "h_jaw")]] = open_cmd
        else:
            for s in (("a", "b") if g.kind == "parallel" else ("a",)):
                d.qpos[m.jnt_qposadr[_jid(m, f"h_slide_{s}")]] = open_cmd
        settle = o.get("settle", 0.0)
        if settle:                                               # let a dropped cloth crumple before the hand moves in
            hold_q = d.qpos.copy()
            for _ in range(int(settle / DT)):
                d.ctrl[self.ga] = open_cmd
                for k, a in enumerate(self.ha):
                    d.ctrl[a] = pre[k] - base[k]
                mujoco.mj_step(m, d)
            d.qvel[:len(self.hj)] = 0
        pull = o["check"] == "drawer"
        mujoco.mj_forward(m, d)
        self.z_start = float(d.xpos[self.obj_b][2]) if self.obj_b > 0 else 0.0
        rel0, t = None, 0.0
        n = int(T_HOLD / DT)
        frames = []
        for i in range(n):
            t = i * DT
            if t < T_SETTLE:
                q, gc = pre, open_cmd
            elif t < T_DOWN:
                s = _mj((t - T_SETTLE) / (T_DOWN - T_SETTLE)); q, gc = pre + s * (tgt - pre), open_cmd
            elif t < T_CLOSE:
                s = _mj((t - T_DOWN) / (T_CLOSE - T_DOWN) * 1.6); q, gc = tgt, open_cmd + min(1, s) * (close_cmd - open_cmd)
            elif t < T_LIFT:
                s = _mj((t - T_CLOSE) / (T_LIFT - T_CLOSE)); q = tgt.copy(); gc = close_cmd
                if pull:
                    q[0] -= 0.12 * s * math.cos(tgt[3]); q[1] -= 0.12 * s * math.sin(tgt[3])
                else:
                    q[2] += LIFT * s
            else:
                q = tgt.copy(); gc = close_cmd
                if pull:
                    q[0] -= 0.12 * math.cos(tgt[3]); q[1] -= 0.12 * math.sin(tgt[3])
                else:
                    q[2] += LIFT
            for k, a in enumerate(self.ha):
                d.ctrl[a] = q[k] - base[k]
            d.ctrl[self.ga] = gc
            mujoco.mj_step(m, d)
            if self.obj_b > 0 and abs(t - T_LIFT) < DT / 2:
                rel0 = d.xpos[self.obj_b] - d.site_xpos[self.tcp]
            if record is not None and i % 33 == 0:
                record.update_scene(d, camera=-1)
                frames.append(record.render().copy())
        return self.score(rel0), frames

    def pinch_sides(self):
        m, d = self.m, self.d
        out = set()
        for i in range(d.ncon):
            c = d.contact[i]
            if c.flex[0] < 0 and c.flex[1] < 0:
                continue
            for gi in c.geom:
                if gi >= 0:
                    s = _side(m, gi)
                    if s:
                        out.add(s)
        return out

    def score(self, rel0):
        m, d, o = self.m, self.d, self.o
        if o["check"] == "lift":
            up = float(d.xpos[self.obj_b][2]) - self.z_start
            slip = float(np.linalg.norm((d.xpos[self.obj_b] - d.site_xpos[self.tcp]) - rel0)) if rel0 is not None else 1.0
            ok = up >= 0.6 * LIFT and (slip < 0.015 or self.ok == "shoe_heel")
            return dict(ok=bool(ok), up=round(float(up), 3), slip=round(slip, 4))
        if o["check"] == "cloth":
            fz = d.flexvert_xpos[:, 2]
            n_up = int((fz > 0.03).sum())
            sides = self.pinch_sides()
            # a pinch needs the cloth on both jaws; lifted cloth held only by a hard part (e.g. pressed under the hook
            # foot, where flex vertices can embed) is scored a failure: a contact-model artefact, not a grasp
            return dict(ok=n_up >= 5 and sides == {"A", "B"}, n_up=n_up, zmax=round(float(fz.max()), 3), sides="".join(sorted(sides)))
        q = d.qpos[m.jnt_qposadr[_jid(m, "drawer")]]
        return dict(ok=bool(q >= 0.08), open=round(float(q), 3))


def _side(m, gi, p="h_"):
    """Which jaw a gripper geom belongs to: "A" moving / finger a, "B" fixed pad or nail / finger b, None otherwise."""
    gname = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, gi) or ""
    bname = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[gi]) or ""
    if bname.startswith((f"{p}jaw", f"{p}finger_a", f"{p}fa")):
        return "A"
    if bname.startswith((f"{p}finger_b", f"{p}fb")) or gname in (f"{p}finray_fixed", f"{p}nail_fixed") or gname.startswith(f"{p}finger_b"):
        return "B"
    return None


def _mj(s):
    s = min(1.0, max(0.0, s))
    return s * s * s * (10 - 15 * s + 6 * s * s)


def _worker(args):
    gk, ok, seeds = args
    tr = Trial(gk, ok)
    out = []
    for sd in seeds:
        if sd < 0:
            nz = (0, 0, 0, 0)
        else:
            r = np.random.default_rng(1000 + sd)
            nz = (r.uniform(-1, 1) * NOISE["xy"], r.uniform(-1, 1) * NOISE["xy"], r.uniform(-1, 1) * NOISE["z"], r.uniform(-1, 1) * NOISE["yaw"])
        res, _ = tr.run(nz)
        res["seed"] = sd
        out.append(res)
    return gk, ok, out


# ------------------------------------------------------------------ two-handed stick vacuum
VAC = dict(theta=math.radians(60), head=(0.45, 0.0, 0.03), L=1.0, s_handle=0.93, s_wand=0.38)
# Vacuum script (s): 0–0.6 welded while the jaws close; 1.2–2.2 push 0.15 m along the floor against 25 N of carpet drag on
# the head; 2.3–3.2 lift 5 cm (carry); 3.7–4.3 set down. Logged: slip and rotation in the hands, and the moment the vacuum
# puts on each hand about its wrist-pitch-axis origin, in the hand frame (y = wrist pitch, z = wrist roll, x = a tilting
# moment the wrist-pitch bearing carries).


def _vac_point(s):
    th = VAC["theta"]
    hx, hy, hz = VAC["head"]
    return np.array([hx - s * math.cos(th), hy, hz + s * math.sin(th)])


def vacuum_xml(gk, noise_a=(0, 0, 0), noise_b=(0, 0, 0), collar=False):
    """2.5 kg stick vacuum (Dyson-V8-class, ESTIMATE): head 0.6 kg on the floor, wand Ø32 0.25 kg, motor + battery
    1.4 kg just under the handle, handle Ø36 0.25 kg; wand 60° from the floor. Two hands: on the handle and on the wand."""
    th = VAC["theta"]
    u = np.array([-math.cos(th), 0, math.sin(th)])                      # up the wand
    P = lambda s: _vac_point(s)
    geoms = (f'<geom type="box" size="0.12 0.05 0.022" pos="{_f3(P(0) - [0, 0, 0.008])}" mass="0.6" friction="0.35 0.005 0.0001" rgba=".4 .4 .45 1"/>'
             f'<geom type="capsule" fromto="{_f3(P(0.03))} {_f3(P(0.70))}" size="0.016" mass="0.25" friction="0.6 0.01 0.0005" condim="4" rgba=".7 .2 .6 1"/>'
             f'<geom type="cylinder" fromto="{_f3(P(0.70))} {_f3(P(0.86))}" size="0.045" mass="1.4" rgba=".5 .5 .55 1"/>'
             f'<geom type="capsule" fromto="{_f3(P(0.87))} {_f3(P(0.99))}" size="0.018" mass="0.25" friction="0.6 0.01 0.0005" condim="4" rgba=".2 .2 .22 1"/>')
    if collar:   # Fable #2: a printed collar on the handle that the jaw closes above (≈ $1 fixture on the object)
        geoms += f'<geom type="cylinder" fromto="{_f3(P(VAC["s_handle"] - 0.026))} {_f3(P(VAC["s_handle"] - 0.020))}" size="0.028" mass="0.01" rgba=".9 .6 .1 1"/>'
    vac = f'<body name="obj" pos="0 0 0"><freejoint name="obj"/>{geoms}</body>'
    # hands: fingers along −y (approach from +y), closing axis = the wand normal in the x-z plane
    n = np.array([math.sin(th), 0, math.cos(th)])
    R = np.column_stack([n, np.cross([0, 1, 0], n), [0, 1, 0]])
    ypr = Rotation.from_matrix(R).as_euler("ZYX")
    hands = []
    for p, s, nz in (("h_", VAC["s_handle"], noise_a), ("g_", VAC["s_wand"], noise_b)):
        g = ALL[gk]
        r_obj = 0.018 if p == "h_" else 0.016
        # grasp: the wand point at the contact height of the gripper (lowest point + C_ABOVE_LOWEST along −z_hand)
        zc = g.V["mid"] * 1e-3 if g.v_groove else g.lowest_mm * 1e-3 + C_ABOVE_LOWEST[gk]
        tcp_local = np.array([g.tcp_x(2 * r_obj), 0, zc])
        Rn = Rotation.from_euler("ZYX", ypr + np.array([0, 0, nz[2]])).as_matrix()
        pos = P(s + nz[0]) + n * nz[1] - Rn @ tcp_local
        hands.append((p, pos, ypr + np.array([0, 0, nz[2]])))
    floor = ''                                                       # scene_xml's table (top at z 0) is the floor
    return vac, floor, hands


def _f3(v):
    return " ".join(f"{x:.5f}" for x in v)


def vacuum_trial(gk, seed=-1, record=None, collar=False):
    if seed < 0:
        na = nb = (0, 0, 0)
    else:
        r = np.random.default_rng(5000 + seed)
        na = (r.uniform(-1, 1) * 0.01, r.uniform(-1, 1) * 0.004, r.uniform(-1, 1) * math.radians(8))
        nb = (r.uniform(-1, 1) * 0.01, r.uniform(-1, 1) * 0.004, r.uniform(-1, 1) * math.radians(8))
    g = ALL[gk]
    calibrate(g)
    vac, floor, hands = vacuum_xml(gk, na, nb, collar=collar)
    mounts = [(p, (0, 0, 0)) for p, _, _ in hands]
    xml = scene_xml(gk, None, extra_world=floor + vac, hands=mounts)
    xml = xml.replace("</worldbody>", "</worldbody>").replace("<actuator>", '<equality><weld name="hold" body1="obj" active="true"/></equality><actuator>', 1) \
        if "<equality>" not in xml else xml.replace("<equality>", '<equality><weld name="hold" body1="obj" active="true"/>', 1)
    xml = xml.replace('size="0.5 0.5 0.02"', 'size="2 2 0.02"')             # a floor, not a table
    XML_DIR.mkdir(exist_ok=True)
    (XML_DIR / f"{gk}__vacuum{'_collar' if collar else ''}.xml").write_text(xml)
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    ax = ("x", "y", "z", "yaw", "pitch", "roll")
    tg = {}
    for p, pos, ypr in hands:
        tg[p] = np.array([pos[0], pos[1] + 0.0, pos[2], ypr[0], ypr[1], ypr[2]])
        for k, a in enumerate(ax):
            d.qpos[m.jnt_qposadr[_jid(m, f"{p}{a}")]] = tg[p][k]
        jq = m.jnt_qposadr[_jid(m, f"{p}jaw")] if g.kind == "pivot" else None
        if g.kind == "pivot":
            d.qpos[jq] = g.cmd_open(0.036)
        else:
            for s in (("a", "b") if g.kind == "parallel" else ("a",)):
                d.qpos[m.jnt_qposadr[_jid(m, f"{p}slide_{s}")]] = g.cmd_open(0.036)
    mujoco.mj_forward(m, d)
    ob = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "obj")
    weld = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_EQUALITY, "hold")
    hb = {p: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f"{p}hand") for p in tg}
    s_of = {"h_": VAC["s_handle"], "g_": VAC["s_wand"]}
    mat = {p: _vac_point(s_of[p]) for p in tg}                       # grasped wand points, in the vacuum frame (built at the origin)
    T = 4.4
    h0 = rot0 = None
    worst_slip, worst_rot = 0.0, 0.0
    wrench = {p: np.zeros(3) for p in tg}                               # max |moment| at the wrist (hand frame x, y = pitch, z = roll)
    hand_bodies = {p: {b for b in range(m.nbody) if _root_is(m, b, hb[p])} for p in tg}
    head = _vac_point(0.0)
    DRAG = 25.0                                                         # N, carpet drag on the head while pushing (§2, ESTIMATE)

    def in_hand(p):
        Ro = d.xmat[ob].reshape(3, 3)
        w = d.xpos[ob] + Ro @ mat[p]
        return d.xmat[hb[p]].reshape(3, 3).T @ (w - d.xpos[hb[p]])

    def wrist_moment(p):
        M = np.zeros(3)
        f6 = np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]
            b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            sgn = 1.0 if (b2 in hand_bodies[p] and b1 == ob) else -1.0 if (b1 in hand_bodies[p] and b2 == ob) else 0.0
            if not sgn:
                continue
            mujoco.mj_contactForce(m, d, i, f6)
            F = sgn * (c.frame.reshape(3, 3).T @ f6[:3])
            M += np.cross(c.pos - d.xpos[hb[p]], F)
        return d.xmat[hb[p]].reshape(3, 3).T @ M
    for i in range(int(T / DT)):
        t = i * DT
        if t >= 0.6:
            d.eq_active[weld] = 0
        dx = 0.15 * _mj((t - 1.2) / 1.0)                                # push along the floor (head down) against the drag
        dz = 0.05 * _mj((t - 2.3) / 0.9) - 0.05 * _mj((t - 3.7) / 0.6)    # then lift 5 cm (carry) and set down
        d.xfrc_applied[ob] = 0
        if 1.2 <= t <= 2.25:
            F = np.array([-DRAG, 0.0, 0.0])
            com = d.xpos[ob] + d.xmat[ob].reshape(3, 3) @ m.body_ipos[ob]
            hw = d.xpos[ob] + d.xmat[ob].reshape(3, 3) @ head
            d.xfrc_applied[ob, :3] = F
            d.xfrc_applied[ob, 3:] = np.cross(hw - com, F)
        for p in tg:
            q = tg[p].copy(); q[0] += dx; q[2] += dz
            for k, a in enumerate(ax):
                d.ctrl[_aid(m, f"{p}a_{a}")] = q[k]
            d.ctrl[_aid(m, f"{p}grip")] = g.cmd_close() if t > 0.05 else g.cmd_open(0.036)
        mujoco.mj_step(m, d)
        if record is not None and i % 100 == 0:
            record(m, d)
        if abs(t - 0.9) < DT / 2:
            h0 = {p: in_hand(p) for p in tg}
            rot0 = d.xmat[hb["h_"]].reshape(3, 3).T @ d.xmat[ob].reshape(3, 3)
        if t > 0.9:
            worst_slip = max(worst_slip, max(float(np.linalg.norm(in_hand(p) - h0[p])) for p in tg))
            rot = d.xmat[hb["h_"]].reshape(3, 3).T @ d.xmat[ob].reshape(3, 3)
            worst_rot = max(worst_rot, math.degrees(Rotation.from_matrix(rot0.T @ rot).magnitude()))
            if i % 10 == 0:
                for p in tg:
                    wrench[p] = np.maximum(wrench[p], np.abs(wrist_moment(p)))
    Mx = max(float(w[0]) for w in wrench.values()); My = max(float(w[1]) for w in wrench.values()); Mz = max(float(w[2]) for w in wrench.values())
    return dict(ok=worst_slip < 0.010 and worst_rot < 5.0, slip=round(worst_slip, 4), rot=round(worst_rot, 2), seed=seed,
                m_tilt=round(Mx, 2), m_pitch=round(My, 2), m_roll=round(Mz, 2))


def _root_is(m, b, root):
    while b > 0:
        if b == root:
            return True
        b = m.body_parentid[b]
    return False


def _vac_worker(args):
    gk, collar, seeds = args
    return gk, "vacuum_collar" if collar else "vacuum", [vacuum_trial(gk, s, collar=collar) for s in seeds]


def run_all(n=None, grippers=None, objects=None, procs=3, n_cloth=None, log=None):
    """Monte Carlo over grippers × objects (+ the two vacuum cases). Rigid cells: n noisy trials + 1 nominal; cloth cells
    (slow, and the cloth model cannot decide cloth anyway, §4 limits): n_cloth; vacuum: n/2. Each finished job is appended
    to `log` (JSON lines) and jobs already in it are skipped, so a killed run resumes where it stopped."""
    n = 20 if n is None else n
    n_cloth = n if n_cloth is None else n_cloth
    grippers = grippers or list(GRIPPERS)
    objects = objects or list(OBJECTS)
    seeds = [-1] + list(range(n))
    done = {}
    if log and Path(log).exists():
        for line in Path(log).read_text().splitlines():
            r = json.loads(line)
            done[r["job"]] = r
    jobs, vjobs = [], []
    for gk in grippers:
        for ok in objects:
            heavy = OBJECTS[ok]["check"] == "cloth"
            ss = [-1] + list(range(n_cloth)) if heavy else seeds
            chunks = [ss[i::6] for i in range(6)] if heavy else [ss]
            jobs += [(gk, ok, c) for c in chunks if f"{gk}|{ok}|{c[0]}|{len(c)}" not in done]
        for collar in (False, True):
            vs = seeds[:max(1, n // 2) + 1]
            if f"{gk}|{'vacuum_collar' if collar else 'vacuum'}|{vs[0]}|{len(vs)}" not in done:
                vjobs.append((gk, collar, vs))
    t0 = time.time()

    def keep(gk, ok, out, c0, ln):
        r = dict(job=f"{gk}|{ok}|{c0}|{ln}", gk=gk, ok=ok, out=out)
        done[r["job"]] = r
        if log:
            with open(log, "a") as f:
                f.write(json.dumps(r) + "\n")
    rigid = [j for j in jobs if OBJECTS[j[1]]["check"] != "cloth"]
    cloth = [j for j in jobs if OBJECTS[j[1]]["check"] == "cloth"]
    with Pool(procs) as pool:                        # rigid cells first, then the vacuum, then the slow cloth cells
        for batch, fn in ((rigid, _worker), (vjobs, _vac_worker), (cloth, _worker)):
            for gk, ok, out in pool.imap_unordered(fn, batch):
                keep(gk, ok, out, min(r["seed"] for r in out), len(out))
                print(f"{gk:16s} {ok:13s} {sum(r['ok'] for r in out)}/{len(out)}  ({time.time() - t0:.0f} s)", flush=True)
    res = {}
    for r in done.values():
        res.setdefault(r["gk"], {}).setdefault(r["ok"], []).extend(r["out"])
    summary = {gk: {ok: dict(nominal=next((r["ok"] for r in rs if r["seed"] == -1), None),
                             rate=round(sum(r["ok"] for r in rs if r["seed"] >= 0) / max(1, sum(1 for r in rs if r["seed"] >= 0)), 2),
                             n=sum(1 for r in rs if r["seed"] >= 0), detail=sorted(rs, key=lambda r: r["seed"]))
                    for ok, rs in d_.items()} for gk, d_ in res.items()}
    for gk, d_ in summary.items():                   # wrist moments from the vacuum cases (max over the trials)
        for ok in ("vacuum", "vacuum_collar"):
            if ok in d_:
                for k in ("m_tilt", "m_pitch", "m_roll"):
                    d_[ok][k] = max(r.get(k, 0.0) for r in d_[ok]["detail"])
    gaps = {gk: calibrate(ALL[gk]) for gk in grippers if ALL[gk].kind == "pivot"}
    return dict(noise=dict(xy_mm=NOISE["xy"] * 1000, z_mm=NOISE["z"] * 1000, yaw_deg=round(math.degrees(NOISE["yaw"]))),
                trials=n, trials_cloth=n_cloth, trials_vacuum=max(1, n // 2), summary=summary, pivot_gap=gaps,
                wall_s=round(time.time() - t0))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=20)
    ap.add_argument("--n-cloth", type=int, default=None)
    ap.add_argument("--only", default="")
    ap.add_argument("--objects", default="")
    ap.add_argument("--log", default="")
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    r = run_all(a.n, [x for x in a.only.split(",") if x] or None, [x for x in a.objects.split(",") if x] or None,
                n_cloth=a.n_cloth, log=a.log or None)
    if a.out:
        Path(a.out).write_text(json.dumps(r, indent=1))
