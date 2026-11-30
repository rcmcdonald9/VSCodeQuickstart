"""Scripted task execution on the dynamic whole-robot model (W23b).

A task script calls Run.goto / line / drive / grip one step at a time; each call plans (IK on robot.Kin, the
supervisor's caps for the timing) and is executed at once in MuJoCo, so a later step re-plans from what really
happened (e.g. a re-measured object). A planning failure raises PlanFail with the limiting factor.

Timing: every segment is a min-jerk profile whose duration is the shortest that keeps every joint under
min(supervisor slew 1.5 rad/s, the motor's rated speed at the joint), the lift under 0.20 m/s, the base under the
supervisor's speed and acceleration caps for the payload / people / caster state, and (people near) the hand under
V_HAND_PN. The cycle time is the sum: a scripted robot that never hesitates (an upper bound on speed).
Logged per run: joint torque vs rated and peak, the supervisor's total-torque bound (|kp·e| + |kd·ė| + |τ_ff| ≤ rated
unless allow_peak), tracking error vs TRACK_FAULT, ZMP margin to the support polygon (wheels-only diamond and the
locked-caster octagon), robot–furniture contacts, the hands vs the supervisor's workspace boxes.
"""
from __future__ import annotations

import math

import numpy as np
import mujoco

from . import robot as RB
from .. import twin


def octagon(d, rc):
    """Wheels + the four locked D18b feet (as rnd/tip.octagon; not imported: tip.py pulls in the CAD)."""
    rw = d.base.wheel_radius_pos
    return np.array([[(rw if i % 2 == 0 else rc) * math.cos(math.radians(45 * i)), (rw if i % 2 == 0 else rc) * math.sin(math.radians(45 * i))] for i in range(8)])

G = 9.81
HAND_V, HAND_A = 0.6, 2.0             # m/s, m/s²: planner hand caps, free hand (ESTIMATE: a brisk, careful reach)
HAND_V_LOAD, HAND_A_LOAD = 0.25, 0.5   # with more than LOAD_KG in the hands (ESTIMATE: gentle handling of a heavy load)
# planner rule (W25a, $0): a large joint-space transfer runs at ≤ V_LARGE per joint, not the supervisor's full 1.5 rad/s slew:
# at 1.5 rad/s the wrist pitch (DM-J4310) saturated and lagged ≈ 19° on fetch / shelf transfers, next to TRACK_FAULT (20°)
V_LARGE, LARGE_RAD = 1.0, 0.5           # rad/s; a move is "large" when any arm joint travels more than LARGE_RAD
PATH_STEP = 0.04                       # rad: path collision-check spacing (largest joint)


class PlanFail(Exception):
    def __init__(self, kind, why):
        super().__init__(f"{kind}: {why}")
        self.kind, self.why = kind, why


def kind_of(why):
    """Limiting-factor class of an IK / path failure message."""
    if why.startswith("collision: self"):
        return "self-collision"
    if why.startswith("collision: held"):
        return "arm–load collision"
    if why.startswith("collision"):
        return "furniture clearance"
    return "reach / joint limits"


def mj(s):
    s = min(max(s, 0.0), 1.0)
    return 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5, (30 * s ** 2 - 60 * s ** 3 + 30 * s ** 4), (60 * s - 180 * s ** 2 + 120 * s ** 3)


class Run:
    def __init__(self, d, furniture="", objects="", extra_root="", extra_assets="", base0=(0.0, 0.0, 0.0), q0=None, noise=None,
                 rng=None, video=False, people="clear", area_clear=True, timestep=0.002, cam=None, allow_hand=(), tip_rule=0.03):
        self.d_ = d
        self.rng = rng or np.random.default_rng(0)
        self.noise = noise or {}
        self.m = mujoco.MjModel.from_xml_string(RB.build_xml(d, furniture + objects, extra_assets=extra_assets, extra_root=extra_root,
                                                             timestep=timestep))
        self.dt = timestep
        self.K = RB.Kin(d, furniture)
        self.caps = RB.Caps()
        self.people, self.area_clear = people, area_clear
        m = self.m
        self.data = mujoco.MjData(m)
        D = self.data
        J = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
        A = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, n)
        self.jn = ["lift"] + [f"{j}_{s}" for s in RB.SIDES for j in RB.ARM]
        self.qadr = np.array([m.jnt_qposadr[J(n)] for n in self.jn])
        self.vadr = np.array([m.jnt_dofadr[J(n)] for n in self.jn])
        self.badr = np.array([m.jnt_qposadr[J(n)] for n in ("base_x", "base_y", "base_yaw")])
        self.bvadr = np.array([m.jnt_dofadr[J(n)] for n in ("base_x", "base_y", "base_yaw")])
        self.jaw_adr = {s: m.jnt_qposadr[J(f"jaw_{s}")] for s in RB.SIDES}
        self.a = {n: A(n) for n in [f"a_{x}" for x in ("base_x", "base_y", "base_yaw", "lift")] + [f"a_{j}_{s}" for s in RB.SIDES for j in RB.ARM] +
                  [f"a_jaw_{s}" for s in RB.SIDES]}
        self.torque_j = [(s, j) for s in RB.SIDES for j in RB.ARM if j != "wroll"]
        self.roll_j = [(s, "wroll") for s in RB.SIDES]           # W28b: the wrist roll (STS3215 position servo) logged too
        self.site = {s: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, f"grasp_{s}") for s in RB.SIDES}
        self.robot = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "robot")
        self.robot_bodies = {b for b in range(m.nbody) if self._under(b, self.robot)}
        self.hand_bodies = {s: {b for b in self.robot_bodies if self._under(b, mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f"hand_{s}"))} for s in RB.SIDES}
        self.robot_geoms = {g for g in range(m.ngeom) if m.geom_bodyid[g] in self.robot_bodies and m.geom_contype[g]}
        self.furn_geoms = {g for g in range(m.ngeom) if m.geom_bodyid[g] == 0 and m.geom_contype[g] == 2 and m.geom_conaffinity[g] == 3}
        self.allow_hand = set(allow_hand)
        self.lim = RB.joint_limits(d)
        self.K_spring = d.arm.spring_k_nm
        self.calib = np.zeros(13)
        if self.noise.get("calib_deg"):
            self.calib[1:] = np.radians(self.rng.normal(0, self.noise["calib_deg"], 12))
        # initial state
        self.q = RB.rest_q() if q0 is None else np.asarray(q0, float).copy()
        self.base = np.asarray(base0, float).copy()
        b_true = self.base.copy()
        if self.noise.get("base_xy"):
            b_true[:2] += self.rng.normal(0, self.noise["base_xy"], 2)
            b_true[2] += math.radians(self.rng.normal(0, self.noise.get("base_yaw_deg", 0.0)))
        D.qpos[self.badr] = b_true
        D.qpos[self.qadr] = self.q + self.calib
        for s in RB.SIDES:
            D.qpos[self.jaw_adr[s]] = RB.jaw_open()
        self.jaw = {s: RB.jaw_open() for s in RB.SIDES}
        self.jaw_planned = {s: RB.jaw_open() for s in RB.SIDES}     # rack1: the opening the planner models (Kin.jaw_q)
        self.hold = {s: 0.0 for s in RB.SIDES}               # planner's payload estimate per hand (feed-forward)
        self.payload = 0.0                                   # declared to the supervisor (sum, kg)
        self.transit = False
        self.base_ref = b_true.copy()                        # the base servo's reference: the base starts where it is
        self._ctrl_hold()
        mujoco.mj_forward(m, D)
        self.t = 0.0
        self.segs = []
        self.log = dict(t=[], tau={k: [] for k in self.torque_j + self.roll_j}, bound={k: [] for k in self.torque_j + self.roll_j}, lift=[], track=[], zmp_d=[], zmp_o=[], zmp_at=[], zmp_dp=[],
                        payload=[], seg=[], out_pws=[], base_v=[])
        self.fcontacts = []
        self.ocontacts = []                                  # arm (not hand) against an object: e.g. the elbow on the basket
        self.ws_viol = []
        self.events = []
        self.video = video
        self.frames = []
        self.cam = cam or dict(distance=2.6, azimuth=-60, elevation=-20, lookat=(0.4, 0.0, 0.6))
        self.renderer = mujoco.Renderer(m, 360, 480) if video else None
        self._com_prev = self._vel_prev = None
        self._t_prev = self._h_prev = None
        # W46a: the object wrench on the robot is summed over EVERY physics step between two ZMP samples (_zmp_acc), not read
        # at the sample instant: a contact burst counts with its impulse, never missed or caught at a random fraction of its peak
        self._isrob = np.zeros(m.ngeom, bool); self._isrob[list(self.robot_geoms)] = True
        self._isfurn = np.zeros(m.ngeom, bool); self._isfurn[list(self.furn_geoms)] = True
        self._wsum = np.zeros(6)                             # Σ over the steps since the last sample: force (3), moment about the origin (3)
        self._wpeak = None                                   # the step with the largest object force in the window (diagnostic)
        self._wn = 0
        self.dia = twin.support_polygon("xdrive", d.base.wheel_radius_pos, 0)
        self.octa = octagon(d, d.base.caster_r)
        self.tip_rule = tip_rule
        self.ws_zmax = None                                  # variant: a different load-box height (software rule)
        self.ws_xmax = None                                  # variant: a deeper load box (software rule)
        self.load_mode = "carry"                             # sw/safety.py LOAD_MODES: declared with the payload (set_hold)
        self.v_large = V_LARGE                               # planner slew for large transfers (None: the supervisor's slew)
        self._ws_cache = {}
        self.welds = {}                                      # side -> [eq ids] active (cloth pinch)
        self.relocalize = True                               # localize() after each drive (False: e.g. vacuum strokes)
        self.probe = None                                    # callable(R) at the log rate (task metrics)
        self.K.set_base(self.base)
        self._sync_jaw()
        self._eq_off()
        self.localize()

    LOCALIZE = (0.010, 1.0)       # planner rule (W25a): σ (m, °) of the head camera's fix on the furniture in view

    def localize(self):
        """Planner rule (W25a, $0): after every drive (and at the start) the robot re-localizes against the furniture it is
        about to work at (head camera, σ LOCALIZE), so its belief carries that error, not the base's open-loop drift (σ 2 cm
        in the Monte Carlo): W23b planned furniture clearances from the drifted belief, and in noisy trials the hand or a
        held object brushed the table / dishwasher it had planned 4 mm clear of."""
        if not self.LOCALIZE or not self.noise:
            return
        b = self.true_base()
        b[:2] += self.rng.normal(0, self.LOCALIZE[0], 2)
        b[2] += math.radians(self.rng.normal(0, self.LOCALIZE[1]))
        self.base = b
        self.K.set_base(self.base)

    # ------------------------------------------------------------------------------------------------ helpers
    def _under(self, b, top):
        while b > 0:
            if b == top:
                return True
            b = self.m.body_parentid[b]
        return False

    def _eq_off(self):
        for i in range(self.m.neq):
            self.data.eq_active[i] = 0

    def _ctrl_hold(self):
        D = self.data
        D.ctrl[self.a["a_lift"]] = 0.0
        for k, n in enumerate(("base_x", "base_y", "base_yaw")):
            D.ctrl[self.a[f"a_{n}"]] = self.base_ref[k]
        for s in RB.SIDES:
            D.ctrl[self.a[f"a_jaw_{s}"]] = self.jaw[s]

    def _sync_jaw(self):
        """rack1: the planner's model of each moving finger (Kin.jaw_q): the commanded opening when opening, the measured
        one when closed (the object's width, or 0)."""
        if not getattr(self.K, "jaw_adr", None):
            return
        for s in RB.SIDES:
            q = float(self.data.qpos[self.jaw_adr[s]])
            self.K.jaw_q[s] = max(q, self.jaw[s]) if self.jaw[s] > 0 else max(q, 0.0)

    def jaw_opening(self, s):
        """Measured opening (m) of a rack1 jaw."""
        return float(self.data.qpos[self.jaw_adr[s]])

    def body_pos(self, name):
        return self.data.xpos[mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, name)].copy()

    def site_pos(self, name):
        return self.data.site_xpos[mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, name)].copy()

    def true_base(self):
        return self.data.qpos[self.badr].copy()

    def measure(self, p_world, sigma=0.003):
        """What the robot believes the world point is: measured relative to the robot (camera on the robot), with noise,
        then placed with the base pose the planner believes. Corrects base drift, adds sensor noise."""
        rel = RB.to_robot(self.true_base(), p_world) + self.rng.normal(0, sigma, 3)
        return RB.to_world(self.base, rel)

    def hand(self, s, q=None):
        self.K.set_base(self.base)
        self.K.fk(self.q if q is None else q)
        return self.K.hand_pose(s)

    # ------------------------------------------------------------------------------------------------ planning
    def ik(self, targets, q0=None, **kw):
        self.K.set_base(self.base)
        self.K.allow_hand_contact = set(kw.pop("allow_hand", self.allow_hand))
        q, info = self.K.solve(targets, self.q if q0 is None else q0, **kw)
        if q is None:
            why = info.get("why", "IK failed")
            raise PlanFail(kind_of(why), why)
        return q

    def _check_path(self, Q, base_path, n=6, what=""):
        """Kinematic collision check along a joint-space path (self + furniture). W25a: sampled at least every PATH_STEP rad
        of the largest joint's travel (W23b: 4 samples per leg, so a long transfer could clip a table edge between them:
        the fetch reach hit the table with the hook foot, which saturated the wrist pitch and lagged 18°)."""
        for k in range(len(Q) - 1):
            span = float(np.max(np.abs(np.asarray(Q[k + 1])[1:] - np.asarray(Q[k])[1:])))
            n_k = max(n, int(math.ceil(span / PATH_STEP)) + 2)
            for u in np.linspace(0, 1, n_k)[1:-1]:
                q = Q[k] + u * (Q[k + 1] - Q[k])
                b = base_path[0] + (base_path[-1] - base_path[0]) * ((k + u) / (len(Q) - 1))
                self.K.set_base(b)
                col = self.K.collisions(q)
                if col:
                    c = col[0]
                    raise PlanFail(kind_of("collision: " + c[0]),
                                   f"on the path of '{what}': {c[0]} {c[1]}×{c[2]} {c[3] * 1000:.0f} mm")
        self.K.set_base(self.base)

    def _ws_check(self, Q, name, payload):
        key = (round(float(payload), 4), self.people, self.load_mode)
        if key not in self._ws_cache:
            self._ws_cache[key] = self.caps.workspace(payload, self.people, self.load_mode)
        box = self._ws_cache[key]
        if box is not None and self.ws_zmax is not None:
            box = (box[0], (box[1][0], box[1][1], self.ws_zmax))
        if box is not None and self.ws_xmax is not None:
            box = (box[0], (self.ws_xmax, box[1][1], box[1][2]))
        if box is None:
            return
        lo, hi = np.asarray(box[0]), np.asarray(box[1])
        prev = None
        for q in Q:
            self.K.fk(q)
            for s in RB.SIDES:
                if self.hold[s] <= 0 and payload <= 0:
                    continue
                p = RB.to_robot(self.base, self.K.hand_pose(s)[0])
                dist = float(np.linalg.norm(np.maximum(lo - p, 0) + np.maximum(p - hi, 0)))
                if dist > 0.005:
                    key = (name, s)
                    if prev is not None and prev.get(s, 9) + 1e-4 < dist:
                        self.ws_viol.append(dict(seg=name, side=s, p=np.round(p, 3).tolist(), dist=dist, box=[list(lo), list(hi)]))
                    elif prev is None and key not in [(v["seg"], v["side"]) for v in self.ws_viol]:
                        self.ws_viol.append(dict(seg=name, side=s, p=np.round(p, 3).tolist(), dist=dist, box=[list(lo), list(hi)], walkin=True))
                prev = (prev or {}) | {s: dist}

    def duration(self, Q, base_path, payload, hand_cap=True):
        nseg = len(Q) - 1
        T = 0.4
        vj = self.caps.joint_v(self.people)
        if nseg > 0:
            D = np.max(np.abs(np.diff(np.asarray(Q), axis=0)), axis=0)
            if self.v_large and float(np.max(np.abs(np.asarray(Q[-1])[1:] - np.asarray(Q[0])[1:]))) > LARGE_RAD:
                vj = min(vj, self.v_large)                     # planner rule: large transfers at ≤ 1 rad/s
            for i, n in enumerate(self.jn):
                if n == "lift":
                    v = self.lim["lift"][2]
                else:
                    v = min(vj, self.lim[n.rsplit("_", 1)[0]][2])
                T = max(T, 1.875 * nseg * D[i] / v)
            # hand speed / acceleration: the planner's handling caps (HAND_V / HAND_A, ESTIMATE; loaded > LOAD_KG gentler)
            # and, with people near, the supervisor's V_HAND_PN (13.)
            loaded = payload > self.caps.S.LOAD_KG
            vh, ah = (HAND_V_LOAD, HAND_A_LOAD) if loaded else (HAND_V, HAND_A)
            if hand_cap and self.people == "near":
                vh = min(vh, self.caps.hand_v(payload, self.people))
            for s in RB.SIDES:
                P = []
                for q in Q:
                    self.K.fk(q); P.append(self.K.hand_pose(s)[0])
                seg = np.linalg.norm(np.diff(np.array(P), axis=0), axis=1)
                T = max(T, 1.875 * nseg * float(seg.max()) / vh, math.sqrt(5.77 * float(seg.sum()) / ah))
        if base_path is not None and len(base_path) > 1:
            L = sum(float(np.linalg.norm(np.asarray(base_path[k + 1][:2]) - np.asarray(base_path[k][:2]))) for k in range(len(base_path) - 1))
            dyaw = abs(base_path[-1][2] - base_path[0][2])
            v, a, _ = self.caps.base(payload, self.people, self.area_clear, self.transit, self.load_mode if payload > self.caps.S.LOAD_KG else "carry")
            if (L > 1e-4 or dyaw > 1e-3) and v <= 0:
                raise PlanFail("supervisor base rule", f"base speed cap 0 m/s with {payload:.1f} kg declared (people: {self.people}, area clear: {self.area_clear})")
            if L > 1e-4:
                T = max(T, 1.875 * L / v, math.sqrt(5.77 * L / a))
            if dyaw > 1e-3:
                T = max(T, 1.875 * dyaw * 0.30 / v, math.sqrt(5.77 * dyaw * 0.30 / a))
        return T

    # ------------------------------------------------------------------------------------------------ actions
    def goto(self, name, q=None, targets=None, base=None, grip=None, check=True, payload=None, dwell=0.0, via=None, **kw):
        """Joint-space move to q (or to the IK solution for targets), optionally with a base move."""
        if q is None:
            q = self.ik(targets, **kw)
        Q = [self.q.copy()] + ([np.asarray(v, float) for v in via] if via else []) + [np.asarray(q, float)]
        bp = [self.base.copy(), np.asarray(base, float)] if base is not None else None
        if check:
            try:
                self._check_path(Q, bp or [self.base, self.base], what=name)
            except PlanFail as e0:
                # a collision-free joint path through a via pose: raise the lift first / move the arm high, then lower
                q1 = np.asarray(q, float)
                ok = False
                for Lh in (max(self.q[0], q1[0]) + 0.10, self.K.hi[0]):
                    Lh = min(Lh, self.K.hi[0])
                    a, b = self.q.copy(), q1.copy()
                    a[0] = b[0] = Lh
                    for vias in ([a, b], [a], [b]):
                        Qv = [self.q.copy()] + vias + [q1]
                        try:
                            self._check_path(Qv, bp or [self.base, self.base], what=name)
                        except PlanFail:
                            continue
                        Q, ok = Qv, True
                        break
                    if ok:
                        break
                if not ok and targets is not None:
                    # reach over: the same hand targets 0.15 m higher, then down to the target
                    try:
                        up = {s: dict(t, p=np.asarray(t["p"], float) + np.array([0, 0, 0.15])) for s, t in targets.items()}
                        qv = self.ik(up, **kw)
                        Qv = [self.q.copy(), qv, q1]
                        self._check_path(Qv, bp or [self.base, self.base], what=name)
                        Q, ok = Qv, True
                    except PlanFail:
                        pass
                if not ok:
                    # via a compact park of the moving arm(s) (hands inside the footprint: up, or folded)
                    for pose in (twin.TUCKS[2], twin.TUCKS[1], twin.TUCKS[0]):
                        for L in (q1[0], self.q[0], self.K.hi[0]):
                            qv = self.q.copy(); qv[0] = L
                            for k_, sd in enumerate(RB.SIDES):
                                if np.any(np.abs(q1[1 + 6 * k_:7 + 6 * k_] - self.q[1 + 6 * k_:7 + 6 * k_]) > 1e-6):
                                    qv[1 + 6 * k_:7 + 6 * k_] = [pose[j] * (RB.MIRROR[j] if sd == "l" else 1) for j in RB.ARM]
                            try:
                                self.K.set_base(self.base)
                                if self.K.collisions(qv):
                                    continue
                                self._check_path([self.q.copy(), qv, q1], bp or [self.base, self.base], what=name)
                            except PlanFail:
                                continue
                            Q, ok = [self.q.copy(), qv, q1], True
                            break
                        if ok:
                            break
                if not ok:
                    # randomized via search around the straight path (a small sampling planner, deterministic seed)
                    rr = np.random.default_rng(7)
                    q0_ = self.q.copy()
                    for k in range(80):
                        u = rr.uniform(0.3, 0.7)
                        qv = q0_ + u * (q1 - q0_) + rr.normal(0, 0.5, 13) * np.r_[0.25, np.ones(12)]
                        qv = np.clip(qv, self.K.lo, self.K.hi)
                        Qv = [q0_, qv, q1]
                        try:
                            self.K.set_base(self.base)
                            if self.K.collisions(qv):
                                continue
                            self._check_path(Qv, bp or [self.base, self.base], what=name)
                        except PlanFail:
                            continue
                        Q, ok = Qv, True
                        break
                if not ok:
                    raise e0
        self._exec(name, Q, bp, grip, payload, dwell)
        return q

    def line(self, name, to, n=8, grip=None, payload=None, dwell=0.0, **kw):
        """Straight Cartesian line for the given hands, from where the plan has them to `to` {side: target}."""
        frm = {}
        for s, t in to.items():
            p, a, x, R = self.hand(s)
            off = np.asarray(t.get("off", (0, 0, 0)))
            frm[s] = dict(t, p=p + R @ off)
            if t.get("x") is not None and float(np.dot(x, t["x"])) < 0:      # keep the jaw the way round it is now
                to = dict(to); to[s] = dict(t, x=-np.asarray(t["x"], float)); frm[s]["x"] = to[s]["x"]
        self.K.set_base(self.base)
        self.K.allow_hand_contact = set(kw.pop("allow_hand", self.allow_hand))
        qs, info = self.K.line(frm, to, self.q, n=n, **kw)
        if not info.get("ok"):
            why = info.get("why", "")
            raise PlanFail(kind_of(why),
                           f"'{name}' at {info.get('at', 0) * 100:.0f} % of the line: {why}")
        self._exec(name, [self.q.copy()] + qs, None, grip, payload, dwell)

    REPOSITION = ((0.0, 0.0), (0.04, 0.0), (-0.04, 0.0), (0.0, 0.05), (0.0, -0.05), (0.06, 0.05), (0.06, -0.05))

    def retry_from_base(self, name, attempt, offsets=None, kinds=("reach / joint limits", "furniture clearance")):
        """Planner rule (W25a, $0): when a reach fails to plan (no IK, or no collision-free path), the holonomic base moves by
        the next offset (robot frame, m) and the reach is planned again (attempt() re-measures its target from there),
        instead of aborting. Other failures (supervisor rules, task outcome) are not retried."""
        b0 = self.base.copy()
        first, n = None, 0
        offs = offsets or self.REPOSITION
        for k, (dx, dy) in enumerate(offs):
            if k:
                try:
                    self.drive(f"{name}: re-position the base ({k})", RB.to_world(b0, (dx, dy, 0.0))[:2].tolist() + [b0[2]])
                except PlanFail as e:
                    self.events.append((round(self.t, 2), f"'{name}': base offset {k} not reachable: {e.why[:60]}"))
                    continue
            try:
                return attempt()
            except PlanFail as e:
                if e.kind not in kinds:
                    raise
                first = first or e
                n += 1
                self.events.append((round(self.t, 2), f"'{name}' from base offset {k}: {e.kind}"))
        raise PlanFail(first.kind, f"{first.why} (also from {n - 1} other base positions; {len(offs) - n} not reachable)")

    def line_or_goto(self, name, to, n=8, **kw):
        """Planner rule (W25a, $0): a free-space Cartesian line with no continuous IK (a branch jump) is re-planned as a
        collision-checked joint-space move to the same targets. Only for moves in free space (lift, withdraw, carry): a move
        that has to stay on its line (into a slot, along a shelf) keeps line()."""
        try:
            self.line(name, to, n=n, **kw)
        except PlanFail as e:
            if e.kind != "reach / joint limits":
                raise
            self.events.append((round(self.t, 2), f"'{name}': line re-planned in joint space ({e.why[:60]})"))
            self.goto(name + " (joint space)", targets=to, flip=False, **kw)

    def approach(self, name, target, back, side="r", n=6, stage=None, go_in=True, **kw):
        """Grasp-first planning: solve the grasp pose, then walk the approach line backwards from it (continuation, same
        IK branch) to the pre-grasp (target − back) and, optionally, a staging point (pre-grasp − stage); move there in
        joint space and come in along the line. Returns the planned grasp configuration."""
        tgt = {side: target}
        qg = self.ik(tgt, flip=target.get("flip", False), **kw)      # the jaw the way round the task asks (object orientation)
        pre = {side: dict(target, p=np.asarray(target["p"], float) - np.asarray(back, float))}
        self.K.set_base(self.base)
        qs, info = self.K.line(tgt, pre, qg, n=n, **{k: v for k, v in kw.items() if k != "allow_hand"})
        if not info.get("ok"):
            raise PlanFail(kind_of(info.get("why", "")), f"'{name}' (approach line, planned backwards from the grasp): {info.get('why', '')}")
        q_pre = qs[-1]
        if stage is not None:
            st = {side: dict(target, p=pre[side]["p"] - np.asarray(stage, float))}
            qs2, info = self.K.line(pre, st, q_pre, n=4, **{k: v for k, v in kw.items() if k != "allow_hand"})
            if not info.get("ok"):
                raise PlanFail(kind_of(info.get("why", "")), f"'{name}' (staging line): {info.get('why', '')}")
            self.goto(f"{name}: stage", q=qs2[-1])
            self._exec(f"{name}: pre-grasp", [self.q.copy()] + qs2[::-1][1:] + [q_pre], None, None, None, 0.0)
        else:
            self.goto(f"{name}: pre-grasp", q=q_pre)
        if go_in:
            self._exec(f"{name}: in", [self.q.copy()] + qs[::-1][1:] + [qg], None, None, None, 0.0)
        return qg

    def drive(self, name, base, payload=None, n_check=6, q=None, T_min=0.0):
        bp = [self.base.copy(), np.asarray(base, float)]
        for u in np.linspace(0, 1, n_check):
            b = bp[0] + u * (bp[1] - bp[0])
            self.K.set_base(b)
            col = [c for c in self.K.collisions(self.q) if c[0] == "furniture"]
            if col:
                raise PlanFail("furniture clearance", f"base path '{name}': {col[0][1]}×{col[0][2]} {col[0][3] * 1000:.0f} mm")
        self.K.set_base(self.base)
        Q = [self.q.copy()] + ([np.asarray(q, float)] if q is not None else [self.q.copy()])
        self._exec(name, Q, bp, None, payload, 0.0, T_min=T_min)
        if self.relocalize:
            self.localize()

    def grip(self, name, sides, close=True, T=0.8, tau=None, width=None):
        """Close (to the closed stop: the force-limited servo squeezes) or open the jaws. rack1 (W28b): width = the object's
        expected width (m, None: unknown, 0). Closing follows hand_study §5's R17 rule: fast to width + 25 mm, then
        ≤ 50 mm/s at ≤ 15 N until the object is met, then the 30 N hold (tau: another hold force, N). Opening goes to
        width + 40 mm (RB.jaw_open), or fully."""
        if RB.GRIPPER == "rack1":
            q = self.q.copy()
            if close:
                w = 0.0 if width is None else float(width)
                now = max(self.jaw_opening(s) for s in sides)
                if now > w + RB.R1_SLOW + 0.003:
                    for s in sides:
                        self.jaw[s] = w + RB.R1_SLOW
                    self._exec(f"{name} (fast to +25 mm)", [q, q], None, None, None, 0.0, T_min=max(0.2, (now - w - RB.R1_SLOW) / 0.15))
                for s in sides:
                    self.m.actuator_forcerange[self.a[f"a_jaw_{s}"]] = (-RB.R1_F_CLOSE, RB.R1_F_CLOSE)
                    self.jaw[s] = max(w - 0.004, -0.004)
                self._exec(f"{name} (≤ 50 mm/s, ≤ 15 N)", [q, q], None, None, None, 0.0, T_min=(RB.R1_SLOW + 0.004) / RB.R1_V_CLOSE)
                f = RB.R1_F_HOLD if tau is None else tau
                for s in sides:
                    self.m.actuator_forcerange[self.a[f"a_jaw_{s}"]] = (-f, f)
                    self.jaw[s] = RB.jaw_closed()
                self._exec(name, [q, q], None, None, None, 0.0, T_min=0.3)
            else:
                now = min(self.jaw_opening(s) for s in sides)
                for s in sides:
                    self.jaw[s] = RB.jaw_open(width)
                self._exec(name, [q, q], None, None, None, 0.0, T_min=max(0.4, (RB.jaw_open(width) - now) / 0.2))
            self._sync_jaw()
            return
        for s in sides:
            self.jaw[s] = RB.JAW_CLOSED if close else RB.JAW_OPEN
            if tau is not None:
                self.m.actuator_forcerange[self.a[f"a_jaw_{s}"]] = (-tau, tau)
        self._exec(name, [self.q.copy(), self.q.copy()], None, None, None, 0.0, T_min=T)

    def wait(self, name, T):
        self._exec(name, [self.q.copy(), self.q.copy()], None, None, None, 0.0, T_min=T)

    def fingertip(self, s):
        """World point between the closed fingertips (pivot: fixed face − 6 mm, 6 mm above the fin-ray tip; rack1: on the
        fixed pad face, where the closed tips meet, 6 mm above the tip edge)."""
        hb = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, f"hand_{s}")
        dx = 0.0 if RB.GRIPPER == "rack1" else -0.006
        return self.data.xpos[hb] + self.data.xmat[hb].reshape(3, 3) @ np.array([RB.FACE_X + dx, 0, RB.tip_z() + 0.006]), hb

    def pinch(self, s, flex, n=3, r_xy=0.02, r_z=0.012):
        """Cloth pinch (simplified grasp model, task_sim.md): with the jaws closed at the cloth, weld the n cloth nodes
        nearest the fingertips (within r_xy sideways and r_z vertically) to the hand. True if any node was caught."""
        m, D = self.m, self.data
        tip, hb = self.fingertip(s)
        cand = []
        for i in range(m.neq):
            nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_EQUALITY, i) or ""
            if nm.startswith(f"pin_{s}_{flex}_"):
                b = m.eq_obj2id[i]
                p = D.xpos[b]
                dxy = float(np.linalg.norm(p[:2] - tip[:2]))
                if dxy < r_xy and abs(p[2] - tip[2]) < r_z:
                    cand.append((dxy, i, b))
        cand.sort()
        Rh = D.xmat[hb].reshape(3, 3)
        self.welds[s] = []
        for _, i, b in cand[:n]:
            m.eq_data[i][0:3] = Rh.T @ (D.xpos[b] - D.xpos[hb])
            m.eq_data[i][3:6] = 0.0
            D.eq_active[i] = 1
            self.welds[s].append(i)
        near = min(((float(np.linalg.norm(D.xpos[m.eq_obj2id[i]][:2] - tip[:2])), float(D.xpos[m.eq_obj2id[i]][2] - tip[2]))
                    for i in range(m.neq) if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_EQUALITY, i) or "").startswith(f"pin_{s}_{flex}_")), default=(9, 9))
        self.events.append((round(self.t, 2), f"pinch {s}: {len(self.welds[s])} nodes (nearest node {near[0] * 1000:.0f} mm sideways, {near[1] * 1000:+.0f} mm vertically)"))
        return bool(self.welds[s])

    def unpinch(self, s):
        for i in self.welds.get(s, []):
            self.data.eq_active[i] = 0
        self.welds[s] = []

    def hold_object(self, side, center, half, R_world=None, furniture=True, shape="box"):
        """Planner model of a rigid object just grasped by one hand (W25a): a box (half extents, axes R_world, default
        the world axes) at `center` (world, the planner's estimate), fixed in that hand's frame from the current plan, an
        obstacle for the arm links (10 mm) and the furniture (4 mm) on every later path check. release_object() ends it.
        shape "cyl" (W45a): a disc / cylinder, half = (r, r, half-length) with its axis along R_world's z."""
        self.K.set_base(self.base)
        self.K.fk(self.q)
        Rh = self.K.d.xmat[self.K.hand[side]].reshape(3, 3).copy()
        site = self.K.d.site_xpos[self.K.site[side]].copy()
        Rw = np.eye(3) if R_world is None else np.asarray(R_world, float)
        self.K.held = dict(half=tuple(map(float, half)), hand_off=Rh.T @ (np.asarray(center, float) - site), R_rel=Rh.T @ Rw, sides=(side,),
                           furniture=furniture, shape=shape)

    def release_object(self):
        self.K.held = None

    def set_hold(self, kg_r=None, kg_l=None, payload=None, mode="carry"):
        """The planner's payload estimate per hand (feed-forward) and what it declares to the supervisor: payload (default the
        sum) with a load-box mode (sw/safety.py LOAD_MODES; every declaration names its mode, "carry" by default)."""
        self.load_mode = mode
        if kg_r is not None:
            self.hold["r"] = kg_r
        if kg_l is not None:
            self.hold["l"] = kg_l
        self.payload = sum(self.hold.values()) if payload is None else payload

    # ------------------------------------------------------------------------------------------------ execution
    def _exec(self, name, Q, base_path, grip, payload, dwell, T_min=0.0):
        m, D = self.m, self.data
        pay = self.payload if payload is None else payload
        Q = [np.asarray(q, float) for q in Q]
        self._ws_check(Q[1:], name, pay)
        T = max(self.duration(Q, base_path, pay), T_min)
        nseg = len(Q) - 1
        n = int(math.ceil(T / self.dt))
        jaw0 = {s: float(D.ctrl[self.a[f"a_jaw_{s}"]]) for s in RB.SIDES}
        B = None if base_path is None else [np.asarray(b, float) for b in base_path]
        b_off = self.base_ref - self.base          # the base servo tracks the planned path from where it really started
        t0 = self.t
        dofs = self.vadr[1:]
        pitch = {s: self.vadr[1 + 6 * RB.SIDES.index(s)] for s in RB.SIDES}
        acc = np.zeros(m.nv)
        Mq = np.zeros(m.nv)
        jac = np.zeros((3, m.nv))
        kp = np.full(12, RB.KP); kd = np.full(12, RB.KD)
        wroll = [5, 11]
        for i in range(n + int(dwell / self.dt)):
            s = min((i + 1) * self.dt / T, 1.0)
            sm, sd, sdd = mj(s)
            sd /= T; sdd /= T * T
            if s >= 1.0:
                sd = sdd = 0.0
            u = sm * nseg
            k = min(int(u), nseg - 1)
            fr = u - k
            dq = Q[k + 1] - Q[k]
            qr = Q[k] + fr * dq
            qd = dq * nseg * sd
            qdd = dq * nseg * sdd
            if B is not None:
                b = B[0] + sm * (B[-1] - B[0])
                for kk, nm in enumerate(("base_x", "base_y", "base_yaw")):
                    D.ctrl[self.a[f"a_{nm}"]] = b[kk] + b_off[kk]
                acc[self.bvadr] = (B[-1] - B[0]) * sdd
            else:
                acc[self.bvadr] = 0
            for sd_ in RB.SIDES:
                D.ctrl[self.a[f"a_jaw_{sd_}"]] = jaw0[sd_] + sm * (self.jaw[sd_] - jaw0[sd_])
            # computed torque for the arm joints (inside the supervisor's kp / kd caps)
            acc[self.vadr] = qdd
            mujoco.mj_mulM(m, D, Mq, acc)
            la = self.vadr[0]                                   # lift: PD (20 kN/m, 2.5 kN·s/m) + the model gravity / inertia feed-forward
            fl = 20000.0 * (qr[0] + self.calib[0] - D.qpos[self.qadr[0]]) + 2500.0 * (qd[0] - D.qvel[la]) + D.qfrc_bias[la] + Mq[la]
            fl += sum(self.hold.values()) * G
            D.ctrl[self.a["a_lift"]] = fl
            qa, va = D.qpos[self.qadr[1:]], D.qvel[dofs]
            e = qr[1:] + self.calib[1:] - qa
            ev = qd[1:] - va
            ff = D.qfrc_bias[dofs] + Mq[dofs]
            for sd_ in RB.SIDES:
                kg = self.hold[sd_]
                if kg > 0:
                    mujoco.mj_jacSite(m, D, jac, None, self.site[sd_])
                    ff = ff + kg * G * jac[2, dofs]
            sp = np.zeros(12)
            for k_, sd_ in enumerate(RB.SIDES):
                sp[6 * k_] = self.K_spring * math.sin(D.qpos[self.qadr[1 + 6 * k_]])
                D.qfrc_applied[pitch[sd_]] = sp[6 * k_]
            ff = ff - sp
            tau = kp * e + kd * ev + ff
            for k_, (sd_, j) in enumerate((x, y) for x in RB.SIDES for y in RB.ARM):
                if j == "wroll":
                    D.ctrl[self.a[f"a_wroll_{sd_}"]] = qr[1 + k_] + self.calib[1 + k_]
                else:
                    D.ctrl[self.a[f"a_{j}_{sd_}"]] = tau[k_]
            mujoco.mj_step(m, D)
            self._zmp_acc()
            self.t += self.dt
            if i % 10 == 0:
                self._log(name, qr, e, ev, ff, pay)
        if B is not None:
            self.base = B[-1].copy()
            self.base_ref = self.base + b_off
        self.q = Q[-1].copy()
        self.K.fk(Q[-1])
        self.segs.append(dict(name=name, t0=t0, T=self.t - t0, payload=pay, q0=Q[0].copy(), q1=Q[-1].copy(), qact=self.data.qpos[self.qadr].copy(),
                              site=(self.data.site_xpos[self.site["r"]].round(3).tolist(), self.K.d.site_xpos[self.K.site["r"]].round(3).tolist()),
                              objs={mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b): (D.xpos[b].round(3).tolist(), round(float(D.xmat[b][8]), 2))
                                    for b in range(m.nbody) if b not in self.robot_bodies and b > 0 and m.body_jntnum[b] and m.jnt_type[m.body_jntadr[b]] == 0}))
        if self.video:
            self._frame(name)

    def _zmp_acc(self):
        """W46a: add this physics step's object wrench on the robot (every robot–object contact; furniture contacts are a
        separate fail rule) to the running sum that the next ZMP sample averages."""
        m, D = self.m, self.data
        w = np.zeros(6)
        if D.ncon:
            g1, g2 = D.contact.geom1, D.contact.geom2
            r1, r2 = self._isrob[g1], self._isrob[g2]
            sel = np.nonzero((r1 != r2) & ~self._isfurn[g1] & ~self._isfurn[g2])[0]
            if len(sel):
                f6 = np.zeros(6)
                for ci in sel:
                    c = D.contact[ci]
                    mujoco.mj_contactForce(m, D, ci, f6)
                    fw = c.frame.reshape(3, 3).T @ f6[:3]             # force on geom2 (the normal points geom1 → geom2)
                    fr = -fw if r1[ci] else fw                        # on the robot geom
                    w[:3] += fr
                    w[3:] += np.cross(c.pos, fr)
        self._wsum += w
        self._wn += 1
        if self._wpeak is None or w[:3] @ w[:3] > self._wpeak[:3] @ self._wpeak[:3]:
            self._wpeak = w

    def _log(self, name, qr, e, ev, ff, pay):
        m, D, L = self.m, self.data, self.log
        L["t"].append(self.t); L["seg"].append(name); L["payload"].append(pay)
        for k_, (sd_, j) in enumerate((x, y) for x in RB.SIDES for y in RB.ARM):
            if j == "wroll":
                continue
            L["tau"][(sd_, j)].append(float(D.actuator_force[self.a[f"a_{j}_{sd_}"]]))
            L["bound"][(sd_, j)].append(float(abs(RB.KP * e[k_]) + abs(RB.KD * ev[k_]) + abs(ff[k_])))
        for sd_, j in self.roll_j:                                # the roll servo's own torque (its position loop)
            v = float(D.actuator_force[self.a[f"a_{j}_{sd_}"]])
            L["tau"][(sd_, j)].append(v); L["bound"][(sd_, j)].append(abs(v))
        L["lift"].append(float(D.actuator_force[self.a["a_lift"]]))
        L["track"].append(float(np.max(np.abs(e))))
        # W28b (people-near question, rules unchanged): would SW-T6's PERSON_WS box (x ≤ 0.35, z ≤ 0.60) stop this sample?
        bt = self.true_base()
        lo, hi = self.caps.S.PERSON_WS
        out = False
        for sd_ in RB.SIDES:
            ph = RB.to_robot(bt, D.site_xpos[self.site[sd_]])
            if np.any(ph < np.asarray(lo) - 0.005) or np.any(ph > np.asarray(hi) + 0.005):
                out = True
        L["out_pws"].append(out)
        L["base_v"].append(float(np.hypot(*D.qvel[self.bvadr[:2]])))
        if L["track"][-1] >= max(L["track"]):
            j = int(np.argmax(np.abs(e)))
            self._track_at = (f"{RB.ARM[j % 6]}_{RB.SIDES[j // 6]}", name)
        # robot–furniture contacts (hands allowed where the task says so, e.g. a cloth pinch on the table)
        for ci in range(D.ncon):
            c = D.contact[ci]
            g1, g2 = c.geom1, c.geom2
            if c.dist > -0.001:
                continue
            for ga, gb in ((g1, g2), (g2, g1)):
                if ga in self.robot_geoms and gb in self.furn_geoms:
                    if any(m.geom_bodyid[ga] in self.hand_bodies[s] for s in self.allow_hand):
                        continue
                    self.fcontacts.append((name, mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[ga]),
                                           mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, gb), round(self.t, 2)))
                elif (ga in self.robot_geoms and m.geom_bodyid[gb] not in self.robot_bodies and gb not in self.furn_geoms
                      and not any(m.geom_bodyid[ga] in self.hand_bodies[s] for s in RB.SIDES) and c.dist < 0.0):
                    self.ocontacts.append((name, mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[ga]),
                                           mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[gb]) or "flex", round(self.t, 2)))
        if self.probe is not None:
            self.probe(self)
        # ZMP: robot COM inertia + gravity + the forces objects put on the robot
        com = D.subtree_com[self.robot].copy()
        # W45a: the real time since the last sample. _log runs every 10 steps within a segment, so across a segment boundary
        # the spacing is 1–10 steps; dividing by a fixed 10 dt there made a false velocity step (and a fake acceleration spike
        # whenever the base or the arms were still moving: kitchen's worst sample before W44a, 'open the jaw', 14 ms apart)
        h = None if self._t_prev is None else self.t - self._t_prev
        if self._com_prev is not None and h > 1e-9:
            vel = (com - self._com_prev) / h
            if self._vel_prev is not None:
                a = (vel - self._vel_prev) / (0.5 * (h + self._h_prev))
                M = float(m.body_subtreemass[self.robot])
                F0 = M * (np.array([0, 0, -G]) - a)
                Mo0 = np.cross(com, F0)
                # W46a: the object wrench is the mean over every physics step since the last sample (the impulse over the same
                # window the COM acceleration is a finite difference over), not the contacts at the sample instant: a
                # 3-4-step burst counts in full, whatever its phase to the 10-step log (W45a: kitchen read 72 or 21 mm from
                # the same scrape, depending on where the sample fell)
                wm = self._wsum / max(self._wn, 1)
                b = self.true_base()
                for tag, w in (("", wm), ("p", self._wpeak if self._wpeak is not None else wm)):
                    F, Mo = F0 + w[:3], Mo0 + w[3:]
                    Rz = -F[2]
                    if Rz <= 1e-6:
                        if tag:
                            break
                        continue
                    zmp = np.array([Mo[1] / Rz, -Mo[0] / Rz])
                    rel = RB.to_robot(b, np.r_[zmp, 0])[:2]
                    if tag:                                           # diagnostic: the window's peak-force step instead of the mean
                        L["zmp_dp"].append(twin.margin(self.dia, rel))
                        continue
                    L["zmp_d"].append(twin.margin(self.dia, rel)); L["zmp_o"].append(twin.margin(self.octa, rel))
                    L["zmp_at"].append((name, round(self.t, 2)))
            self._vel_prev, self._h_prev = vel, h
        self._com_prev, self._t_prev = com, self.t
        self._wsum[:] = 0.0
        self._wn = 0
        self._wpeak = None

    def _frame(self, label):
        cam = mujoco.MjvCamera()
        b = self.true_base()
        la = self.cam["lookat"]
        cam.lookat[:] = RB.to_world(b, la) if self.cam.get("follow", True) else la
        cam.distance, cam.azimuth, cam.elevation = self.cam["distance"], self.cam["azimuth"] + (math.degrees(b[2]) if self.cam.get("follow", True) else 0), self.cam["elevation"]
        self.renderer.update_scene(self.data, camera=cam)
        self.frames.append((label, self.renderer.render().copy()))

    # ------------------------------------------------------------------------------------------------ results
    def metrics(self):
        from .. import thermal
        L = self.log
        out = dict(cycle=self.t, joints={})
        T = max(self.t, 1e-6)
        for (s, j), v in L["tau"].items():
            v = np.abs(np.array(v))
            if not len(v):
                continue
            rated, peak, _ = self.lim[j]
            bnd = np.array(L["bound"][(s, j)])
            rms = float(np.sqrt(np.mean(v ** 2)))
            name, ratio = self.d_.arm.joints[RB.FULL[j]]
            try:
                mount, cap = thermal.mount_of(self.d_, RB.FULL[j])
                Tw = thermal.winding(name, (rms / rated) ** 2, mount=mount, cap=cap, duration=T)
            except Exception:
                Tw = float("nan")
            out["joints"][f"{j}_{s}"] = dict(peak=float(v.max()), p90=float(np.percentile(v, 90)), peak_use=float(v.max() / peak), rated_use=float(v.max() / rated), rms=rms,
                                             rms_use=rms / rated, sat=float(np.mean(v > 0.98 * peak)), over_rated_s=float(np.sum(bnd > rated) * 10 * self.dt),
                                             winding_C=float(Tw))
        lift = np.abs(np.array(L["lift"]))
        out["lift_use"] = float(lift.max() / self.lim["lift"][1]) if len(lift) else 0.0
        out["track_max_deg"] = math.degrees(max(L["track"])) if L["track"] else 0.0
        out["track_fault"] = bool(L["track"]) and max(L["track"]) > self.caps.S.TRACK_FAULT   # the supervisor would latch a stop
        out["track_at"] = getattr(self, "_track_at", None)                                       # (joint, segment) of the worst error
        zd, zo = np.array(L["zmp_d"][5:]), np.array(L["zmp_o"][5:])
        out["zmp_dia_mm"] = float(zd.min() * 1000) if len(zd) else float("nan")
        out["zmp_oct_mm"] = float(zo.min() * 1000) if len(zo) else float("nan")
        out["zmp_at"] = L["zmp_at"][5 + int(np.argmin(zd))] if len(zd) else None     # W45a: (segment, t) of the worst diamond sample
        zp = np.array(L["zmp_dp"][5:])                                      # W46a diagnostic: each window's peak-force step, not its mean
        out["zmp_dia_peak_mm"] = float(zp.min() * 1000) if len(zp) else float("nan")
        # W46a fail rule (lead decision): the ZMP outside the support polygon at any sample, margin < 0 on the octagon or the diamond
        out["zmp_out"] = bool(len(zd)) and (out["zmp_dia_mm"] < 0.0 or out["zmp_oct_mm"] < 0.0)
        out["fcontacts"] = sorted({(a, b, c) for a, b, c, _ in self.fcontacts})
        out["ocontacts"] = sorted({(a, b, c) for a, b, c, _ in self.ocontacts})
        out["ws_viol"] = [v for v in self.ws_viol if not v.get("walkin")]
        out["ws_walkin"] = [v for v in self.ws_viol if v.get("walkin")]
        out["segs"] = [(s["name"], round(s["T"], 2), s["payload"]) for s in self.segs]
        h = 10 * self.dt
        out["out_pws_s"] = float(np.sum(L["out_pws"]) * h)                 # hands outside PERSON_WS (a person approaching: pause)
        out["base_fast_s"] = float(np.sum(np.array(L["base_v"]) > self.caps.S.PERSON_V + 0.005) * h)   # base over SW-T1's 0.1 m/s
        out["carry_heavy_s"] = float(np.sum((np.array(L["payload"]) > self.caps.S.PERSON_MAX_KG) & (np.array(L["base_v"]) > 0.005)) * h)

        def runs(mask):
            """[(t0, t1)] where mask holds (the log's 50 Hz samples)."""
            iv, t0 = [], None
            for t, f in zip(L["t"], mask):
                if f and t0 is None:
                    t0 = t
                elif not f and t0 is not None:
                    iv.append((round(t0, 2), round(t, 2))); t0 = None
            if t0 is not None:
                iv.append((round(t0, 2), round(L["t"][-1], 2)))
            return iv
        out["out_pws_iv"] = runs(L["out_pws"])
        out["base_fast_iv"] = runs(np.array(L["base_v"]) > self.caps.S.PERSON_V + 0.005)
        out["heavy_iv"] = runs(np.array(L["payload"]) > self.caps.S.PERSON_MAX_KG)
        return out

    def filmstrip(self, path, title, n=8, picks=None):
        from PIL import Image, ImageDraw
        fr = self.frames
        if not fr:
            return None
        if picks:
            sel = [f for f in fr if f[0] in picks] or fr
        else:
            sel = fr
        if len(sel) > n:
            sel = [sel[int(i)] for i in np.linspace(0, len(sel) - 1, n)]
        w, h = 320, 240
        cols = min(4, len(sel))
        rows = int(math.ceil(len(sel) / cols))
        sheet = Image.new("RGB", (cols * w, rows * h + 22), "white")
        dr = ImageDraw.Draw(sheet)
        dr.text((6, 4), title, fill=(0, 0, 0))
        for k, (lab, img) in enumerate(sel):
            im = Image.fromarray(img).resize((w, h))
            ImageDraw.Draw(im).text((6, 6), f"{k + 1}. {lab}", fill=(0, 0, 0))
            sheet.paste(im, ((k % cols) * w, 22 + (k // cols) * h))
        sheet.save(path, optimize=True)
        return path
