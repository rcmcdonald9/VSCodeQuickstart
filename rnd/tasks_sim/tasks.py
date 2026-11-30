"""The use-case scenarios (W23b). Each task: scene(rng, noisy) to furniture / objects / start pose; script(R, sc) runs it
on a Run (approach, reach, grasp, manipulate, place); check(R, sc) to (ok, why). Scripted motions only: a pass shows the
hardware and the supervisor rules allow the task, not that a policy can do it.

Noise (noisy=True, per trial): object position ±3 cm (uniform) and yaw ±10°, object mass ±20 %, friction ×0.75–1.1,
base start ±2 cm / ±2°, joint zero offsets σ 0.2° (unseen by the planner). Perception: the head camera measures the
object to σ 10 mm (ESTIMATE) before the approach, the wrist camera to σ 3 mm before the final descent (rnd/sim.py's
ESTIMATE).
"""
from __future__ import annotations

import math

import numpy as np

from . import robot as RB
from . import world as W
from .runner import PlanFail, kind_of

DOWN = (0.0, 0.0, -1.0)
G_ = 9.81
HEAD_SIGMA, WRIST_SIGMA = 0.010, 0.003
CLEAR = 0.006                      # the fixed jaw comes down / in 6 mm clear of the object; the moving jaw pushes it over
TIGHT = (0.006, 3.0, 5.0)          # IK tolerance (m, axis °, jaw °) while a rigid object is held in two hands


def U(rng, a, noisy):
    return float(rng.uniform(-a, a)) if noisy else 0.0


def F(rng, lo, hi, noisy):
    return float(rng.uniform(lo, hi)) if noisy else 1.0


def yaw_vec(deg):
    return np.array([math.cos(math.radians(deg)), math.sin(math.radians(deg)), 0.0])


class Task:
    key = name = ""
    hands = 1
    objects = ""          # one line for the report
    cam = dict(distance=2.6, azimuth=-60, elevation=-18, lookat=(0.4, 0.0, 0.6))
    timestep = 0.002
    allow_hand = ()
    tip_rule = 0.030
    human_s = None        # rough human time for the same scripted task (for the cycle-time comparison), ESTIMATE
    n_trials = 50

    def scene(self, rng, noisy):
        raise NotImplementedError

    def script(self, R, sc):
        raise NotImplementedError

    def check(self, R, sc):
        raise NotImplementedError


# ================================================================================================ R2d laundry basket
class Basket(Task):
    key, name, hands = "basket", "Laundry basket floor to bed (R2d, 9.07 kg)", 2
    objects = "basket 60 × 45 × 28 cm, 9.07 kg (contents COM 0.12 m under the handles), hand slots 130 × 35 mm, rim bar 12 × 30 mm"
    cam = dict(distance=3.0, azimuth=-55, elevation=-15, lookat=(0.5, 0.0, 0.45))
    human_s = 15.0
    BED_X = 2.2              # bed edge x (world); the robot drives +x 2 m... the basket goes onto the bed

    def scene(self, rng, noisy):
        mass = W.BASKET["mass"] * F(rng, 0.9, 1.1, noisy)              # ±10 % (R2d is a 20 lb basket)
        bx = 0.50 + U(rng, 0.02, noisy)                                 # basket centre (robot frame): ≥ 0.25 + 0.225 + 0.02 base clearance
        by = U(rng, 0.03, noisy)
        yaw = U(rng, 6.0, noisy)
        furn = W.bed("bed", self.BED_X, 0.0)
        objs = W.basket("basket", (bx, by, 0.0), yaw, mass=mass, mu=0.6 * F(rng, 0.8, 1.1, noisy))
        return dict(furn=furn, objs=objs, base0=(0.0, 0.0, 0.0), mass=mass, b0=(bx, by, yaw))

    def handle_targets(self, c, yaw_deg, z, inward=0.0, tilt=None):
        """Hand targets at the two bars of a basket centred at c (world), basket yaw; inward: extra offset toward the
        basket centre (the fixed jaw inside the wall). tilt (deg): fingertips forward along the bar (+basket x), which
        the hook tolerates (the foot stays under the straight bar) and which saves wrist flexion at high handles.
        rack1 (W28b): the D21 hook is a lip on the BACK of the fixed finger, so the hand's jaw axis points outward (toward
        the end wall): the fixed finger goes down inside the end wall, the lip out into the hand slot under the bar, the
        hook plate against the bar's inner face; the (closed) moving finger and the carriage stay inside the basket.
        TILT_OUT (deg, posture study (c)): the fingertips tilted toward the basket centre (the forearm outside the rim)."""
        B = W.BASKET
        tilt = self.tilt if tilt is None else tilt
        if RB.GRIPPER == "rack1" and inward > 0.0005:
            inward += self.lip_extra()               # W29a: the approach / release clearances behind the longer lip
        ex = np.array([math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg)), 0.0])
        ey = np.array([-math.sin(math.radians(yaw_deg)), math.cos(math.radians(yaw_deg)), 0.0])     # basket long axis
        a0 = math.sin(math.radians(tilt)) * ex + np.array([0, 0, -math.cos(math.radians(tilt))])
        out = {}
        for s, sg in (("r", -1), ("l", 1)):
            if RB.GRIPPER == "rack1":
                outw = sg * ey                                          # outward, toward this hand's end wall
                dj = -outw if self.GRIP_OUTSIDE else outw               # the jaw axis (hand +x, toward the lip)
                # the tilt along the bar goes the way that keeps the camera side of the hand (its −y: camera and cheeks,
                # which stand 4 mm past the hook plate) up: tilted the other way the right hand's cheek met the bar top
                # (the hook stopped 13 mm short of seating; found by the capture check)
                t_ = math.radians(tilt) * sg * (-1 if self.GRIP_OUTSIDE else 1)
                a0 = math.sin(t_) * ex + np.array([0, 0, -math.cos(t_)])
                ph = math.radians(self.TILT_OUT)
                a = a0 * math.cos(ph) - outw * math.sin(ph)             # fingertips toward the centre: forearm outside the rim
                a /= np.linalg.norm(a)
                xj = dj - (dj @ a) * a
                xj /= np.linalg.norm(xj)
                yb = B["L"] / 2 - B["bar_t"] / 2                        # the bar's centre line, from the basket centre
                p = np.array([c[0], c[1], 0]) + outw * yb - dj * inward  # inward: clearance away from the bar, behind the lip
                p[2] = z
                out[s] = dict(p=p, a=a, x=xj, off=(self.hook_face() + B["bar_t"] / 2, 0, self.lip_top_rel()), flip=False)   # the lip-top point
                continue
            yb = B["L"] / 2 - B["bar_t"]                                # the bar's inner face, from the centre
            p = np.array([c[0], c[1], 0]) + sg * ey * (yb - inward)
            p[2] = z
            out[s] = dict(p=p, a=a0, x=-sg * ey, off=(RB.FACE_X - B["bar_t"] / 2 - 0.0, 0, 0), flip=False)
        return out

    @staticmethod
    def hook_face():
        """rack1: hand x (m) of the hook plate's outer face, where the bar's inner face sits (finger back + 4 mm plate)."""
        G = RB.R1
        return (G["F"] + G["t"] + G["hook_plate"]) / 1000

    @staticmethod
    def lip_extra():
        """rack1 (W29a): the planner's approach and release offsets behind the lip (inward 0.012 m going down inside the end
        walls and re-seating, 0.014 m releasing) were sized for W25b's lip, 5 mm past the hook plate. The W29a lip (13.5 mm
        seat + 2.5 mm up-stand) reaches 16 mm past it, so they grow by the difference (0.011 m); otherwise the up-stand lands
        on the bar going down and catches it coming up."""
        G = RB.R1
        return max(0.0, (G["hook_proud"] - G["hook_plate"] - 5.0) / 1000)

    @staticmethod
    def lip_top_rel():
        """rack1: the hook lip's top relative to the grasp site along the hand axis (m; −3 mm with the W29a lip, −2 with W25b's): the handle targets place
        that point (under the bar's centre line), so a tilted hand still seats the lip."""
        lip_top = (RB.R1["z_tip"] + RB.R1["hook_above"] + RB.R1["hook_h"]) / 1000 + 0.040     # hand-body frame
        return lip_top - (-0.116)

    def z_seat(self):
        """Target height with the hook under the bar, 3 mm clear (pivot: the grasp site, the foot's top 12 mm under it;
        rack1: the lip-top point itself)."""
        B = W.BASKET
        if RB.GRIPPER == "rack1":
            return B["H"] - B["bar_h"] - 0.003
        return B["H"] - B["bar_h"] - 0.003 + 0.012

    def hook_load(self, R, side):
        """Vertical force (N) the basket puts on one hand (the sim's contact forces: what the planner's current-based load
        estimate stands for in the ramped capture check)."""
        import mujoco
        m, D = R.m, R.data
        bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "basket")
        f6 = np.zeros(6)
        fz = 0.0                                                     # vertical force on the hand
        for i in range(D.ncon):
            c = D.contact[i]
            b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            if b1 == bid and b2 in R.hand_bodies[side] or b2 == bid and b1 in R.hand_bodies[side]:
                mujoco.mj_contactForce(m, D, i, f6)
                fw = c.frame.reshape(3, 3).T @ f6[:3]                # the force on geom2 (the normal points geom1 → geom2)
                fz += fw[2] if b2 in R.hand_bodies[side] else -fw[2]
        return -fz                                                   # the basket pushes the hand down: report it positive

    def capture(self, R, c, yaw, z_seat, m):
        """Planner rule (W28b, option (a)): a ramped capture check before the 9 kg comes off the floor. The feed-forward goes
        ¼ → ½ → 1 of each hand's share while the hands rise 3 / 6 / 10 mm; at each step both hooks must carry ≥ half of
        their expected share (W25a's MC: 8 runs latched a tracking fault when the full weight arrived on a hook that was not
        seated). A failed step lowers the basket, re-measures it with the wrist cameras and re-seats once."""
        for attempt in (0, 1):
            ok = True
            for frac, dz in ((0.25, 0.003), (0.5, 0.006), (1.0, 0.010)):
                R.set_hold(frac * m / 2, frac * m / 2, payload=m, mode=self.MODE)
                R.line(f"capture check {frac:.2f} (+{dz * 1000:.0f} mm)", self.handle_targets(c, yaw, z_seat + dz, inward=self.PRELOAD), n=2, tol=TIGHT)
                R.wait(f"capture check {frac:.2f}: hook loads", 0.25)
                loads = {s: self.hook_load(R, s) for s in ("r", "l")}
                need = 0.5 * frac * m * G_ / 2 if frac < 1.0 else 0.5 * m * G_ / 2
                R.events.append((round(R.t, 2), f"capture {frac:.2f}: hook loads r {loads['r']:.0f} N, l {loads['l']:.0f} N (need ≥ {need:.0f})"))
                if min(loads.values()) < need:
                    ok = False
                    break
            if ok:
                return attempt
            R.line("capture failed: lower and unload", self.handle_targets(c, yaw, z_seat, inward=self.PRELOAD), n=2, tol=TIGHT)
            R.set_hold(0.0, 0.0, payload=m, mode=self.MODE)
            R.wait("the floor takes the weight", 0.3)
            if attempt:
                break
            R.line("hooks down to re-seat", self.handle_targets(c, yaw, z_seat - 0.012, inward=0.0), n=2, tol=TIGHT)
            R.line("hooks in to re-seat", self.handle_targets(c, yaw, z_seat - 0.012, inward=0.012), n=2, tol=TIGHT)
            c = R.measure(R.body_pos("basket"), WRIST_SIGMA)
            R.line("hooks out (re-seat)", self.handle_targets(c, yaw, z_seat - 0.012, inward=self.PRELOAD), n=3, tol=TIGHT)
            R.line("seat the hooks (re-seat)", self.handle_targets(c, yaw, z_seat, inward=self.PRELOAD), n=3, tol=TIGHT)
        raise PlanFail("grasp", "ramped capture check: a hook does not carry its share after one re-seat")

    def held(self, z_seat):
        """The carried basket as an obstacle for the arm links (hands excluded), placed from the two hand sites (rack1: the
        targets place the lip-top point, 3 mm under the site)."""
        B = W.BASKET
        z_site = z_seat - (self.lip_top_rel() if RB.GRIPPER == "rack1" and not self.TILT_OUT else 0.0)
        return dict(half=(B["W"] / 2, B["L"] / 2 - 0.02, B["H"] / 2), off=(0.0, 0.0, -z_site + B["H"] / 2), sides=("r", "l"))

    carry_z = 0.70           # handles while travelling (rnd/basket.py carry pose)
    MODE = "basket"          # sw/safety.py LOAD_MODES for the lift-off and the carry (z ≤ 0.85)
    SETDOWN_MODE = None      # option (a) (W28b): "basket_setdown" (x ≤ 0.50, base stopped) for the reach over the bed
    CAPTURE = False          # option (a): the ramped capture check (capture())
    FLOOR_BY_BED = False     # option (b): set the basket on the floor by the bed instead of on the bed
    ELBOWS_OUT = None        # option (c): both shoulder rolls ≥ this (deg, abduction: elbows out) while the basket is held
    TILT_OUT = 0.0           # option (c): fingertips tilted toward the basket centre (deg), the forearms outside the rim
    GRIP_OUTSIDE = False     # rack1 (W28b planner rule): the hand inside the end wall, the lip out through the hand slot under the
                             # bar (the hand axis 50 mm inboard of the bar's centre, |y| 0.244 m). True: the hand outside the wall,
                             # the lip in under the bar (|y| 0.344): the elbows gain nothing at the raise, and in the Monte Carlo
                             # the hands drifted apart over the carry and the bar walked off a 5 mm lip; inside, a drift apart
                             # presses the plates onto the bars (self-centring)
    PRELOAD = -0.006         # rack1: a guarded move: the hook plates planned 6 mm into the bars (the arms comply, kp 60), so both seat
    BX_GRASP = 0.50          # basket centre ahead of the base centre at the floor pick (front 2.5 cm clear; at 0.51–0.52 the
                             # hooks seat differently and the set-down jams: contact spike, basket left overhanging)
    PUSH = 0.0               # m the released hands travel to slide the basket onto the bed. Tried at 0.10–0.14 m and REJECTED:
                             # the hooks jam under the bar and the 9 kg basket on the mattress pushes back ≈ 300 N at hand
                             # height while lifting the hands ≈ 280 N: the robot would tip backwards (ZMP far outside)
    REACH_X = 0.45           # basket centre over the bed (the load box face)
    SOFT_LANDING = True      # planner rule (W25a): hand the weight to the mattress in steps (feed-forward 1 → ½ → 0)
    CARRY_X = 0.45           # basket centre while carrying (W23b 0.42: the elbows came within 10 mm of the rim; W25a 0.44; W28b
                             # rack1 0.45, the load box face: its hand sits 10 mm lower on the basket, at 0.44 the elbows came 9 mm close)
    Z_CLEAR = 0.025          # basket bottom over the mattress edge for the reach over the bed (m)
    RECENTRE = True          # W25a planner rules (False: W23b's open-loop script, for comparison)
    MEASURE_BED = True
    tilt = 0.0            # W28b (rack1 hook lip): hands vertical along the bar. W25a's 20° tilt (fingertips forward, to save wrist
                          # flexion at high handles) swings the lip ≈ 55 mm off the wrist-pitch axis (the wrist roll is ≈ 90°
                          # here): wrist pitch 3.2 N·m (> 3 rated) on the lift; vertical: 0.5 N·m

    def script(self, R, sc):
        B = W.BASKET
        # head camera: basket centre and yaw (σ 10 mm, 2°)
        bb = R.body_pos("basket")
        c = R.measure(bb, HEAD_SIGMA)
        yaw = sc["b0"][2] + (np.random.default_rng(1).normal(0, 2.0) if sc.get("noisy") else 0.0)
        if self.RECENTRE:
            # planner rule (W25a, $0): the holonomic base squares up to the basket (centre at BX_GRASP m ahead, yaw along it)
            # before reaching: a basket within ≈ 1 cm of the base front fouled the base when lifted (W23b MC: 12/50)
            rel = RB.to_robot(R.base, c)
            dyaw = math.radians(yaw) - R.base[2]
            if abs(rel[0] - self.BX_GRASP) > 0.005 or abs(rel[1]) > 0.005 or abs(dyaw) > math.radians(1.0):
                b_new = np.array([c[0] - self.BX_GRASP * math.cos(math.radians(yaw)), c[1] - self.BX_GRASP * math.sin(math.radians(yaw)), math.radians(yaw)])
                R.drive("square up to the basket", b_new)
                c = R.measure(R.body_pos("basket"), HEAD_SIGMA)
                rel_true = sc["b0"][2] - math.degrees(R.true_base()[2])                 # the basket's yaw relative to the base
                yaw = math.degrees(R.base[2]) + rel_true + (float(R.rng.normal(0, 2.0)) if sc.get("noisy") else 0.0)   # re-measured, σ 2°
        z_seat = self.z_seat()                                       # site with the hook top 3 mm under the bar
        rack1 = RB.GRIPPER == "rack1"
        if rack1:                                                    # hook-only carry: the moving fingers closed out of the way
            R.grip("close the jaws (hook-only carry)", ["r", "l"], True)
        R.goto("reach over the handles", targets=self.handle_targets(c, yaw, 0.42, inward=0.012), tol=TIGHT)
        c = R.measure(R.body_pos("basket"), WRIST_SIGMA)            # wrist cameras refine
        R.line("hands down inside the end walls", self.handle_targets(c, yaw, z_seat - 0.012, inward=0.012), n=8, tol=TIGHT)
        pre = self.PRELOAD if rack1 else 0.0
        R.line("hooks out under the bars", self.handle_targets(c, yaw, z_seat - 0.012, inward=pre), n=3, tol=TIGHT)
        R.line("seat the hooks", self.handle_targets(c, yaw, z_seat, inward=pre), n=3, tol=TIGHT)
        if not rack1:
            R.grip("close on the bars", ["r", "l"], True)
        m = sc["mass"] if sc.get("known_mass") else W.BASKET["mass"]
        if self.CAPTURE:
            sc["recaptures"] = self.capture(R, c, yaw, z_seat, m)
            z_seat += 0.010                                          # the capture ends 10 mm up
        else:
            R.set_hold(m / 2, m / 2, mode=self.MODE)                 # sw/safety.py LOAD_MODES["basket"]: hands to z ≤ 0.85
            R.wait("capture check (hook load)", 0.5)
        R.K.held = self.held(z_seat)
        pre = self.PRELOAD if rack1 else 0.0
        R.line("lift clear of the base", self.handle_targets(c, yaw, z_seat + 0.20, inward=pre), n=8, tol=TIGHT)
        rel = RB.to_robot(R.base, c)                                  # in the base frame (the base may have squared up)
        tg = self.handle_targets(RB.to_world(R.base, (self.CARRY_X, rel[1], 0.0)), yaw, 0.0, inward=pre)
        tg = {s: dict(t, p=np.array([t["p"][0], t["p"][1], self.carry_z])) for s, t in tg.items()}
        R.line("pull in to carry (walk into the load box)", tg, n=10, tol=TIGHT)
        # carry: SW-T8 locked cap 0.15 m/s (≤ 10 kg), A_LOAD 0.3 m/s², SW-T7 area clear
        if self.FLOOR_BY_BED:
            return self.floor_by_bed(R, sc, z_seat, pre)
        bed_target_x = self.BED_X - 0.27                             # base front 2 cm off the bed edge
        R.drive("carry to the bed", (bed_target_x - 0.45, 0.0, 0.0))
        if self.MEASURE_BED:
            # planner rule (W25a, $0): position on the bed edge the head camera sees (σ 10 mm), not on the map: the base's
            # own drift (σ 2 cm) left the basket overhanging the mattress edge > 6 cm in W23b's MC (19/50)
            edge = R.measure(np.array([self.BED_X, R.true_base()[1], 0.55]), HEAD_SIGMA)
            bed_target_x = float(edge[0]) - 0.27                     # base front 2 cm off the measured edge
        z_over = 0.55 + z_seat + self.Z_CLEAR                        # basket bottom Z_CLEAR over the mattress edge
        cb = RB.to_world(R.base, (0.42, 0.0, 0.0))
        tg = {s: dict(t, p=np.array([t["p"][0], t["p"][1], z_over])) for s, t in self.handle_targets(cb, 0.0, z_over, inward=pre).items()}
        if self.ELBOWS_OUT:                                          # option (c): shoulders abducted for the raise and the set-down
            R.K.roll_min = math.radians(self.ELBOWS_OUT)
            R.goto("elbows out (shoulders abducted)", targets=self.handle_targets(cb, 0.0, self.carry_z, inward=pre), flip=False, tol=TIGHT)
        R.line("raise over the bed height", tg, n=6, tol=TIGHT)
        R.drive("over the bed", (bed_target_x, 0.0, 0.0))
        m_ = sum(R.hold.values())
        if self.SETDOWN_MODE:
            # option (a) (W28b): the base has stopped; the set-down box (x ≤ 0.50, sw/safety.py LOAD_MODES, valid only with
            # the base stopped) is declared for the reach over the mattress
            R.set_hold(m_ / 2, m_ / 2, mode=self.SETDOWN_MODE)
        cb = RB.to_world(R.base, (self.REACH_X, 0.0, 0.0))           # the basket centre at the load box face
        tg = self.handle_targets(cb, 0.0, z_over, inward=pre)
        R.line("reach out over the bed", tg, n=4, tol=TIGHT)
        R.K.held["furniture"] = False                                  # the basket meets the mattress here
        mode = self.SETDOWN_MODE or self.MODE
        if self.SOFT_LANDING:
            # W23b lowered on the full 9 kg feed-forward 2 mm into the mattress: as the bed took the weight the arms pushed the
            # basket up into the hooks, a 0.2 s spike of ≈ 170 N up / 100 N back on the hands (dynamic ZMP outside the octagon)
            if RB.GRIPPER == "rack1":
                z_seat = self.z_seat()                               # the seat geometry (not the post-capture height)
                R.line("down to 4 cm over the mattress", self.handle_targets(cb, 0.0, 0.55 + z_seat + 0.040, inward=pre), n=3, tol=TIGHT)
                self.land(R, cb, 0.55 + z_seat, m_, mode, pre, "bed")
            else:
                R.line("down to the mattress", self.handle_targets(cb, 0.0, 0.55 + z_seat + 0.004, inward=pre), n=3, tol=TIGHT)
                R.set_hold(m_ / 4, m_ / 4, payload=m_, mode=mode)
                R.line("set down (half the weight on the bed)", self.handle_targets(cb, 0.0, 0.55 + z_seat - 0.002, inward=pre), n=3, tol=TIGHT)
                R.set_hold(0.0, 0.0, payload=m_, mode=mode)
                R.wait("the bed takes the weight", 0.4)
        else:
            R.line("set down", self.handle_targets(cb, 0.0, 0.55 + z_seat - 0.002, inward=pre), n=4, tol=TIGHT)
        self.unhook(R, cb, 0.55 + z_seat)

    def unhook(self, R, cb, z_seat):
        """Release: the weight is on the support; the hands go down off the bars, in, and up (pivot: open the jaws first)."""
        R.set_hold(0.0, 0.0)
        R.K.held = None
        R.K.roll_min = None
        if RB.GRIPPER != "rack1":
            R.grip("open", ["r", "l"], False)
        R.line("hooks down", self.handle_targets(cb, 0.0, z_seat - 0.015), n=3, payload=0.0)
        if self.PUSH:
            # planner rule (W25a): the load box stops the basket centre at 0.45 m, so it is set down overhanging the mattress
            # edge by ≈ 5 cm (more with the edge known to σ 1 cm); released, the hands slide it in: the fingers cross the
            # 130 mm hand slot (≈ 45 mm free) and push its far side (no load declared: the hands carry nothing)
            cb = cb + np.array([self.PUSH, 0.0, 0.0])
            R.line("push it onto the bed", self.handle_targets(cb, 0.0, 0.55 + z_seat - 0.015), n=8, payload=0.0)
            cb = cb - np.array([0.055, 0.0, 0.0])                    # the basket moved by the push less the free travel (≈ 55 mm)
        R.line("hooks in", self.handle_targets(cb, 0.0, z_seat - 0.015, inward=0.014), n=3, payload=0.0)
        R.line("hands up", self.handle_targets(cb, 0.0, z_seat + 0.12, inward=0.014), n=6, payload=0.0)
        R.K.placed = R.K.lift_min = None                              # W46a: the hands are out of the basket

    FLOOR_GAP = 0.06         # option (b): the basket's far side this far from the bed's edge (m), measured by the head camera (3 cm:
                             # the basket swings ≈ 2 cm out while lowered and caught the bed's side in the Monte Carlo)

    def floor_by_bed(self, R, sc, z_seat, pre):
        """Option (b) (W28b): the fallback task definition: carry to the bed and set the basket down on the floor in front of
        it (its far side FLOOR_GAP from the bed edge), the reverse of the floor pick. Carried at x 0.44 (LOAD_WS) the basket
        overlaps the base front by ≈ 3 cm on the floor, so it is pushed back out to the pick's 0.50 m first: that needs the
        base-stopped set-down box (a)."""
        B = W.BASKET
        x_set = self.REACH_X - 0.004 if self.SETDOWN_MODE else self.CARRY_X   # 4 mm inside the box face (tracking, noise)
        far = x_set + B["W"] / 2                                     # basket far side ahead of the base centre at the set-down
        R.drive("carry to the bed", (self.BED_X - self.FLOOR_GAP - far - 0.10, 0.0, 0.0))
        edge = R.measure(np.array([self.BED_X, R.true_base()[1], 0.55]), HEAD_SIGMA)
        R.drive("stop in front of the bed", (float(edge[0]) - self.FLOOR_GAP - far, 0.0, 0.0))
        m_ = sum(R.hold.values())
        mode = self.SETDOWN_MODE or self.MODE
        c0 = RB.to_world(R.base, (self.CARRY_X, 0.0, 0.0))
        R.line("lower to 0.60 m", self.handle_targets(c0, 0.0, 0.60, inward=pre), n=4, tol=TIGHT)
        if self.SETDOWN_MODE:                                        # base stopped: the set-down box (x ≤ 0.50)
            R.set_hold(m_ / 2, m_ / 2, mode=mode)
            R.line("out to the set-down x", self.handle_targets(RB.to_world(R.base, (x_set, 0.0, 0.0)), 0.0, 0.60, inward=pre), n=4, tol=TIGHT)
        cb = RB.to_world(R.base, (x_set, 0.0, 0.0))
        R.K.held["furniture"] = False
        z0 = self.z_seat()                                           # the seat geometry (not the post-capture height)
        if self.SETDOWN_ELBOWS:
            self.elbows_over_rim(R, cb, z0, pre)
        R.line("lower to 4 cm over the floor", self.handle_targets(cb, 0.0, z0 + 0.040, inward=pre), n=10, tol=TIGHT)
        self.land(R, cb, z0, m_, mode, pre, "floor")
        sc["floor_goal"] = float(edge[0])
        self.unhook(R, cb, z0)

    SETDOWN_ELBOWS = True    # W46a planner rule (below)
    SWING_X = 0.020          # m: how far the basket may sit off the hands along the bars at the set-down (the hooks slide on the
                             # bar: in the W45a Monte Carlo it landed up to 11 mm nearer the robot than the hands, and the
                             # base's own placement adds σ ≈ 5 mm); the near and far walls are modelled this much wider

    def placed_walls(self, cb, yaw_deg, swing=None):
        """W46a: the basket being set down as its four walls (world boxes), not the held box: the held box is 20 mm short at
        each end (so the forearms can reach the bars inside the end walls) and stops at the hands' line, which is where the
        upper arms pass over the near corners. The near / far walls are widened by the swing along the bars."""
        B = W.BASKET
        a = self.SWING_X if swing is None else swing
        yw = math.radians(yaw_deg)
        ex, ey = np.array([math.cos(yw), math.sin(yw), 0.0]), np.array([-math.sin(yw), math.cos(yw), 0.0])
        c0 = np.array([cb[0], cb[1], 0.0])
        H, w = B["H"], B["wall"]
        out = []
        for sx in (-1, 1):                                           # near / far long walls, widened by the swing
            c = c0 + ex * sx * (B["W"] / 2 - w / 2 + a / 2) + np.array([0, 0, H / 2])
            out.append((c, np.array([w / 2 + a / 2, B["L"] / 2, H / 2]), yw))
        for sy in (-1, 1):                                           # end walls (with the bar on top), spanning the swing
            c = c0 + ey * sy * (B["L"] / 2 - w / 2) + np.array([0, 0, H / 2])
            out.append((c, np.array([B["W"] / 2 + a, w / 2, H / 2]), yw))
        return out

    def elbows_over_rim(self, R, cb, z0, pre):
        """Planner rule (W46a, $0): before the basket goes down by the bed, the planner models it as its walls at the set-down
        place (placed_walls, the arm links ≥ 10 mm clear, hands and base excluded) and raises the lift's lower bound until
        every set-down and release pose (4 cm over the floor, set down, hooks down, hooks in) has an IK solution clear of
        them. The hand poses are fixed by the bars; the lift is the arms' one free coordinate, and each 25 mm of lift moves the
        upper arms ≈ 20 mm off the near corners. W45a's seed 1035: the lift sank to 0.59 m, the upper arms 10–17 mm over the
        near corners nominally, and with the basket 11 mm nearer than planned the right upper arm pressed on the corner at
        ≈ 160 N for 0.5 s in 'hooks down' / 'hooks in' (ZMP 86 mm outside the diamond)."""
        K = R.K
        K.placed = self.placed_walls(cb, 0.0)
        poses = [self.handle_targets(cb, 0.0, z0 + 0.040, inward=pre), self.handle_targets(cb, 0.0, z0 - 0.002, inward=pre),
                 self.handle_targets(cb, 0.0, z0 - 0.015), self.handle_targets(cb, 0.0, z0 - 0.015, inward=0.014)]
        K.set_base(R.base)
        q = R.q.copy()
        found = None
        for lift in np.arange(max(0.45, float(K.lo[0])), float(K.hi[0]) - 0.005, 0.01):   # the lowest lift that clears
            ok = True
            for tg in poses:
                q0 = q.copy(); q0[0] = lift
                qs, _ = K._solve(tg, q0, free=list(range(1, 13)), seeds=False)
                if qs is None:
                    ok = False
                    break
                q = qs
            if ok:
                found = float(lift)
                break
        if found is None:
            raise PlanFail("arm–load collision", "no lift keeps the arms 10 mm clear of the basket's walls at the set-down")
        K.lift_min = found
        R.events.append((round(R.t, 2), f"set-down: lift held ≥ {found:.2f} m (elbows clear of the basket's walls)"))

    def land(self, R, cb, z_seat, m_, mode, pre, what):
        """Planner rule (W28b): a guarded landing. From 4 cm over the support the hands go down in 6 mm steps on the full feed-forward until the hook
        loads fall under 60 % of their share (the support has the basket: the current-based load estimate the capture check
        uses) or a hand stops 6 mm above its command (the support holds it up: the joint error), then the feed-forward
        drops to ¼ and to 0 over the next 6 mm. W25a lowered to 4 mm over the support on the full
        feed-forward: in noisy trials the basket landed early and the unloaded arms rose against kp 60 (pitch 28°: a fault)."""
        z = z_seat + 0.040
        share = m_ * G_ / 2
        for k in range(14):
            loads = [self.hook_load(R, s) for s in ("r", "l")]
            lag = max(float(R.data.site_xpos[R.site[s]][2] - R.hand(s)[0][2]) for s in ("r", "l"))   # the hands held up: touched
            if min(loads) < 0.6 * share or lag > 0.006:
                break
            z -= 0.006
            R.line(f"guarded landing on the {what} ({k + 1})", self.handle_targets(cb, 0.0, z, inward=pre), n=1, tol=TIGHT)
        R.events.append((round(R.t, 2), f"landing on the {what}: hook loads {loads[0]:.0f} / {loads[1]:.0f} N, hands {lag * 1000:.0f} mm over the command at {(z - z_seat) * 1000:+.0f} mm"))
        R.set_hold(m_ / 8, m_ / 8, payload=m_, mode=mode)
        R.line(f"set down on the {what} (¼ feed-forward)", self.handle_targets(cb, 0.0, z - 0.003, inward=pre), n=2, tol=TIGHT)
        R.set_hold(0.0, 0.0, payload=m_, mode=mode)
        R.line(f"set down on the {what}", self.handle_targets(cb, 0.0, min(z - 0.006, z_seat - 0.002), inward=pre), n=2, tol=TIGHT)
        R.wait(f"the {what} takes the weight", 0.4)

    def check(self, R, sc):
        p = R.body_pos("basket")
        import mujoco
        bid = mujoco.mj_name2id(R.m, mujoco.mjtObj.mjOBJ_BODY, "basket")
        up = R.data.xmat[bid].reshape(3, 3)[2, 2]
        if self.FLOOR_BY_BED:
            far = p[0] + W.BASKET["W"] / 2
            ok = abs(p[2]) < 0.02 and up > 0.97 and self.BED_X - 0.10 < far < self.BED_X + 0.002 and abs(p[1]) < 0.15
            return ok, ("" if ok else f"basket ended at {np.round(p, 3).tolist()} (far side {(far - self.BED_X) * 100:+.1f} cm from the bed, "
                                      f"tilt {math.degrees(math.acos(min(1, up))):.0f}°)")
        on_bed = p[0] - W.BASKET["W"] / 2 > self.BED_X - 0.06 and abs(p[2] - 0.55) < 0.03 and up > 0.97
        return on_bed, ("" if on_bed else f"basket ended at {np.round(p, 3).tolist()} (tilt {math.degrees(math.acos(min(1, up))):.0f}°)")


def hook_foot():
    """True when the pivot model's D21 hook foot is under the fixed fingertip (W23b / W25a); rack1 has no foot (its hook is
    a lip on the back of the fixed finger)."""
    return RB.GRIPPER == "pivot" and RB.HOOK_FITTED


def side_grasp(p, w, axis=(1.0, 0.0, 0.0), jaw=(0.0, 1.0, 0.0)):
    """Hand target for a side grasp of an object of width w (across the jaws) centred at p: the object touches the fixed
    jaw face, so its centre is at hand x = FACE_X − w/2 (the fixed face comes in CLEAR off it, the moving finger sweeps it
    over: rack1's touch-then-close)."""
    c = CLEAR + (RB.FACE_X - RB.HOOK["x"][0] if hook_foot() else 0.0)      # with the D21 hook the foot (9 mm proud) must pass the object too
    return dict(p=np.asarray(p, float), a=np.asarray(axis, float), x=np.asarray(jaw, float), off=(RB.FACE_X - w / 2 - c, 0, 0))


def preopen(R, sides, w, name="open the jaw to the object"):
    """rack1 (W28b): open each jaw to the object's width + 40 mm before the approach (hand_sim's rule), so the moving
    finger does not sweep 110 mm past it; the planner models the finger there."""
    if RB.GRIPPER == "rack1":
        R.grip(name, list(sides), False, width=w)


def sidestep(R, side="r"):
    """After opening: move the hand 12 mm toward its fixed-jaw side so the D21 hook foot (9 mm proud of the fixed face at
    the fingertip) clears the object before the hand withdraws (it would drag the object otherwise). A planner rule ($0)."""
    if not hook_foot():
        return
    p, a, x, Rm = R.hand(side)
    R.line("sidestep (clear the hook foot)", {side: dict(p=p + 0.012 * x, a=a, x=x)}, n=2)


def tuck_q(lift=0.80, k=3):
    """Travel park: the arms pitched back, hands inside the base footprint (twin.TUCKS[3], sim.py idle-arm park)."""
    from .. import twin
    return RB.rest_q(lift, twin.TUCKS[k])


# ======================================================================================================== fetch
class Fetch(Task):
    key, name = "fetch", "Fetch: slim can, table to counter"
    objects = "250 ml slim can Ø53 × 135 mm, 0.28 kg, on a 0.75 m table; placed on a 0.90 m counter 1.6 m away (turn 180°). Variant: 355 ml can Ø66"
    cam = dict(distance=2.4, azimuth=-70, elevation=-15, lookat=(0.35, -0.1, 0.75))
    human_s = 8.0
    W_OBJ, H_OBJ, M_OBJ = 0.040, 0.110, 0.25

    def scene(self, rng, noisy):
        cx, cy = 1.05 + U(rng, 0.03, noisy), -0.20 + U(rng, 0.03, noisy)
        furn = W.table("table", 1.30, 0.0) + W.counter("counter", -1.20, 0.0, facing=1)
        objs = W.obj_cyl("obj", (cx, cy, 0.75 + self.H_OBJ / 2 + 0.001), self.W_OBJ / 2, self.H_OBJ, self.M_OBJ * F(rng, 0.8, 1.2, noisy),
                         mu=0.8 * F(rng, 0.75, 1.1, noisy))
        return dict(furn=furn, objs=objs, base0=(0.0, 0.0, 0.0), goal_rel=(0.38, -0.20), q0=tuck_q(0.95))

    GRASP_TILT = 45.0        # hand axis from vertical (deg): 45 = D4b's forward-down grasp
    GRASP_DZ = 0.030         # grasp point on the object's axis, below its top (m)
    TRANSFER_CLEAR = 0.015   # W46a: furniture clearance (m) for the raise to the carry pose

    def g45(self, R, p_world, base=None, tilt=None):
        """45° grasp (D4b: counters are reached top-down or at 45°): hand pointing forward-down in the robot's x–z plane,
        jaws across the object (robot y), on the object's axis GRASP_DZ under its top."""
        b = R.base if base is None else base
        t = math.radians(self.GRASP_TILT if tilt is None else tilt)
        a = math.sin(t) * RB.rot_world(b, (1, 0, 0)) + np.array([0, 0, -math.cos(t)])
        return side_grasp(p_world, self.W_OBJ, a, RB.rot_world(b, (0, 1, 0)))

    def script(self, R, sc):
        p0 = R.measure(R.body_pos("obj"), HEAD_SIGMA)                 # head camera from the start pose
        R.transit = True                                               # SW-T2 transit release: empty hands, arms parked
        R.drive("drive to the table", (p0[0] - 0.55, p0[1] + 0.20, 0.0))
        R.transit = False                                              # casters re-lock before manipulating
        zg = 0.75 + self.H_OBJ - self.GRASP_DZ

        def reach():
            p = R.measure(R.body_pos("obj"), HEAD_SIGMA)
            R.approach("reach", self.g45(R, (p[0], p[1], zg)), back=0.10 * self.g45(R, p)["a"], go_in=False)
        preopen(R, "r", self.W_OBJ)
        R.retry_from_base("reach", reach)
        p = R.measure(R.body_pos("obj"), WRIST_SIGMA)
        R.line("approach", {"r": self.g45(R, (p[0], p[1], zg))}, n=6)
        R.grip("close", ["r"], True, width=self.W_OBJ)
        R.set_hold(self.M_OBJ)
        R.line("lift", {"r": self.g45(R, (p[0], p[1], zg + 0.06))}, n=4)
        R.hold_object("r", (p[0], p[1], 0.75 + self.H_OBJ / 2 + 0.06), (self.W_OBJ / 2, self.W_OBJ / 2, self.H_OBJ / 2))   # W25a: checked on every path
        R.line_or_goto("withdraw", {"r": self.g45(R, (p[0] - 0.12, p[1], zg + 0.10))}, n=6)
        # W46a planner rule ($0): this transfer swings the upper arm back past the table's edge; it is planned 15 mm clear of the
        # furniture (the head camera's fix is σ 10 mm), not 4: the D20 upper arm (W35a hulls) met the table top on the way at
        # 4 mm planned in 4/100 fetch trials (≈ 70 N, the shoulder pitch 27° behind: a latched fault)
        fc = R.K.set_furn_clear(self.TRANSFER_CLEAR)
        try:
            R.goto("raise to carry (over counter height)", targets={"r": self.g45(R, RB.to_world(R.base, (0.36, -0.22, 1.05)))}, flip=False)
        finally:
            R.K.set_furn_clear(fc)
        goal_base = (-1.20 + 0.30, 0.0, math.pi)                     # base front 5 cm off the counter
        gx, gy = sc["goal_rel"]
        R.drive("carry to the counter (turn 180°)", goal_base)
        zp = 0.90 + self.H_OBJ - self.GRASP_DZ + 0.004
        b_place = R.base.copy()
        p_place = RB.to_world(R.base, (gx, gy, zp))                   # the place on the counter, fixed in the world

        def place():
            # W46a planner rule ($0): the place pose is checked before the approach, and the base backs off 2–4 cm when it
            # does not plan: the D20 upper arm (W35a hulls) clips the counter's top edge at this reach in 5/50 trials
            tg = self.g45(R, p_place)
            R.K.held["furniture"] = False                              # the can stands on the counter in this pose
            try:
                R.ik({"r": tg}, flip=False)
            finally:
                R.K.held["furniture"] = True
            R.approach("over the counter", dict(tg, p=tg["p"] + np.array([0, 0, 0.05])), back=0.10 * tg["a"], go_in=True)
            return tg
        tg = R.retry_from_base("over the counter", place, offsets=((0.0, 0.0), (-0.02, 0.0), (-0.04, 0.0), (-0.02, 0.03), (-0.02, -0.03)))
        R.K.held["furniture"] = False                                  # the can meets the counter here
        R.line("set down", {"r": tg}, n=4)
        R.set_hold(0.0)
        R.grip("release", ["r"], False, width=self.W_OBJ)
        R.release_object()
        sidestep(R)
        R.line("back off", {"r": dict(tg, p=tg["p"] - 0.10 * tg["a"])}, n=5)
        sc["goal"] = RB.to_world(b_place, (gx, gy, 0.90 + self.H_OBJ / 2))

    def check(self, R, sc):
        import mujoco
        p = R.body_pos("obj")
        bid = mujoco.mj_name2id(R.m, mujoco.mjtObj.mjOBJ_BODY, "obj")
        up = abs(R.data.xmat[bid].reshape(3, 3)[2, 2])
        g = sc.get("goal")
        ok = g is not None and np.linalg.norm(p[:2] - g[:2]) < 0.04 and abs(p[2] - g[2]) < 0.015 and up > 0.95
        return ok, "" if ok else f"can at {np.round(p, 3).tolist()} (upright {up:.2f})"


# ================================================================================================= floor pickup
class Floor(Task):
    key, name = "floor", "Floor pickup (tidy): TV remote to toy bin"
    objects = "TV remote 180 × 45 × 22 mm, 0.15 kg, lying on the floor (any heading); toy bin 40 × 30 × 30 cm"
    cam = dict(distance=2.2, azimuth=-70, elevation=-25, lookat=(0.40, -0.15, 0.25))
    allow_hand = ("r",)            # the fingertips / hook may touch the floor
    human_s = 5.0
    DIM, M_OBJ = (0.180, 0.045, 0.022), 0.15

    def scene(self, rng, noisy):
        ox, oy = 0.95 + U(rng, 0.03, noisy), -0.10 + U(rng, 0.03, noisy)
        yaw = 20.0 + (float(rng.uniform(-60, 60)) if noisy else 0.0)
        bx, by = 0.80, -0.46
        bin_ = "".join([W.box("bin_floor", (bx, by, 0.004), (0.20, 0.15, 0.004), ".2 .6 .3 1"),
                        W.box("bin_w1", (bx + 0.198, by, 0.15), (0.003, 0.15, 0.15), ".2 .6 .3 1"),
                        W.box("bin_w2", (bx - 0.198, by, 0.15), (0.003, 0.15, 0.15), ".2 .6 .3 1"),
                        W.box("bin_w3", (bx, by + 0.148, 0.15), (0.20, 0.003, 0.15), ".2 .6 .3 1"),
                        W.box("bin_w4", (bx, by - 0.148, 0.15), (0.20, 0.003, 0.15), ".2 .6 .3 1")])
        objs = W.obj_box("obj", (ox, oy, self.DIM[2] / 2 + 0.001), self.DIM, self.M_OBJ * F(rng, 0.8, 1.2, noisy), rgba=".15 .15 .18 1",
                         mu=0.7 * F(rng, 0.75, 1.1, noisy), euler=(0, 0, yaw))
        return dict(furn=bin_, objs=objs, base0=(0.0, 0.0, 0.0), yaw=yaw, bin=(bx, by), q0=tuck_q(0.70, 2))   # arms parked up (TUCKS[2]): a low lift does not fold them into the base

    def target(self, p, yaw_deg, z):
        """Top-down, jaws across the remote's width. With the D21 hook the 22 mm-tall remote cannot sit against the fixed
        fin-ray (the hook foot under the fingertip would land on it): it is clamped between the hook foot's end face
        (x = 12 mm) and the moving jaw, hook foot 2 mm off the floor."""
        jaw = (math.cos(math.radians(yaw_deg + 90)), math.sin(math.radians(yaw_deg + 90)), 0.0)
        xc = (RB.HOOK["x"][0] if hook_foot() else RB.FACE_X) - self.DIM[1] / 2 - CLEAR
        a = np.array(DOWN)
        if self.TILT:                                        # tilted along the remote's long axis, fingertips away from the robot
            lg = np.array([math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg)), 0.0])
            lg = lg if lg[0] >= 0 else -lg
            a = math.sin(math.radians(self.TILT)) * lg + math.cos(math.radians(self.TILT)) * a
        return dict(p=np.asarray(p, float) + np.array([0, 0, 0]), a=a, x=np.asarray(jaw), off=(xc, 0, 0)), z

    TILT = 0.0     # floor grasp tilt (deg): 0 = top-down; the variant "45" tilts it along the object

    def script(self, R, sc):
        p0 = R.measure(R.body_pos("obj"), HEAD_SIGMA)
        R.transit = True
        R.drive("drive to the remote", (p0[0] - 0.56, p0[1] + 0.15, 0.0))
        R.transit = False
        p = R.measure(R.body_pos("obj"), HEAD_SIGMA)
        yaw = sc["yaw"] + (float(R.rng.normal(0, 3.0)) if R.noise else 0.0)
        z_site = 0.002 - RB.tip_z() - 0.116                  # the lowest finger point 2 mm off the floor (rack1: the 2 mm tips)
        if self.TILT:                                        # tilted: the lowest finger corner sets the height
            tb = -RB.tip_z() - 0.116
            z_site = 0.002 + tb * math.cos(math.radians(self.TILT)) + RB.finger_half_w() * math.sin(math.radians(self.TILT))
        z_site = max(z_site, 0.0)
        t, _ = self.target((p[0], p[1], z_site), yaw, 0)
        # the holonomic base re-positions if the top-down floor reach fails from here (a planner rule, $0)
        last = None
        for k, (dx, dy) in enumerate(((0, 0), (0.04, 0), (-0.04, 0), (0, 0.05), (0, -0.05), (0.06, 0.05))):
            try:
                if k:
                    R.drive(f"re-position the base ({k})", (p[0] - 0.56 + dx, p[1] + 0.15 + dy, 0.0))
                R.approach("reach above", t, back=(0, 0, -0.12), n=8, go_in=False)
                last = None
                break
            except PlanFail as e:
                last = e
        if last is not None:
            raise last

        preopen(R, "r", self.DIM[1])
        p = R.measure(R.body_pos("obj"), WRIST_SIGMA)
        t, _ = self.target((p[0], p[1], z_site), yaw, 0)
        try:
            R.line("descend", {"r": t}, n=8)
        except PlanFail:                                     # the corrected target is off this IK branch: re-plan the approach
            R.approach("re-plan the descent", t, back=(0, 0, -0.12), n=8, go_in=True)
        R.grip("close", ["r"], True, width=self.DIM[1])
        R.set_hold(self.M_OBJ)
        t, _ = self.target((p[0], p[1], 0.30), yaw, 0)
        R.line("lift", {"r": t}, n=8)
        Rr = np.array([[math.cos(math.radians(yaw)), -math.sin(math.radians(yaw)), 0], [math.sin(math.radians(yaw)), math.cos(math.radians(yaw)), 0], [0, 0, 1]])
        R.hold_object("r", (p[0], p[1], 0.30 - (z_site - self.DIM[2] / 2)), np.array(self.DIM) / 2, Rr)   # W25a: vs the bin walls
        bx, by = sc["bin"]
        t, _ = self.target((bx, by, 0.48), yaw, 0)
        R.goto("over the bin", targets={"r": dict(t, x=None)})
        R.set_hold(0.0)
        R.grip("drop", ["r"], False)
        R.release_object()
        R.wait("settle", 0.8)
        R.goto("tuck", q=tuck_q(0.8))

    def check(self, R, sc):
        p = R.body_pos("obj")
        bx, by = sc["bin"]
        ok = abs(p[0] - bx) < 0.19 and abs(p[1] - by) < 0.14 and p[2] < 0.10
        return ok, "" if ok else f"remote at {np.round(p, 3).tolist()}"


# ============================================================================================ kitchen / dishwasher
class Kitchen(Task):
    key, name = "kitchen", "Kitchen: dinner plate, dish rack to dishwasher lower rack"
    objects = "dinner plate Ø270 × 15 mm, 0.55 kg, standing in a counter-top dish rack (0.90 m); 24\" dishwasher, door open, lower rack out"
    cam = dict(distance=2.4, azimuth=-120, elevation=-20, lookat=(0.40, 0.0, 0.55))
    human_s = 6.0
    R_PL, T_PL, M_PL = 0.135, 0.015, 0.55
    TILT = 45.0
    place_x = 0.50           # plate centre in the rack, robot frame (deeper keeps the elbow above the rack front)

    def scene(self, rng, noisy):
        face = 1.0
        dw, slots = W.dishwasher("dw", face, 0.0)
        furn = W.counter("counter", face, 1.20, ly=1.2, facing=-1) + dw + W.box("dw_top", (face + 0.30, 0.0, 0.88), (0.30, 0.31, 0.02), ".75 .75 .72 1")
        # counter-top dish rack: a base and tine rows along x (the plate stands in the x–z plane)
        ry = 1.20
        rack = [W.box("drk_base", (face + 0.11, ry, 0.905), (0.10, 0.12, 0.005), ".8 .8 .85 1")]
        for k, dy in enumerate((-0.016, 0.016)):
            for xi in range(3):
                x = face + 0.03 + xi * 0.08
                rack.append(f'<geom name="drk_t{k}{xi}" type="capsule" fromto="{x:.3f} {ry + dy:.4f} 0.91 {x:.3f} {ry + dy:.4f} 1.00" size="0.002" rgba=".6 .6 .65 1" {W.FURN}/>')
        furn += "".join(rack)
        px = face + 0.11 + U(rng, 0.01, noisy)
        objs = W.obj_cyl("plate", (px, ry + U(rng, 0.004, noisy), 0.91 + self.R_PL + 0.002), self.R_PL, self.T_PL, self.M_PL * F(rng, 0.85, 1.15, noisy),
                         rgba=".95 .95 .97 1", mu=0.6 * F(rng, 0.75, 1.1, noisy), euler=(90, 0, 0))
        slot = min(slots, key=lambda y: abs(y - 0.0))
        return dict(furn=furn, objs=objs, base0=(face - 0.27 - 0.40, ry, 0.0), slot=slot, face=face, rack_z=0.215, q0=tuck_q(1.05, 3))

    PLACE_TILT = 0.0         # planner rule (W25a): the plate goes into the rack hand straight down (the plate turns in its
                             # own plane, a disc): at 45° (W23b) the upper arm met the rack front
    DW_BASE = (0.0, 0.0)     # base offset at the dishwasher (robot frame, m) from behind the door's end

    def grasp(self, c, base, rel=False, tilt=None):
        """45° pinch of the plate's top-near rim: hand pointing forward-down in the plate plane, jaws across the 15 mm."""
        t = math.radians(self.TILT if tilt is None else tilt)
        ex = RB.rot_world(base, (1, 0, 0)); ey = RB.rot_world(base, (0, 1, 0))
        a = math.sin(t) * ex + np.array([0, 0, -math.cos(t)])
        p = np.asarray(c, float) - (self.R_PL - 0.025) * a                  # 25 mm inside the rim, on the line to the centre
        return dict(p=p, a=a, x=ey, off=(RB.FACE_X - self.T_PL / 2 - CLEAR, 0, 0))

    def script(self, R, sc):
        c0 = R.body_pos("plate")
        R.transit = True
        R.goto("arms up", q=tuck_q(1.05, 2))
        R.drive("drive to the dish rack", (c0[0] - 0.56, c0[1] + 0.15, 0.0))
        R.transit = False
        c = R.measure(R.body_pos("plate"), HEAD_SIGMA)
        g = self.grasp(c, R.base)
        preopen(R, "r", self.T_PL)
        R.approach("reach the rim", g, back=0.08 * g["a"], go_in=False)
        c = R.measure(R.body_pos("plate"), WRIST_SIGMA)
        g = self.grasp(c, R.base)
        R.line("approach the rim", {"r": g}, n=6)
        R.grip("pinch the rim", ["r"], True, width=self.T_PL)
        R.set_hold(self.M_PL)
        R.line("lift out of the rack", {"r": dict(g, p=g["p"] + np.array([0, 0, 0.14]))}, n=8)
        # W25a: the plate on every path check. W45a: as the disc it is (axis along y, the plate stands in the x–z plane), not
        # its inscribed square (W25a), which left the outer 40 mm of the rim unchecked: on the transfer to the slot the
        # plate's rim scraped the dishwasher top and tub (≤ 50 N chatter on the hand, the run's worst ZMP sample)
        R.hold_object("r", c + np.array([0, 0, 0.14]), (self.R_PL, self.R_PL, self.T_PL / 2),
                      R_world=np.array([[1.0, 0, 0], [0, 0, 1], [0, -1, 0]]), shape="cyl")
        R.line("withdraw", {"r": dict(g, p=g["p"] + np.array([-0.15, 0, 0.14]))}, n=6)
        # the open door reaches 0.55 m out at 0.20 m: the base stays behind it (front edge at the door's end)
        bdw = (sc["face"] - 0.55 - 0.26 + self.DW_BASE[0], sc["slot"] + 0.10 + self.DW_BASE[1], 0.0)
        R.drive("back off the counter", (bdw[0], R.base[1], 0.0))
        R.drive("carry to the dishwasher", bdw)
        rack_z = sc["rack_z"]
        cz = rack_z + 0.006 + self.R_PL
        cx = RB.to_world(R.base, (self.place_x, 0, 0))[0]
        tgt = np.array([cx, sc["slot"], cz])
        pt = self.PLACE_TILT
        plan = {}

        def slot():
            """Plan the slot pose and the 156 mm line above it from this base (the plate unchecked against the tines it
            goes between), then the transfer down to the line's top with the plate checked against the dishwasher.
            Planner rule (W25a): when it does not plan, the base re-positions (retry_from_base)."""
            R.K.held["furniture"] = False
            cx_ = RB.to_world(R.base, (self.place_x, 0, 0))[0]
            tg_ = np.array([cx_, sc["slot"], cz])
            gs = self.grasp(tg_ + np.array([0, 0, 0.004]), R.base, tilt=pt)
            qg = R.ik({"r": gs}, flip=False)
            pre = dict(gs, p=gs["p"] + np.array([0, 0, 0.156]))
            R.K.set_base(R.base)
            qs, info = R.K.line({"r": gs}, {"r": pre}, qg, n=10)
            if not info.get("ok"):
                raise PlanFail(kind_of(info.get("why", "")), f"'over the slot' (approach line, planned backwards from the slot): {info.get('why', '')}")
            R.K.held["furniture"] = True                               # the transfer down to 156 mm over the slot: plate checked
            R.goto("over the slot: pre-grasp", q=qs[-1])
            plan["tgt"] = tg_
        R.retry_from_base("over the slot", slot, offsets=((0, 0), (0.04, 0), (0, 0.04), (0, -0.04), (0.04, 0.04), (0.04, -0.04)))
        tgt = plan["tgt"]
        R.K.held["furniture"] = False
        R.line("lower into the slot", {"r": self.grasp(tgt + np.array([0, 0, 0.004]), R.base, tilt=pt)}, n=10)
        R.set_hold(0.0)
        R.grip("release", ["r"], False, width=self.T_PL)
        R.release_object()
        sidestep(R)
        g = self.grasp(tgt, R.base, tilt=pt)
        R.line("back out", {"r": dict(g, p=g["p"] - 0.10 * g["a"])}, n=5)
        sc["goal"] = tgt

    def check(self, R, sc):
        import mujoco
        p = R.body_pos("plate")
        bid = mujoco.mj_name2id(R.m, mujoco.mjtObj.mjOBJ_BODY, "plate")
        n = R.data.xmat[bid].reshape(3, 3)[:, 2]                       # plate normal (cylinder axis)
        g = sc.get("goal")
        ok = g is not None and abs(p[1] - g[1]) < 0.02 and abs(p[2] - g[2]) < 0.02 and abs(n[1]) > 0.85 and p[0] > sc["face"] - 0.53
        return ok, "" if ok else f"plate at {np.round(p, 3).tolist()}, normal {np.round(n, 2).tolist()}"


# ================================================================================================== high shelf
class Shelf(Task):
    key, name = "shelf", "High shelf: box from the 1.40 m shelf to the 0.80 m shelf"
    objects = "boxed item / book 40 × 140 × 200 mm, 0.40 kg, standing on the 1.40 m board 50 mm behind its edge; bookcase 0.30 m deep"
    cam = dict(distance=2.6, azimuth=-110, elevation=-5, lookat=(0.45, 0.0, 1.0))
    human_s = 5.0
    DIM, M_OBJ = (0.14, 0.04, 0.20), 0.40
    BOARD = 1.40

    def scene(self, rng, noisy):
        xf = 0.80
        furn = W.shelf("shelf", xf, 0.0)
        ox = xf + 0.05 + self.DIM[0] / 2 + U(rng, 0.02, noisy)
        objs = W.obj_box("obj", (ox, U(rng, 0.03, noisy) - 0.10, self.BOARD + self.DIM[2] / 2 + 0.001), self.DIM, self.M_OBJ * F(rng, 0.8, 1.2, noisy),
                         rgba=".2 .4 .8 1", mu=0.6 * F(rng, 0.75, 1.1, noisy), euler=(0, 0, U(rng, 5.0, noisy)))
        return dict(furn=furn, objs=objs, base0=(xf - 0.42, 0.0, 0.0), xf=xf, q0=tuck_q(0.95, 2))

    def script(self, R, sc):
        zg = self.BOARD + 0.045                                       # hand's lower edge ≈ 35 mm under the grasp
        g = lambda x, y, z: side_grasp((x, y, z), self.DIM[1])

        def reach():
            p = R.measure(R.body_pos("obj"), HEAD_SIGMA)
            front = p[0] - self.DIM[0] / 2
            R.ik({"r": g(front + 0.03, p[1], zg + 0.015)}, flip=False)   # plan the lift-off from this base too, before moving
            R.approach("reach into the shelf", g(front + 0.03, p[1], zg), back=(0.10, 0, 0), go_in=False)
        # planner rule (W25a): a 1.45 m grasp is at the edge of reach: re-position the base when it does not plan
        b_stand = R.base.copy()
        preopen(R, "r", self.DIM[1])
        R.retry_from_base("reach into the shelf", reach, offsets=((0, 0), (0.04, 0), (0.08, 0), (0.12, 0), (0.04, 0.05), (0.04, -0.05), (0.08, 0.05), (0.08, -0.05)))
        p = R.measure(R.body_pos("obj"), WRIST_SIGMA)
        front = p[0] - self.DIM[0] / 2
        R.line("in", {"r": g(front + 0.03, p[1], zg)}, n=6)
        R.grip("close", ["r"], True, width=self.DIM[1])
        R.set_hold(self.M_OBJ)
        R.line("lift off the board", {"r": g(front + 0.03, p[1], zg + 0.015)}, n=3)
        R.hold_object("r", (front + self.DIM[0] / 2, p[1], self.BOARD + self.DIM[2] / 2 + 0.015), np.array(self.DIM) / 2)   # W25a: vs the boards
        try:
            R.line("pull out", {"r": g(front - 0.10, p[1], zg + 0.015)}, n=8)
        except PlanFail as e:                                         # planner rule (W25a): pull out with the holonomic base
            # W46a: also when the arm's own pull ends in self-collision: the D20 upper arm (W35a hulls, 18 mm longer, 7 mm
            # wider) meets the D20 pitch module (25 mm further inboard) at 88 % of the pull; the base pull keeps the arm still
            if e.kind not in ("reach / joint limits", "self-collision"):
                raise
            R.drive("pull out with the base", RB.to_world(R.base, (-0.10, 0.0, 0.0))[:2].tolist() + [R.base[2]])
        if RB.to_robot(b_stand, R.base)[0] > 0.01:                     # moved in for the high grasp: back to the standoff first
            R.drive("back to the standoff", b_stand)
        zt = 0.80 + 0.045 + 0.01
        f2 = sc["xf"] + 0.005                                         # box front flush with the lower board edge
        R.retry_from_base("to the 0.80 m shelf", lambda: R.approach("to the 0.80 m shelf", g(f2 + 0.03, p[1], zt), back=(0.12, 0, 0), n=6, go_in=False))
        R.line("slide in", {"r": g(f2 + 0.03, p[1], zt)}, n=8)
        R.K.held["furniture"] = False                                  # the box meets the board here
        R.line("set down", {"r": g(f2 + 0.03, p[1], zt - 0.012)}, n=3)
        R.set_hold(0.0)
        R.grip("release", ["r"], False, width=self.DIM[1])
        R.release_object()
        sidestep(R)
        R.line("withdraw", {"r": g(f2 - 0.07, p[1], zt - 0.012)}, n=4)
        sc["goal"] = np.array([f2 + self.DIM[0] / 2, p[1], 0.80 + self.DIM[2] / 2])

    def check(self, R, sc):
        import mujoco
        p = R.body_pos("obj")
        bid = mujoco.mj_name2id(R.m, mujoco.mjtObj.mjOBJ_BODY, "obj")
        up = R.data.xmat[bid].reshape(3, 3)[2, 2]
        g = sc.get("goal")
        ok = g is not None and abs(p[2] - g[2]) < 0.02 and up > 0.95 and p[0] > sc["xf"] + 0.02
        return ok, "" if ok else f"box at {np.round(p, 3).tolist()} (upright {up:.2f})"


# ================================================================================================ stick vacuum
class Vacuum(Task):
    key, name, hands = "vacuum", "Stick vacuum, both hands: 4 lanes × 0.6 m", 2
    objects = ("stick vacuum 2.6 kg (handheld unit 1.6 kg, wand 0.62 m Ø32 0.3 kg, floor head 25 × 10 cm 0.7 kg on a pitch + "
               "swivel neck), standing in a dock; right hand on the Ø30 handle, left hand on the wand top")
    cam = dict(distance=2.6, azimuth=-60, elevation=-22, lookat=(0.5, -0.2, 0.35))
    human_s = 20.0
    TILT = 50.0
    head_x = 0.95            # the floor_tool load mode (sw/safety.py LOAD_MODES, hands to x ≤ 0.65 m): head 0.95 m out
    MODE = "floor_tool"      # "carry" (LOAD_WS x ≤ 0.45, W23b) needs head_x 0.80 and then fails (the handle against the torso)
    LANES, STROKE, SHIFT = 4, 0.60, 0.20      # the patch: 0.60 m strokes, 4 lanes 0.20 m apart (head 0.25 m wide)
    # planner rule (W25a): the dragged head trails the base by ≈ 6 cm at the far end and swivels at the outer lanes (W23b
    # coverage 80–84 % in MC): overshoot the strokes (far, near) and run the outer lanes EDGE_OUT beyond the patch edge
    OVERSHOOT, EDGE_OUT = (0.06, 0.03), 0.02
    POSTURE = "side"         # "side" (W23b) | "under" (W25c pole_adapter.md); variants in __main__.RUNS
    HEAD_LOOP = True         # W28b planner rule: lane shifts with the head lifted 3 cm and each lane aimed on the head camera's fix
    # W47a planner rule ($0, push + pull strokes only): each pull starts with a 5 cm ease-off over 2 s. At the end of a push
    # the compliant arms (kp 60 N·m/rad) hold the head's drag as a preload (elbow_l ≈ 10°, wpitch_l ≈ 4°); on a full-speed
    # reversal under D20 the preload sprang back at once (elbow_l 7.9° → 2.0° in 0.16 s; GIM6010 ≈ 1.4 s), the left jaws
    # lost the wand (≈ 70 mm out), and the wrist pitch then saturated at its 7 N·m peak on the wrong lever (48°, lane 4)
    PULL_EASE = (0.05, 2.0)  # (m, s); None: one min-jerk pull (W25a)
    PUSH_ONLY = True         # W28b: W25b's pole rule (pull strokes only in the 'under' posture): push-only strokes in the side posture, the head lifted for the return

    def scene(self, rng, noisy):
        hx, hy = self.head_x + U(rng, 0.02, noisy), -0.06 + U(rng, 0.02, noisy)
        objs = W.vacuum("vac", (hx, hy, 0.0), tilt_deg=self.TILT, yaw_deg=180.0)
        root = '<equality><weld name="vac_dock" body1="vac_wand" active="true"/></equality>'
        return dict(furn="", objs=objs, root=root, base0=(0.0, 0.0, 0.0), q0=tuck_q(0.85, 3), h0=(hx, hy))

    def bar_target(self, R, site, sign_side, r, sigma=HEAD_SIGMA):
        """Side grasp across a tilted bar: approach horizontally from the hand's own side (±y), jaws ⟂ the bar."""
        import mujoco
        p = R.measure(R.site_pos(site), sigma)
        wid = mujoco.mj_name2id(R.m, mujoco.mjtObj.mjOBJ_BODY, "vac_wand")
        u = R.data.xmat[wid].reshape(3, 3)[:, 2]                         # wand axis (handle axis), world
        # side posture (W23b): the hand comes in horizontally from its own side, jaws in the pole's vertical plane. 'under'
        # posture (W25c pole_adapter.md, a $0 planner rule): the hand turned 90° about the pole, fingers in the pole's
        # vertical plane (the hand comes from above, square to the pole), jaws closing across it horizontally: the in-line
        # stroke loads run along the fingers instead of across the jaw
        post = self.POSTURE.split("@")
        if post[0] == "side" or (len(post) > 1 and site != post[1]):    # "under@vac_wandgrip": that hand only
            a = np.array([0.0, sign_side, 0.0])
        else:
            a = np.array([0.0, 0.0, -1.0 if post[0] == "under" else 1.0])   # "under": from above; "under_up": from below
        a = a - (a @ u) * u
        a /= np.linalg.norm(a)
        j = np.cross(u, a)
        return side_grasp(p, 2 * r, a, j)

    def script(self, R, sc):
        import mujoco
        m = R.m
        dock = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_EQUALITY, "vac_dock")
        R.data.eq_active[dock] = 1
        head = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "vac")
        hs = W.VAC
        cells = set()
        sc["head_log"] = []

        def probe(R_):
            D = R_.data
            p = D.xpos[head]
            Rm = D.xmat[head].reshape(3, 3)
            sc["head_log"].append((R_.t, float(p[2]), float(Rm[2, 2]), bool(sc.get("cleaning"))))
            if sc.get("stroking"):
                for u_ in np.linspace(-hs["head"][1] / 2, hs["head"][1] / 2, 13):          # head width, 2 cm cells
                    q_ = p + Rm[:, 1] * u_
                    cells.add((int(round(q_[0] / 0.02)), int(round(q_[1] / 0.02))))
        R.probe = probe
        plan = {}

        def both():
            """Planner rule (W25a): plan both grasps with one shared lift height before either hand moves (the left hand
            holding the docked wand pins the lift), so a failed reach re-positions the base instead of aborting."""
            tr = self.bar_target(R, "vac_handle", 1.0, hs["handle_r"])
            tl = self.bar_target(R, "vac_wandgrip", -1.0, hs["wand_r"] + 0.001)
            q2 = R.ik({"r": tr, "l": tl}, flip=False)
            plan.update(tr=tr, tl=tl, lift=float(q2[0]))
        R.retry_from_base("both hands to the vacuum", both)
        tr, tl = plan["tr"], plan["tl"]
        preopen(R, ("r", "l"), 2 * hs["wand_r"])
        q = R.q.copy(); q[0] = plan["lift"]
        R.goto("lift to the grasp height", q=q)
        # planner rule (W25a): the wrist camera refines each bar (σ 3 mm) before the hand closes in, as in the other tasks
        # (W23b closed on the head camera's σ 10 mm estimate: 33–54 mm off the bar in MC, and the vacuum slipped out)
        R.approach("left hand to the wand", tl, back=0.10 * tl["a"], side="l", free=list(range(7, 13)), go_in=False)
        tl = self.bar_target(R, "vac_wandgrip", -1.0, hs["wand_r"] + 0.001, WRIST_SIGMA)
        R.line("left hand in (wrist camera)", {"l": tl}, n=6, free=[0] + list(range(7, 13)))
        R.grip("close left", ["l"], True, width=2 * hs["wand_r"])
        R.approach("right hand to the handle", tr, back=0.05 * tr["a"], side="r", free=list(range(1, 7)), go_in=False)   # the lift stays: the left hand holds the wand
        tr = self.bar_target(R, "vac_handle", 1.0, hs["handle_r"], WRIST_SIGMA)
        R.line("right hand in (wrist camera)", {"r": tr}, n=4, free=list(range(1, 7)))
        R.grip("close right", ["r"], True, width=2 * hs["handle_r"])
        # hand load ≈ 1.75 kg of the 2.6 kg (the head and part of the wand rest on the floor); feed-forward 0.3 kg under
        # it so the head stays pressed down; 1.75 kg declared to the supervisor in its floor_tool mode (base 0.2 m/s, 0.3 m/s²)
        R.set_hold(0.80, 0.65, payload=1.75, mode=self.MODE)
        R.data.eq_active[dock] = 0
        R.wait("take the weight off the dock", 0.8)
        b0 = np.array(R.base, float)
        sc["stroking"] = True
        t0 = R.t
        fx, nx = self.OVERSHOOT
        ys = [-k * self.SHIFT + self.EDGE_OUT * (1 - 2 * k / max(self.LANES - 1, 1)) for k in range(self.LANES)]
        h_x0, h_y0 = (float(v) for v in R.measure(R.body_pos("vac"), HEAD_SIGMA)[:2])   # the head on the head camera (the lanes are aimed from it)
        up = [False]

        def head_lift(lift, label):
            if up[0] == lift:
                return
            q_ = R.q.copy(); q_[0] += 0.03 if lift else -0.03
            R.goto(label, q=q_)
            up[0] = lift
            sc["stroking"] = not lift

        def aim(k):
            """Planner rule (W28b, $0): re-aim the base on the head camera's fix of the floor head (σ 10 mm) until the head is
            within 15 mm of lane k's centre (≤ 2 corrections): the swivel neck lets the dragged head lag a sideways shift (at
            the rack1 grasp the head trailed the lanes by 5–8 cm, coverage 70–78 %)."""
            for it in range(2):
                err = (h_y0 + ys[k]) - float(R.measure(R.body_pos("vac"), HEAD_SIGMA)[1])
                if abs(err) < 0.015:
                    return
                R.drive(f"lane {k + 1}: re-aim on the head ({it + 1})", np.asarray(R.base, float) + np.array([0, err, 0]))

        R.drive("to lane 1", b0 + np.array([0, ys[0], 0]))
        if self.HEAD_LOOP:
            head_lift(True, "lane 1: lift the head")
            aim(0)
            head_lift(False, "lane 1: head down")
        for k in range(self.LANES):
            b = np.asarray(R.base, float).copy()
            sc["cleaning"] = True
            if self.HEAD_LOOP:
                # the pushed head also drifts sideways on its swivel (3–10 cm over a 0.66 m push at the rack1 grasp): the
                # stroke runs in thirds, the base steered by the head camera's lateral error at each third (σ 10 mm)
                dy, n_ = 0.0, 4
                for j in range(1, n_ + 1):
                    if j > 1:
                        e_ = (h_y0 + ys[k]) - float(R.measure(R.body_pos("vac"), HEAD_SIGMA)[1])
                        dy += float(np.clip(1.5 * e_, -0.06, 0.06))
                    R.drive(f"lane {k + 1}: push ({j}/{n_})", b + np.array([(self.STROKE + fx) * j / n_, dy, 0]))
                # and on to the patch's far end: the head lags the base on the push (the wand flexes in the grip)
                ex_ = (h_x0 + self.STROKE + hs["head"][0] / 2 + 0.01) - float(R.measure(R.body_pos("vac"), HEAD_SIGMA)[0])
                if ex_ > 0.01:
                    R.drive(f"lane {k + 1}: push to the far end", np.asarray(R.base, float) + np.array([min(ex_, 0.12), 0, 0]))
                b = b + np.array([0, dy, 0])
            else:
                R.drive(f"lane {k + 1}: push", b + np.array([self.STROKE + fx, 0, 0]))
            if self.PUSH_ONLY:
                # W25c planner rule: push-only strokes; the return runs with the head lifted 3 cm on the lift (no drag, no
                # pull couple on the lower hand), and only the pushes clean
                sc["cleaning"] = False
                head_lift(True, f"lane {k + 1}: lift the head")
                R.drive(f"lane {k + 1}: return (head up)", b + np.array([-nx, 0, 0]))
            else:
                if self.PULL_EASE:
                    d_, t_ = self.PULL_EASE
                    b_now = np.asarray(R.base, float)
                    R.drive(f"lane {k + 1}: pull (ease off)", b_now + np.array([-d_, 0, 0]), T_min=t_)
                R.drive(f"lane {k + 1}: pull", b + np.array([-nx, 0, 0]))
            sc["cleaning"] = False
            if k < self.LANES - 1:
                if self.HEAD_LOOP:
                    head_lift(True, f"lane {k + 1}: lift the head for the shift")
                R.drive(f"shift to lane {k + 2}", np.asarray(R.base, float) + np.array([0, ys[k + 1] - ys[k], 0]))
                if self.HEAD_LOOP:
                    aim(k + 1)
            head_lift(False, f"lane {min(k + 2, self.LANES)}: head down")
        sc["stroking"] = False
        sc["stroke_time"] = R.t - t0
        sc["cells"] = cells
        sc["patch"] = ((sc["h0"][0] - hs["head"][0] / 2, sc["h0"][0] + self.STROKE + hs["head"][0] / 2),
                       (sc["h0"][1] - (self.LANES - 1) * self.SHIFT - hs["head"][1] / 2, sc["h0"][1] + hs["head"][1] / 2))

    def check(self, R, sc):
        if "cells" not in sc:
            return False, "strokes not reached"
        (x0, x1), (y0, y1) = sc["patch"]
        want = {(i, j) for i in range(int(round(x0 / 0.02)), int(round(x1 / 0.02)) + 1) for j in range(int(round(y0 / 0.02)), int(round(y1 / 0.02)) + 1)}
        cov = len(want & sc["cells"]) / len(want)
        log = [h for h in sc["head_log"]]
        # W25a: flat on the floor while a stroke is cleaning (W23b: every sample after the first third of the run)
        on_floor = np.mean([z < 0.006 and up > 0.97 for _, z, up, cl in log if cl]) if any(h[3] for h in log) else 0.0
        held = all(np.linalg.norm(R.site_pos(s) - R.fingertip(sd)[0]) < 0.06 for s, sd in (("vac_handle", "r"), ("vac_wandgrip", "l")))
        sc["coverage"], sc["on_floor"] = cov, float(on_floor)
        area = (x1 - x0) * (y1 - y0)
        sc["s_per_m2"] = sc["stroke_time"] / area
        ok = cov > 0.85 and on_floor > 0.95 and held
        return ok, f"coverage {cov:.0%}, head flat on the floor {on_floor:.0%} of the time, still in both hands: {held}"


# ================================================================================================ cloth folding
class Fold(Task):
    """Two-handed cloth folding on a 0.75 m table with MuJoCo flex cloth (shell elasticity + self-collision). The pinch is
    modelled simply: with the jaws closed and the fixed fin-ray tip ≤ 6 mm above the cloth, the 3 cloth nodes nearest the
    fingertips are welded to the hand (Run.pinch); no friction pinch. Each fold: pinch → lift → carry the points over
    (the base may move: holonomic, and it may slide under the table top) → lay down → release."""
    hands = 2
    timestep = 0.002
    allow_hand = ()          # set per segment by fold(): the fingertips touch the table only to pinch
    TABLE = dict(cx=0.85, cy=0.0, lx=0.80, ly=1.20, top=0.75)
    n_trials = 20

    def pins(self, name, nverts):
        return "".join(f'<connect name="pin_{s}_{name}_{i}" body1="hand_{s}" body2="{name}_{i}" anchor="0 0 0" active="false"/>'
                       for s in RB.SIDES for i in range(nverts))

    def verts(self, R, name):
        import mujoco
        out = []
        i = 0
        while True:
            b = mujoco.mj_name2id(R.m, mujoco.mjtObj.mjOBJ_BODY, f"{name}_{i}")
            if b < 0:
                return np.array(out)
            out.append(R.data.xpos[b].copy())
            i += 1

    PINCH_TILT = 30.0        # fingertips 30° forward of vertical: top-down at table height reaches only x ≥ 0.45 m (task_sim.md)
    UNDER = 0.0              # m the base front may go under the table top for the lay-down (the base shell is below it)

    def pinch_target(self, p_xy, z_top, jaw=(0.0, 1.0, 0.0), fwd=(1.0, 0.0, 0.0), tilt=None):
        """Pinch with the hand tilted PINCH_TILT forward: the fixed fin-ray tip 2 mm above the table (with the D21 hook its
        foot, 8 mm lower, sets the height instead)."""
        t = math.radians(self.PINCH_TILT if tilt is None else tilt)
        f = np.asarray(fwd, float)
        a = math.sin(t) * f + np.array([0, 0, -math.cos(t)])
        # tilted about the jaw axis, the fingers' 28 mm width tips too: the lowest finger corner (not the fixed tip's
        # centre line) touches first; the site is set so that corner is 4 mm "into" the table (a guarded touch: the arm
        # complies, kp 60) — the fixed fin-ray tip then sits ≈ 10 mm above the cloth and has to bend onto it (Run.pinch r_z)
        lo = RB.tip_z()
        drop = -lo * math.cos(t) + RB.finger_half_w() * math.sin(t) - 0.116 * math.cos(t)   # lowest corner below the site
        z = z_top - 0.004 + drop
        return dict(p=np.array([p_xy[0], p_xy[1], z]), a=a, x=np.asarray(jaw, float), off=(RB.FACE_X - 0.006, 0, 0)), z

    def fold(self, R, name, pts, tgts, sides, lift=0.18, base_grasp=None, base_release=None, label="fold"):
        """pts / tgts: {side: (x, y)} cloth points to pinch and where to lay them (world)."""
        top = self.TABLE["top"]
        if base_grasp is not None:
            R.drive(f"{label}: base to the grasp", base_grasp)
        tg = {}
        for s in sides:
            t, z = self.pinch_target(pts[s], top)
            tg[s] = t
        up = {s: dict(t, p=t["p"] + np.array([0, 0, 0.10])) for s, t in tg.items()}
        preopen(R, sides, 0.0, name=f"{label}: open the jaws to 40 mm")
        R.allow_hand = set()
        R.goto(f"{label}: over the corners", targets=up, flip=True)
        R.allow_hand = set(sides)                                # the fingertips touch the table only for the pinch
        R.line(f"{label}: down to the cloth", tg, n=5)
        R.grip(f"{label}: pinch", list(sides), True, T=0.6)
        caught = {s: R.pinch(s, name, r_xy=0.025, r_z=0.020) for s in sides}     # the fin-ray bends ≈ 10 mm onto the cloth (not modelled)
        if not all(caught.values()):
            raise PlanFail("grasp", f"{label}: pinch missed: {R.events[-len(sides):]}")
        R.goto(f"{label}: lift", targets={s: dict(t, p=t["p"] + np.array([0, 0, lift])) for s, t in tg.items()}, flip=False)
        R.allow_hand = set()
        rel = {}
        for s in sides:
            t, z = self.pinch_target(tgts[s], top, tilt=60.0)                 # laying down: 60° reaches deeper (task_sim.md)
            rel[s] = t
        over = {s: dict(t, p=t["p"] + np.array([0, 0, lift * 0.6])) for s, t in rel.items()}
        if base_release is not None:
            old = R.base.copy()
            R.base = np.asarray(base_release, float)            # IK at the release base pose
            try:
                q_over = R.ik(over, flip=True)
            finally:
                R.base = old
            R.goto(f"{label}: carry over", q=q_over, base=base_release)
        else:
            R.goto(f"{label}: carry over", targets=over, flip=True)
        R.allow_hand = set(sides)
        R.goto(f"{label}: lay down", targets={s: dict(t, p=t["p"] + np.array([0, 0, 0.02])) for s, t in rel.items()}, flip=True)
        for s in sides:
            R.unpinch(s)
        R.grip(f"{label}: release", list(sides), False, T=0.5, width=0.0)
        R.allow_hand = set()
        R.goto(f"{label}: hands up", targets={s: dict(t, p=t["p"] + np.array([0, 0, 0.12])) for s, t in rel.items()}, flip=True)


class Towel(Fold):
    key, name = "towel", "Fold a hand towel in quarters (flex cloth)"
    objects = "hand towel 49 × 35 cm, 0.12 kg (MuJoCo flex shell, 15 × 11 nodes), on a 0.75 m table"
    cam = dict(distance=2.0, azimuth=-150, elevation=-35, lookat=(0.55, 0.0, 0.70))
    human_s = 10.0
    NX, NY, SP = 11, 15, 0.035

    def scene(self, rng, noisy):
        T_ = self.TABLE
        x0 = T_["cx"] - T_["lx"] / 2
        c = (x0 + 0.015 + (self.NX - 1) * self.SP / 2 + U(rng, 0.01, noisy), U(rng, 0.03, noisy), T_["top"] + 0.004)
        furn = W.table("table", T_["cx"], T_["cy"], T_["lx"], T_["ly"], T_["top"])
        objs = W.towel("towel", c, nx=self.NX, ny=self.NY, spacing=self.SP, mass=0.12 * F(rng, 0.8, 1.2, noisy))
        return dict(furn=furn, objs=objs, root=f"<equality>{self.pins('towel', self.NX * self.NY)}</equality>", base0=(c[0] - 0.62, 0.0, 0.0),
                    q0=tuck_q(1.00, 3), c=c)

    def idx(self, ix, iy):
        return ix * self.NY + iy

    def script(self, R, sc):
        V = self.verts(R, "towel")
        V0 = V.copy()
        sc["V0"] = V0
        near_r, near_l = V[self.idx(0, 0)], V[self.idx(0, self.NY - 1)]
        far_r, far_l = V[self.idx(self.NX - 1, 0)], V[self.idx(self.NX - 1, self.NY - 1)]
        meas = lambda p: R.measure(p, WRIST_SIGMA)
        inset = np.array([0.012, 0, 0])
        # fold 1: the near edge onto the far edge (corners 35 cm across)
        bg = (near_r[0] - 0.46, 0.0, 0.0)
        edge = self.TABLE["cx"] - self.TABLE["lx"] / 2
        br = (min(far_r[0] - 0.52, edge - 0.27 + self.UNDER), 0.0, 0.0)   # the base front UNDER m under the table top (0: stays out)
        self.fold(R, "towel", {"r": meas(near_r + inset)[:2], "l": meas(near_l + inset)[:2]},
                  {"r": far_r[:2] - inset[:2], "l": far_l[:2] - inset[:2]}, ("r", "l"), base_grasp=bg, base_release=br, lift=0.26, label="fold 1")
        R.wait("cloth settles", 1.0)
        V = self.verts(R, "towel")
        # fold 2: the right end onto the left end (49 cm across), one hand at the middle of the right end; the base slides
        mid_r = 0.5 * (V[self.idx(self.NX - 1, 0)] + V[self.idx(self.NX // 2, 0)])
        mid_l = 0.5 * (V0[self.idx(self.NX - 1, self.NY - 1)] + V0[self.idx(self.NX // 2, self.NY - 1)])
        tgt = np.array([mid_r[0], mid_l[1] - 0.012])
        p = meas(mid_r + np.array([0, 0.012, 0]))
        self.fold(R, "towel", {"r": p[:2]}, {"r": tgt}, ("r",), lift=0.22,
                  base_grasp=(p[0] - 0.48, p[1] + 0.20, 0.0), base_release=(tgt[0] - 0.48, tgt[1] + 0.20, 0.0), label="fold 2")
        R.wait("cloth settles", 1.0)

    def check(self, R, sc):
        if "V0" not in sc:
            return False, "not started"
        V0, V = sc["V0"], self.verts(R, "towel")
        corners = [(0, 0), (0, self.NY - 1), (self.NX - 1, 0), (self.NX - 1, self.NY - 1)]
        Vc = np.array([V[self.idx(*c)] for c in corners])
        # quartered: all four corners within 5 cm of the corner that ends up on top (far-left), footprint ≈ 17.5 × 24.5 cm
        tgt = V0[self.idx(self.NX - 1, self.NY - 1)]
        dmax = float(np.max(np.linalg.norm(Vc[:, :2] - tgt[:2], axis=1)))
        ext = V[:, :2].max(axis=0) - V[:, :2].min(axis=0)
        on_table = V[:, 2].min() > self.TABLE["top"] - 0.01
        area0 = (self.NX - 1) * self.SP * (self.NY - 1) * self.SP
        ratio = float(ext[0] * ext[1] / area0)
        sc["fold_err_cm"], sc["area_ratio"] = dmax * 100, ratio
        ok = dmax < 0.06 and ratio < 0.40 and on_table
        return ok, f"corners within {dmax * 100:.1f} cm of the target corner, footprint {ext[0] * 100:.0f} × {ext[1] * 100:.0f} cm ({ratio:.0%} of flat)"


class TShirt(Fold):
    key, name = "tshirt", "Fold a T-shirt (flex cloth): bottom up, then the sides in"
    objects = ("adult M T-shirt laid flat, 68 cm long × 52 cm body / 80 cm across the sleeves, 0.30 kg as one sheet (front + back "
               "merged), hem 2 cm from the near edge of a 0.80 × 1.20 m table at 0.75 m")
    cam = dict(distance=2.4, azimuth=-150, elevation=-40, lookat=(0.75, 0.0, 0.70))
    human_s = 15.0
    n_trials = 0

    def scene(self, rng, noisy):
        T_ = self.TABLE
        x0 = T_["cx"] - T_["lx"] / 2
        hem = x0 + 0.02
        xml, pts = W.tshirt("shirt", (hem, 0.0, T_["top"] + 0.004))
        furn = W.table("table", T_["cx"], T_["cy"], T_["lx"], T_["ly"], T_["top"])
        return dict(furn=furn, objs=xml, root=f"<equality>{self.pins('shirt', len(pts))}</equality>", base0=(hem - 0.70, 0.0, 0.0),
                    q0=tuck_q(1.00, 3), hem=hem, pts=pts, edge=x0)

    def node(self, sc, x, y):
        """Index of the shirt node nearest (x, y) in the shirt frame (hem at x = 0)."""
        P = sc["pts"]
        return int(np.argmin(np.linalg.norm(P - np.array([x, y]), axis=1)))

    def script(self, R, sc):
        V = self.verts(R, "shirt")
        sc["V0"] = V.copy()
        hem, edge = sc["hem"], sc["edge"]
        meas = lambda p: R.measure(p, WRIST_SIGMA)
        # fold 1: bottom half up, the hem corners onto the shoulder line (0.64 m of travel away from the robot)
        hr, hl = V[self.node(sc, 0.0, -0.26)], V[self.node(sc, 0.0, 0.26)]
        tr, tl = hr[:2] + np.array([0.62, 0.0]), hl[:2] + np.array([0.62, 0.0])
        sc["depth_needed"] = float(tr[0] - edge)
        self.fold(R, "shirt", {"r": meas(hr + np.array([0.012, 0.01, 0]))[:2], "l": meas(hl + np.array([0.012, -0.01, 0]))[:2]},
                  {"r": tr, "l": tl}, ("r", "l"), lift=0.25, base_grasp=(hr[0] - 0.46, 0.0, 0.0),
                  base_release=(min(tr[0] - 0.52, edge - 0.27 + self.UNDER), 0.0, 0.0), label="fold 1 (bottom up)")
        R.wait("cloth settles", 1.0)
        V = self.verts(R, "shirt")
        # folds 2 and 3: each side (sleeve + 13 cm of body) over the middle; the base slides along the table edge
        for k, sg in ((2, 1), (3, -1)):
            near = V[self.node(sc, 0.62, sg * 0.40)]
            far = V[self.node(sc, 0.36, sg * 0.26)]
            t_near = near[:2] + np.array([0, -sg * 0.54])
            t_far = far[:2] + np.array([0, -sg * 0.26])
            side = "l" if sg > 0 else "r"
            self.fold(R, "shirt", {side: meas(near)[:2]}, {side: t_near}, (side,), lift=0.22,
                      base_grasp=(near[0] - 0.50, near[1] - sg * 0.20, 0.0), base_release=(t_near[0] - 0.50, t_near[1] - sg * 0.20, 0.0),
                      label=f"fold {k} (side in)")

    def check(self, R, sc):
        if "V0" not in sc:
            return False, "not started"
        V = self.verts(R, "shirt")
        ext = V[:, :2].max(axis=0) - V[:, :2].min(axis=0)
        ratio = float(ext[0] * ext[1] / (0.68 * 0.80))
        sc["area_ratio"] = ratio
        ok = ratio < 0.35 and V[:, 2].min() > self.TABLE["top"] - 0.01
        return ok, f"footprint {ext[0] * 100:.0f} × {ext[1] * 100:.0f} cm ({ratio:.0%} of flat; folded target ≈ 25 %)"


TASKS = {t.key: t for t in (Basket(), Fetch(), Floor(), Kitchen(), Shelf(), Vacuum(), Towel(), TShirt())}
