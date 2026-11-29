"""The use-case scenarios (W23b). Each task: scene(rng, noisy) → furniture / objects / start pose; script(R, sc) runs it
on a Run (approach, reach, grasp, manipulate, place); check(R, sc) → (ok, why). Scripted motions only: a pass shows the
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
from .runner import PlanFail

DOWN = (0.0, 0.0, -1.0)
HEAD_SIGMA, WRIST_SIGMA = 0.010, 0.003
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
    key, name, hands = "basket", "Laundry basket floor → bed (R2d, 9.07 kg)", 2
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
        the hook tolerates (the foot stays under the straight bar) and which saves wrist flexion at high handles."""
        B = W.BASKET
        tilt = self.tilt if tilt is None else tilt
        ex = np.array([math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg)), 0.0])
        ey = np.array([-math.sin(math.radians(yaw_deg)), math.cos(math.radians(yaw_deg)), 0.0])     # basket long axis
        a = math.sin(math.radians(tilt)) * ex + np.array([0, 0, -math.cos(math.radians(tilt))])
        out = {}
        for s, sg in (("r", -1), ("l", 1)):
            yb = B["L"] / 2 - B["bar_t"]                                # the bar's inner face, from the centre
            p = np.array([c[0], c[1], 0]) + sg * ey * (yb - inward)
            p[2] = z
            out[s] = dict(p=p, a=a, x=-sg * ey, off=(RB.FACE_X - B["bar_t"] / 2 - 0.0, 0, 0), flip=False)
        return out

    @staticmethod
    def held(z_seat):
        """The carried basket as an obstacle for the arm links (hands excluded), placed from the two hand sites."""
        B = W.BASKET
        return dict(half=(B["W"] / 2, B["L"] / 2 - 0.02, B["H"] / 2), off=(0.0, 0.0, -z_seat + B["H"] / 2), sides=("r", "l"))

    carry_z = 0.70           # handles while travelling (rnd/basket.py carry pose)
    tilt = 20.0           # fingertips 20° forward along the bar for the whole task (bed height, see task_sim.md)

    def script(self, R, sc):
        B = W.BASKET
        # head camera: basket centre and yaw (σ 10 mm, 2°)
        bb = R.body_pos("basket")
        c = R.measure(bb, HEAD_SIGMA)
        yaw = sc["b0"][2] + (np.random.default_rng(1).normal(0, 2.0) if sc.get("noisy") else 0.0)
        z_seat = B["H"] - B["bar_h"] - 0.003 + 0.012               # site with the hook foot top 3 mm under the bar
        R.goto("reach over the handles", targets=self.handle_targets(c, yaw, 0.42, inward=0.012), tol=TIGHT)
        c = R.measure(R.body_pos("basket"), WRIST_SIGMA)            # wrist cameras refine
        R.line("hands down inside the end walls", self.handle_targets(c, yaw, z_seat - 0.012, inward=0.012), n=8, tol=TIGHT)
        R.line("hooks out under the bars", self.handle_targets(c, yaw, z_seat - 0.012, inward=0.0), n=3, tol=TIGHT)
        R.line("seat the hooks", self.handle_targets(c, yaw, z_seat, inward=0.0), n=3, tol=TIGHT)
        R.grip("close on the bars", ["r", "l"], True)
        m = sc["mass"] if sc.get("known_mass") else W.BASKET["mass"]
        R.set_hold(m / 2, m / 2)
        R.wait("capture check (hook load)", 0.5)
        R.K.held = self.held(z_seat)
        R.line("lift clear of the base", self.handle_targets(c, yaw, z_seat + 0.20), n=8, tol=TIGHT)
        tg = self.handle_targets(np.array([0.42, c[1], 0]), yaw, 0.0)
        tg = {s: dict(t, p=np.array([t["p"][0], t["p"][1], self.carry_z])) for s, t in tg.items()}
        R.line("pull in to carry (walk into the load box)", tg, n=10, tol=TIGHT)
        # carry: SW-T8 locked cap 0.15 m/s (≤ 10 kg), A_LOAD 0.3 m/s², SW-T7 area clear
        bed_target_x = self.BED_X - 0.27                             # base front 2 cm off the bed edge
        R.drive("carry to the bed", (bed_target_x - 0.45, 0.0, 0.0))
        z_over = 0.55 + z_seat + 0.025                               # basket bottom 25 mm over the mattress edge
        cb = RB.to_world(R.base, (0.42, 0.0, 0.0))
        R.line("raise over the bed height", {s: dict(t, p=np.array([t["p"][0], t["p"][1], z_over])) for s, t in self.handle_targets(cb, 0.0, z_over).items()}, n=6, tol=TIGHT)
        R.drive("over the bed", (bed_target_x, 0.0, 0.0))
        cb = RB.to_world(R.base, (0.45, 0.0, 0.0))
        tg = self.handle_targets(cb, 0.0, z_over)
        R.line("reach out over the bed", tg, n=4, tol=TIGHT)
        R.line("set down", self.handle_targets(cb, 0.0, 0.55 + z_seat - 0.002), n=4, tol=TIGHT)
        R.set_hold(0.0, 0.0)
        R.K.held = None
        R.grip("open", ["r", "l"], False)
        R.line("hooks down", self.handle_targets(cb, 0.0, 0.55 + z_seat - 0.015), n=3, payload=0.0)
        R.line("hooks in", self.handle_targets(cb, 0.0, 0.55 + z_seat - 0.015, inward=0.014), n=3, payload=0.0)
        R.line("hands up", self.handle_targets(cb, 0.0, 0.55 + z_seat + 0.12, inward=0.014), n=6, payload=0.0)

    def check(self, R, sc):
        p = R.body_pos("basket")
        import mujoco
        bid = mujoco.mj_name2id(R.m, mujoco.mjtObj.mjOBJ_BODY, "basket")
        up = R.data.xmat[bid].reshape(3, 3)[2, 2]
        on_bed = p[0] - W.BASKET["W"] / 2 > self.BED_X - 0.06 and abs(p[2] - 0.55) < 0.03 and up > 0.97
        return on_bed, ("" if on_bed else f"basket ended at {np.round(p, 3).tolist()} (tilt {math.degrees(math.acos(min(1, up))):.0f}°)")


TASKS = {t.key: t for t in (Basket(),)}
