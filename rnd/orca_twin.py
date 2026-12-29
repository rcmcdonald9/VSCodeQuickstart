"""D37: the simulation twin (rnd/twin.py) with our forearm (rnd/parts/forearm_orca.py) and an ORCA v2.1 hand on both arms.

Everything above the elbow is the unchanged twin. Below it: our printed forearm → roll (DM-J4310) → ORCA forearm + tower → ORCA
wrist (one axis, −65° back … +35° toward the palm) → palm, fingers half closed, thumb. Joint names stay wroll / wpitch, but
the order is now roll, then wrist. ORCA is boxes measured on its published meshes (its description repo, v2), masses as in
rnd/forearm_orca.py. Hand body frame: −Z along the fingers, palm toward −X (down with the forearm level at roll 0).
Roll range ±120° is an ESTIMATE until the cable loop across the roll joint is designed."""
from __future__ import annotations

import contextlib
import math
import re

import mujoco
import numpy as np
from scipy.optimize import least_squares

from . import forearm_orca as fj
from . import twin
from .parts import forearm_orca as fo

ROLL = 90.0                                  # software range; hard stops at ±95 (roll_cable). ±120 reached nothing more in orca_reach
WRIST = (-65.0, 35.0)                       # deg, + = toward the palm
PLATE = fj.BASE                              # m, elbow → ORCA's base
ORCA_KG = 1.1253
PINCH = (0.050, 0.090)                       # m: palmar, distal of the wrist axis: mean point where index and thumb tips meet (sampled on ORCA's model, 20–55 mm objects)
# boxes: (x toward the back of the hand, y toward the thumb on the right hand, z above ORCA's base), lo … hi, m; roll axis = (0, 0)
B_FORE = ((-0.051, 0.054), (-0.047, 0.047), (0.0, 0.122))
B_TOWER = ((-0.045, 0.045), (-0.036, 0.036), (0.122, 0.150))
B_PALM = ((-0.026, 0.013), (-0.047, 0.045), (0.155, 0.235))
B_FING = ((-0.060, 0.010), (-0.066, 0.046), (0.235, 0.290))       # fingers half closed
B_THUMB = ((-0.090, -0.026), (0.018, 0.048), (0.175, 0.215))
SCALE = 1.0                                  # hand mass scale (1.155 = the maker's 1.30 kg)


def _g(b, s, z0, kg, rgba=".15 .15 .17 1", extra=""):
    (x0, x1), (y0, y1), (a0, a1) = b
    return (f'<geom type="box" size="{(x1 - x0) / 2:.4f} {(y1 - y0) / 2:.4f} {(a1 - a0) / 2:.4f}" '
            f'pos="{(x0 + x1) / 2:.4f} {-s * (y0 + y1) / 2:.4f} {-((a0 + a1) / 2 - z0):.4f}" mass="{kg}" rgba="{rgba}" {extra}/>')


def _fore(d, side):
    s, o, k = (-1 if side == "r" else 1), "0.95 0.95 0.95 1", SCALE
    zc, h, w = d.arm.l_upper - d.arm.yaw_drop, fo.HOOK, fj.BASE + fj.WRIST
    box = lambda x0, x1, y0, y1, z0, z1, kg: (f'<geom type="box" size="{(x1 - x0) / 2000} {(y1 - y0) / 2000} {(z1 - z0) / 2000}" '
                                              f'pos="{(x0 + x1) / 2000} {s * (y0 + y1) / 2000} {-(z0 + z1) / 2000}" mass="{kg}" rgba="{o}"/>')
    lo, hi = (math.radians(v) for v in WRIST)
    hub = d.arm.elbow_hub_mass if d.arm.elbow_motor_at is not None else twin.act(d.arm.joints["elbow"][0])["mass"]
    return f"""<body name="fore_{side}" pos="0 0 {-zc}">
      <joint name="elbow_{side}" axis="0 1 0" range="{-fj.FOLD} 0"/>
      <geom type="sphere" size="0.036" mass="{hub}" contype="0" conaffinity="0" group="3"/>
      {box(-28, 28, 79, 102, -20, 144, 0.10)}{box(-28, 28, 30, 79, 95, 144, 0.05)}{box(-32, 32, -32, 32, 95, 144, 0.07)}
      {box(-h['drop'], -h['drop'] + h['t'], -14, 14, h['z'][0], h['z'][1], 0.02)}{box(-h['drop'], -32, -14, 14, h['z'][0], h['z'][0] + h['t'], 0.02)}
      <geom type="cylinder" size="0.0285 0.023" pos="0 0 -0.123" mass="{fj.ROLL_KG}" contype="0" conaffinity="0" group="3"/>
      <site name="hook_{side}" pos="{(-h['drop'] + h['t']) / 1000} 0 {-fo.HOOK_AT}"/>
      <body name="hookload_{side}" pos="{(-h['drop'] + h['t']) / 1000} 0 {-fo.HOOK_AT}"><geom type="sphere" size="0.005" mass="0.0001" contype="0" conaffinity="0"/></body>
      <body name="wrist_{side}" pos="0 0 {-PLATE}">
        <joint name="wroll_{side}" axis="0 0 1" range="{-ROLL} {ROLL}"/>
        {_g(B_FORE, s, 0, fj.M_FORE * k + fj.PLATE_KG)}{_g(B_TOWER, s, 0, fj.M_TOWER * k)}
        <body name="hand_{side}" pos="0 0 {-fj.WRIST}">
          <joint name="wpitch_{side}" axis="0 1 0" range="{math.degrees(lo)} {math.degrees(hi)}"/>
          {_g(B_PALM, s, fj.WRIST, fj.M_PALM * k)}{_g(B_FING, s, fj.WRIST, fj.M_FING * k * 0.8, ".9 .9 .92 1")}{_g(B_THUMB, s, fj.WRIST, fj.M_FING * k * 0.2, ".9 .9 .92 1")}
          <site name="grasp_{side}" pos="{-PINCH[0]} 0 {-PINCH[1]}"/>
          <body name="payload_{side}" pos="{-PINCH[0]} 0 {-PINCH[1]}"><geom type="box" size="0.02 0.02 0.02" mass="{d.arm.payload if side == 'r' else 0.0001}" rgba=".85 .2 .1 1" contype="0" conaffinity="0"/></body>
        </body></body></body>"""


_orig = twin.build_xml


def build_xml(d, geometry=None):
    x = _orig(d, geometry)
    for s in "rl":
        i = x.index(f'<body name="fore_{s}"')
        depth, j = 0, i
        for t in re.finditer(r"<body\b|</body>", x[i:]):
            depth += 1 if t.group().startswith("<body") else -1
            if depth == 0:
                j = i + t.end()
                break
        x = x[:i] + _fore(d, s) + x[j:]
    return x


@contextlib.contextmanager
def orca():
    """Every module that takes its robot from twin.build_xml sees the ORCA arm inside this block."""
    prev, twin.build_xml = twin.build_xml, build_xml
    try:
        yield
    finally:
        twin.build_xml = prev


class Reach(twin.Reacher):
    """The twin's IK for this hand. tau: approach direction, deg from the fingers toward the palm. A gripper has one approach;
    a hand picks a small object fingers-first (15°) to palm-first (75°), so callers may try several. floor: height the
    forearm, palm and thumb must stay 5 mm above (the twin has no contact with the floor or the table)."""

    def __init__(self, d, site="grasp_r"):
        self.tau, self.floor, self.on_hook = 0.0, None, False
        with orca():
            super().__init__(d)
        self.site = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, site)
        self.on_hook = site.startswith("hook")
        self.fore = self.m.body("fore_r").id
        ids = [self.m.body(n).id for n in ("fore_r", "wrist_r", "hand_r")]
        self.low = [g for g in range(self.m.ngeom) if self.m.geom_bodyid[g] in ids and self.m.geom_type[g] == 6]
        self.low = [g for g in self.low if abs(self.m.geom_rgba[g][0] - .9) > .01 or self.m.geom_size[g][0] < 0.033]     # not the fingers

    def fk(self, q):
        self.d.qpos[self.adr] = q
        mujoco.mj_kinematics(self.m, self.d)
        R = self.d.xmat[self.fore if self.on_hook else self.hand].reshape(3, 3)
        t = math.radians(self.tau)
        a = -R[:, 0] if self.on_hook else -(math.cos(t) * R[:, 2] + math.sin(t) * R[:, 0])
        return self.d.site_xpos[self.site].copy(), a

    def _accept(self, x):
        if self.floor is not None:
            self.fk(x)
            for g in self.low:
                R, s = self.d.geom_xmat[g].reshape(3, 3), self.m.geom_size[g]
                if self.d.geom_xpos[g][2] - np.abs(R[2]) @ s < self.floor + 0.005:
                    return False
        self.fk(x)
        return super()._accept(x)


class Gripper(twin.Reacher):
    """The gripper arm under the same surface rule: forearm, wrist and hand hulls 5 mm above `floor`, the jaws themselves excepted."""
    floor = None

    def __init__(self, d):
        super().__init__(d)
        m, ids = self.m, [self.m.body(n).id for n in ("fore_r", "wrist_r", "hand_r")]
        self.pts = []
        for g in range(m.ngeom):
            if m.geom_bodyid[g] in ids and m.geom_type[g] == 7:
                k = m.geom_dataid[g]
                if "jaws" not in m.mesh(k).name:
                    self.pts.append((g, m.mesh_vert[m.mesh_vertadr[k]:m.mesh_vertadr[k] + m.mesh_vertnum[k]].copy()))

    def _accept(self, x):
        if self.floor is not None:
            self.fk(x)
            for g, v in self.pts:
                if (v @ self.d.geom_xmat[g].reshape(3, 3)[2]).min() + self.d.geom_xpos[g][2] < self.floor + 0.005:
                    return False
        self.fk(x)
        return super()._accept(x)
