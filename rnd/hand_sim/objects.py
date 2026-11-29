"""Household object set for grasp trials (reusable by rnd/tasks_sim). Each entry builds MJCF for a world placed at
the origin with a support surface (table / floor) top at z = 0, and says how it is grasped.

    o = OBJECTS["mug_body"]
    xml = o["xml"](mu)              # worldbody children (bodies with freejoints, static fixtures)
    o["grasp"]                      # centre (m), width (m), yaw (rad, jaw closing axis = world x rotated by yaw),
                                    # contact height above the support (m; 0 = as low as the gripper goes)
    o["check"]                      # "lift" | "cloth" | "drawer" (how trials.py scores it)

Sizes and masses are typical household values (ESTIMATE unless noted); friction μ is the pad↔object value of the task
table in rnd/hand_study.py (TPU / grip tape on the surface, ESTIMATE).
"""
from __future__ import annotations

import math


def _f(*v):
    return " ".join(f"{x:.6g}" for x in v)


def _free(name, pos, geoms, mu):
    return f'<body name="{name}" pos="{_f(*pos)}"><freejoint name="{name}"/>{geoms.format(mu=mu)}</body>'


def mug(mu, hollow=True):
    """Ø82 × 95 mug, 0.35 kg, wall 5 mm (16 wall segments + a floor), handle loop on +y."""
    g = ""
    r_mid, t, h = 0.0385, 0.005, 0.095
    n = 16
    for k in range(n):
        a = 2 * math.pi * k / n
        g += (f'<geom type="box" size="{_f(t / 2, r_mid * math.tan(math.pi / n) + 0.0006, h / 2)}" pos="{_f(r_mid * math.cos(a), r_mid * math.sin(a), h / 2)}" '
              f'euler="0 0 {math.degrees(a):.3f}" mass="{0.30 / n:.5f}" friction="{{mu}} 0.01 0.0005" condim="4" rgba=".9 .9 .85 1"/>')
    g += f'<geom type="cylinder" size="0.036 0.003" pos="0 0 0.003" mass="0.03" friction="{{mu}} 0.01 0.0005" rgba=".9 .9 .85 1"/>'
    g += (f'<geom type="capsule" fromto="0 0.041 0.075 0 0.068 0.075" size="0.006" mass="0.007" rgba=".9 .9 .85 1"/>'
          f'<geom type="capsule" fromto="0 0.068 0.075 0 0.068 0.025" size="0.006" mass="0.007" rgba=".9 .9 .85 1"/>'
          f'<geom type="capsule" fromto="0 0.068 0.025 0 0.041 0.025" size="0.006" mass="0.006" rgba=".9 .9 .85 1"/>')
    return _free("obj", (0, 0, 0.001), g, mu)


def _cyl(r, h, m, rgba=".2 .5 .8 1"):
    return lambda mu: _free("obj", (0, 0, h / 2 + 0.001),
                            f'<geom type="cylinder" size="{r} {h / 2}" mass="{m}" friction="{{mu}} 0.01 0.0005" condim="4" rgba="{rgba}"/>', mu)


def bottle(mu):
    """1 L PET bottle, full: Ø84 × 200 body (1.0 kg) + Ø30 × 50 neck/cap (0.1 kg)."""
    g = (f'<geom type="cylinder" size="0.042 0.1" pos="0 0 0.1" mass="1.0" friction="{{mu}} 0.01 0.0005" condim="4" rgba=".6 .8 .95 .8"/>'
         f'<geom type="cylinder" size="0.015 0.025" pos="0 0 0.225" mass="0.1" friction="{{mu}} 0.01 0.0005" condim="4" rgba=".2 .4 .9 1"/>')
    return _free("obj", (0, 0, 0.001), g, mu)


def _box(sx, sy, sz, m, rgba=".25 .25 .28 1"):
    return lambda mu: _free("obj", (0, 0, sz / 2 + 0.0005),
                            f'<geom type="box" size="{sx / 2} {sy / 2} {sz / 2}" mass="{m}" friction="{{mu}} 0.01 0.0005" condim="4" rgba="{rgba}"/>', mu)


def shoe(mu):
    """Shoe proxy: sole 260 × 95 × 25 (0.25 kg) + heel counter wall 6 × 80 × 70 at the back (−x) + toe block."""
    g = (f'<geom type="box" size="0.13 0.0475 0.0125" pos="0.11 0 0.0125" mass="0.25" friction="{{mu}} 0.01 0.0005" rgba=".35 .25 .2 1"/>'
         f'<geom type="box" size="0.003 0.04 0.035" pos="-0.017 0 0.06" mass="0.06" friction="{{mu}} 0.01 0.0005" condim="4" rgba=".35 .25 .2 1"/>'
         f'<geom type="box" size="0.05 0.045 0.03" pos="0.18 0 0.055" mass="0.14" friction="{{mu}} 0.01 0.0005" rgba=".35 .25 .2 1"/>')
    return _free("obj", (0, 0, 0.0005), g, mu)


def plate_rack(mu):
    """Ø260 × 3 dinner plate (0.55 kg) standing in a rack (two 30 mm posts each side)."""
    g = f'<geom type="cylinder" size="0.13 0.0015" euler="0 90 0" mass="0.55" friction="{{mu}} 0.01 0.0005" condim="4" rgba=".95 .95 .95 1"/>'
    rack = "".join(f'<geom type="box" size="0.002 0.08 0.015" pos="{sx * 0.006} 0 0.015" rgba=".5 .5 .55 1"/>' for sx in (-1, 1))
    return rack + _free("obj", (0, 0, 0.1305), g, mu)


def fork_arched(mu):
    """A real fork's arch (Fable review): tines 50 × 24 × 2 flat on the table, an 8 mm wide neck rising to 8 mm over 45 mm,
    a 12 mm handle falling back to the table over 100 mm; 45 g (ESTIMATE)."""
    def seg(x0, z0, x1, z1, w, t, m):
        a = math.degrees(math.atan2(z1 - z0, x1 - x0))
        ln = math.hypot(x1 - x0, z1 - z0)
        return (f'<geom type="box" size="{_f(ln / 2, w / 2, t / 2)}" pos="{_f((x0 + x1) / 2, 0, (z0 + z1) / 2)}" euler="0 {-a:.3f} 0" '
                f'mass="{m}" friction="{{mu}} 0.01 0.0005" condim="4" rgba=".75 .75 .78 1"/>')
    g = seg(-0.095, 0.001, -0.045, 0.001, 0.024, 0.002, 0.012) + seg(-0.045, 0.0015, 0.0, 0.0085, 0.008, 0.003, 0.010) + \
        seg(0.0, 0.0085, 0.10, 0.0015, 0.012, 0.003, 0.023)
    return _free("obj", (0, 0, 0.0002), g, mu)


def drawer(mu):
    """Drawer front at x 0.05…0.07, bar handle Ø12 at a 30 mm stand-off (bar centre x 0.02), z 0.30; opening = −x,
    30 N friction (ESTIMATE), damping."""
    return ('<body name="drawer" pos="0 0 0"><joint name="drawer" type="slide" axis="-1 0 0" range="0 0.3" frictionloss="30" damping="20"/>'
            '<geom type="box" size="0.01 0.2 0.1" pos="0.06 0 0.30" mass="2" rgba=".7 .6 .45 1"/>'
            f'<geom type="capsule" fromto="0.02 -0.06 0.30 0.02 0.06 0.30" size="0.006" mass="0.05" friction="{mu} 0.01 0.0005" condim="4" rgba=".7 .7 .72 1"/>'
            '<geom type="box" size="0.015 0.004 0.004" pos="0.035 -0.058 0.30" mass="0.01" rgba=".7 .7 .72 1"/>'
            '<geom type="box" size="0.015 0.004 0.004" pos="0.035 0.058 0.30" mass="0.01" rgba=".7 .7 .72 1"/></body>')


def cloth(n=15, spacing=0.01, mass=0.08, z=0.002, name="cloth"):
    """Flex cloth (MuJoCo 2-D flexcomp, inextensible edges, no bending stiffness: a towel/T-shirt proxy, ≈ 2 mm
    thick contact). A rough stand-in; see the study's limits."""
    return lambda mu: (f'<flexcomp name="{name}" type="grid" count="{n} {n} 1" spacing="{spacing} {spacing} {spacing}" pos="0 0 {z}" '
                       f'radius="0.001" dim="2" mass="{mass}" rgba=".3 .55 .85 1">'
                       f'<edge equality="true" damping="0.002"/>'
                       f'<contact condim="3" solref="0.003 1" selfcollide="none" friction="{mu} 0.01 0.0005"/></flexcomp>')


OBJECTS = {
    "mug_body": dict(label="mug body Ø82 (0.35 kg)", xml=lambda mu: mug(mu), mu=0.5,
                     grasp=dict(c=(0, 0, 0.06), w=0.082, yaw=0.0, h=0.06), check="lift", task="mug body Ø 82"),
    "mug_rim": dict(label="mug by the rim wall (5 mm)", xml=lambda mu: mug(mu), mu=0.5,
                    grasp=dict(c=(-0.0385, 0, 0.08), w=0.005, yaw=0.0, h=0.08), check="lift", task="mug rim (wall 5 mm)"),
    "bottle_neck": dict(label="1 L bottle by the neck Ø30 (1.1 kg)", xml=bottle, mu=0.5,
                        grasp=dict(c=(0, 0, 0.225), w=0.030, yaw=0.0, h=0.225), check="lift", task="1 L bottle, full, by the neck Ø 30"),
    "glass_rack": dict(label="glass Ø75, wet (0.25 kg)", xml=_cyl(0.0375, 0.10, 0.25, ".8 .9 .95 .7"), mu=0.4,
                       grasp=dict(c=(0, 0, 0.06), w=0.075, yaw=0.0, h=0.06), check="lift", task="glass inverted in the upper rack Ø 75"),
    "remote": dict(label="remote flat 180 × 48 × 22 (0.15 kg)", xml=_box(0.18, 0.048, 0.022, 0.15), mu=0.6,
                   grasp=dict(c=(0, 0, 0.011), w=0.048, yaw=math.pi / 2, h=0.011), check="lift", task="TV remote, flat on a table (48 × 22)"),
    "shoe_heel": dict(label="shoe by the heel counter (6 mm wall)", xml=shoe, mu=0.6,
                      grasp=dict(c=(-0.017, 0, 0.085), w=0.006, yaw=0.0, h=0.085), check="lift", task="shoe (heel counter wall 6 mm)"),
    "plate_rack": dict(label="plate rim in a rack (3 mm)", xml=plate_rack, mu=0.4,
                       grasp=dict(c=(0, 0, 0.255), w=0.003, yaw=0.0, h=0.255), check="lift", task="dinner plate rim, in a rack (3 mm)"),
    "fork_flat": dict(label="flat utensil 22 × 3 (worst case)", xml=_box(0.19, 0.022, 0.003, 0.04, ".75 .75 .78 1"), mu=0.5,
                      grasp=dict(c=(0, 0, 0.0), w=0.022, yaw=math.pi / 2, h=0.0), check="lift", task="fork / spoon flat on a table (3 × 22)"),
    "fork_arched": dict(label="fork, arched neck (8 mm wide, 5–8 mm up)", xml=fork_arched, mu=0.5,
                        grasp=dict(c=(-0.01, 0, 0.0), w=0.008, yaw=math.pi / 2, h=0.0), check="lift", task="fork / spoon flat on a table (3 × 22)"),
    "towel_edge": dict(label="towel edge flat on a table", xml=cloth(15, 0.01, 0.06), mu=0.7,
                       grasp=dict(c=(-0.06, 0, 0.0), w=0.004, yaw=0.0, h=0.0), check="cloth", task="towel edge on a table"),
    "sock": dict(label="sock-size cloth, crumpled", xml=cloth(9, 0.012, 0.04, z=0.03, name="cloth"), mu=0.7, settle=0.6,
                 grasp=dict(c=(0, 0, 0.0), w=0.006, yaw=0.0, h=0.0), check="cloth", task="sock (floor)"),
    "drawer": dict(label="drawer bar handle Ø12, 30 N", xml=drawer, mu=0.6, table=False,
                   grasp=dict(c=(0.02, 0, 0.30), w=0.012, yaw=0.0, h=0.30, approach="front", power=True), check="drawer",
                   task="drawer bar handle Ø12, 30 mm stand-off"),
}
