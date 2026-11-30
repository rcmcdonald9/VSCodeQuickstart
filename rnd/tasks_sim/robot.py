"""Whole-robot model for the task simulations (W23b): dynamic MuJoCo model, two-arm IK, supervisor caps.

Built from the kinematic twin (rnd/twin.build_xml: CAD hulls, CAD masses, joint ranges), read-only:
- **Base:** planar x / y / yaw joints, each a position servo force-limited to what the four GIM omni wheels give
  (rnd/sim.wheel_limits). The base does not touch the floor in the model; tipping is measured (ZMP, runner.py).
- **Arm joints:** torque actuators limited to each joint's **peak** (motor × belt × η, rnd/arm_sizing.capacity), driven
  by a computed-torque law inside the supervisor's gain caps (kp ≤ KP_MAX 60 N·m/rad, kd ≤ KD_MAX 3, sw/safety.py) plus
  the model's gravity / Coriolis / inertia feed-forward and the planner's payload estimate; the shoulder balancer
  (τ = K·sin pitch) is a passive force. Reflected rotor inertia (armature) and Coulomb friction from
  rnd/twin.ACTUATOR_DATASHEET. Wrist roll: STS3215 position servo. Lift: GIM6010-8 on the 20T HTD pulley.
- **Gripper (W28b): the drawn rack1 parallel jaw** (rnd/parts/gripper_rack.py, PIP_GRIPPER=rack1, the default): the
  fixed finger (pad face x = +30 mm, 10 mm thick, 22 wide, the last 10 mm chamfered to a 2 mm tip at z −168, a 4 mm
  V-groove at the root) with the D21 hook lip on its back (W29a: a 13.5 mm seat past the 4 mm plate at z −159 and a
  2.5 × 2 mm up-stand at its end, x 40 → 60, 22 wide, the underside −166 rising to −162; W25b's: x 40 → 49, top −158), and the
  moving finger on a carriage (the STS3215 rides it, its Ø36 pinion rolling on the fixed rack under the 194 mm base
  plate): a slide joint, opening 0 … 110 mm, the moving face at x = 30 − opening. Hard geometry as drawn: base plate,
  rods, rack, end block, −X end wall + garage, camera + cheeks (static side, −Y), carriage, pinion shroud, pull lip.
  Contact classes from rnd/hand_sim (pads / hard), grip 30 N (hold; ≈ 0.54 N·m on the Ø36), closing at ≤ 15 N and
  ≤ 50 mm/s over the last 25 mm (hand_study §5 R17 rule). Masses FROM CAD: the moving body 91.5 g (carriage + finger +
  shroud + pinion + STS3215) at its CAD COM; the rest of the twin's hand mass placed so the hand's own roll moment at full
  opening is the CAD's 0.113 N·m (gripper_rack_dep.json); params carries the +51 g (gripper_dm). GRIPPER = "pivot" keeps
  W23b/W25a's model (fixed fin-ray face x = +21 mm with the D21 hook foot under its tip, the moving jaw on the servo horn,
  44 mm at the root / 60–70 mm at the tips) for comparison.
"""
from __future__ import annotations

import dataclasses
import math
import os
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares

os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco  # noqa: E402

from .. import twin  # noqa: E402
from ..arm_sizing import capacity  # noqa: E402
from ..params import BASELINE, act, with_arm_motors  # noqa: E402
from ..sim import wheel_limits  # noqa: E402

ARM = ("pitch", "roll", "yaw", "elbow", "wpitch", "wroll")
FULL = {"pitch": "shoulder_pitch", "roll": "shoulder_roll", "yaw": "upper_yaw", "elbow": "elbow", "wpitch": "wrist_pitch", "wroll": "wrist_roll"}
MIRROR = {"pitch": 1, "roll": 1, "yaw": -1, "elbow": 1, "wpitch": 1, "wroll": -1}    # left arm = mirror of the right (rnd/tip.py)
SIDES = ("r", "l")
MOTOR_SETS = {"gim6010": "default (GIM6010-8 pitch 3:1 / elbow 2:1)", "d20": "D20 (GIM8108-8 pitch + elbow, 3:1)"}

GRIPPER = "rack1"                    # task-sim hand model (W28b): "rack1" = the drawn (a′) jaw; "pivot" = W23b/W25a's (comparison)

# ---- rack1 (W28b), CAD hand frame in mm (origin on the wrist-pitch axis; the twin's hand body is 40 mm lower: z + 40).
# FROM rnd/parts/gripper_rack.r1_geom() (checked by check_r1(): building the CAD needs build123d, too heavy per worker).
R1 = dict(F=30.0, zb=-100.4, zp=-106.4, z_rod=-117.4, rod_y=(-12.0, 6.0), rod_x=(-144.1, 38.0), c_top=-112.4, c_bot=-149.65,
          c_y=(-24.2, 13.4), c_len=48.6, x0=-144.6, x1=44.0, y_plate=(-30.5, 32.0), z_sh=(-157.15, -120.65), y_sh=(26.5, 28.0),
          rack_x=(-111.22, 17.62), y_pin=(17.0, 25.0), z_pitch=-117.65, garage=34.0, wall=4.0, z_s=-135.65, r_p=18.0,
          stroke=110.0, z_tip=-168.0, t=10.0, w=22.0, tip=2.0, v_top=4.0, v_len=28.0, hook_proud=20.0, hook_h=7.0,
          hook_above=2.0, hook_plate=4.0, hook_seat=13.5, hook_stand=(2.5, 2.0), hook_rise=4.0, hook_top=-118.6,
          cam=((16.1, 43.9), (-66.1, -33.9), (-102.6, -71.4)))
# W29a hook lip (gripper_rack.HOOK / hook_geom): hook_proud from the finger back; hook_h = the seat over the underside at the
# plate; hook_seat = the clear seat past the plate; hook_stand = (thickness, height) of the up-stand at its end; hook_rise =
# the underside's rise toward the end (modelled as the outer half of the lip hook_rise / 2 thinner)
# masses FROM CAD (gripper_rack.r1_parts volumes, PETG-CF 1.30 g/cm³ at 70 %, STS3215 55 g): the moving body (jaw_moving,
# grip_shroud, grip_pinion, pad_moving, grip_servo) and its COM relative to the moving pad face (mm)
R1_MOV = dict(mass=0.0915, com=(-29.9, -1.6, -134.3))
R1_ROLL_SELF = 0.113                 # N·m: the hand's own weight off the roll axis, jaw fully open (gripper_rack_dep.json)
R1_F_HOLD, R1_F_CLOSE = 30.0, 15.0   # N: grip hold (hand_study §5: 25–30 N) / closing force until an object is confirmed (R17)
R1_V_CLOSE, R1_SLOW = 0.050, 0.025   # m/s, m: closing speed over the last 25 mm before the expected contact (R17)


def check_r1():
    """Compare the R1 / R1_MOV constants with the CAD (rnd/parts/gripper_rack): a list of mismatches (empty = consistent)."""
    from ..parts import gripper_rack as G
    g = G.r1_geom()
    bad = [k for k in ("F", "zb", "zp", "z_rod", "c_top", "c_bot", "c_len", "x0", "x1", "z_pitch", "z_s", "r_p")
           if abs(g[k] - R1[k]) > 0.05]
    bad += [k for k in ("rod_y", "c_y", "y_plate", "z_sh", "y_sh", "rack_x", "y_pin") if max(abs(a - b) for a, b in zip(g[k], R1[k])) > 0.05]
    if abs(G.STROKE - R1["stroke"]) > 1e-6 or abs(G.Z_TIP - R1["z_tip"]) > 1e-6:
        bad.append("stroke / z_tip")
    H = G.HOOK                                                   # W29a: the hook lip too
    hk = dict(hook_proud=H["proud"], hook_h=H["h"], hook_above=H["above_tip"], hook_plate=H["plate_t"], hook_seat=H["seat"],
              hook_rise=H["rise"], hook_top=H["top"])
    bad += [k for k, v in hk.items() if abs(v - R1[k]) > 0.05]
    if max(abs(a - b) for a, b in zip((H["stand_t"], H["stand_h"]), R1["hook_stand"])) > 0.05:
        bad.append("hook_stand")
    P = {n: p for n, p, _ in G.r1_parts(G.STROKE)}
    rho = 1.30e-3 * 0.7
    parts = [(P[n].volume * rho, P[n].center()) for n in ("jaw_moving", "grip_shroud", "grip_pinion", "pad_moving")] + [(0.055 * 1000, P["grip_servo"].center())]
    m = sum(a for a, _ in parts)
    c = [sum(a * getattr(cc, ax) for a, cc in parts) / m for ax in "XYZ"]
    M = R1["F"] - G.STROKE
    if abs(m / 1000 - R1_MOV["mass"]) > 0.002 or max(abs(c[0] - M - R1_MOV["com"][0]), abs(c[1] - R1_MOV["com"][1]), abs(c[2] - R1_MOV["com"][2])) > 1.0:
        bad.append(f"moving mass / COM: CAD {m / 1000:.4f} kg at ({c[0] - M:.1f}, {c[1]:.1f}, {c[2]:.1f})")
    return bad


def tip_z():
    """Lowest point of the fingers (hand-body frame, m): rack1 the 2 mm tips; pivot the D21 hook foot (or the fin-ray tip)."""
    if GRIPPER == "rack1":
        return (R1["z_tip"] + 40.0) / 1000
    return HOOK["z"][1] if HOOK_FITTED else FIXED["z"][1]


def finger_half_w():
    """Half width of the fingers across the jaw plane (m): the lowest corner when the hand is tilted about the jaw axis."""
    return R1["w"] / 2000 if GRIPPER == "rack1" else 0.022


def jaw_open(width=None):
    """Joint command that opens the jaw: rack1 to width + 2 × 15 mm + 10 mm (hand_sim's touch-then-close rule) or fully."""
    if GRIPPER != "rack1":
        return JAW_OPEN
    if width is None:
        return R1["stroke"] / 1000
    return min(R1["stroke"] / 1000, width + 0.040)


def jaw_closed():
    return -0.004 if GRIPPER == "rack1" else JAW_CLOSED


# ---- pivot (W23b / W25a) gripper geometry, hand-body frame (the twin's hand body is 40 mm below the wrist-pitch axis; CAD z + 0.040)
FACE_X = 0.030                       # fixed contact face: rack1 pad face x 30 mm (set_gripper() puts the pivot's 0.021 back)
FACE_X_PIVOT = 0.021                 # fixed fin-ray contact face (hand.py fin_ray face_x 21)
FIXED = dict(x=(0.021, 0.039), z=(-0.091, -0.128), y=0.014)           # CAD z −131 … −168
HOOK = dict(x=(0.012, 0.0475), z=(-0.128, -0.136), y=0.0205)          # D21 hook foot: 9 mm past the face, 8 mm high
SHAFT = (-0.024, -0.0834)            # moving-jaw hinge (x, z): CAD sx −24, zs −123.4
MOVING = dict(x=(-0.0135, 0.0045), z=(-0.025, -0.0446), y=(-0.006, 0.022))   # relative to the shaft (fin_ray face 4.5, depth 18)
JAW_OPEN, JAW_CLOSED = math.radians(-40), math.radians(65)
JAW_TAU = (0.98, 2.94)               # STS3215 rated / stall (N·m)
PALM = dict(pos=(0.005, 0, -0.0654), size=(0.052, 0.023, 0.005))      # grip base plate 104 × 46 × 10 (CAD zb − 5)
HOOK_FITTED = True                   # the D21 hook foot on each fixed jaw (always fitted in the CAD); False: a study variant
KP, KD = 60.0, 3.0                   # sw/safety.py KP_MAX / KD_MAX (N·m/rad, N·m·s/rad at the joint)


def design(motors="gim6010", lift_plus=0.0):
    """The robot as designed (params), with a motor set; lift_plus (m): a design variant with the lift travel and the
    mast extended by that much (shoulder top 1.05 → 1.05 + lift_plus, overall height + lift_plus). Variants are
    studies only: nothing here changes params."""
    d = BASELINE if motors == BASELINE.arm.arm_motors else with_arm_motors(BASELINE, motors)
    if lift_plus:
        d = dataclasses.replace(d, upper=dataclasses.replace(d.upper, lift_max=d.upper.lift_max + lift_plus,
                                                             spine_len=d.upper.spine_len + lift_plus))
    return d


def joint_limits(d):
    """{joint: (rated, peak, speed rad/s)} at the joint output (wrist roll: the STS3215; lift in N, m/s)."""
    out = {}
    for j in ARM:
        if j == "wroll":
            a = act(d.arm.joints["wrist_roll"][0]); out[j] = (a["rated"], a["peak"], a["speed"])
        else:
            _, _, rated, peak, spd = capacity(d, FULL[j]); out[j] = (rated, peak, spd)
    g = act(d.upper.lift_motor)
    out["lift"] = (g["rated"] / 0.0159, g["peak"] / 0.0159, g["speed"] * 0.0159)
    return out


def jaw_gap(q, z):
    """Gap (m) between the moving fin-ray face and the fixed face at hand-body height z, moving jaw at angle q (rad)."""
    dz = z - SHAFT[1]                                    # below the shaft (negative)
    x = SHAFT[0] + MOVING["x"][1] * math.cos(q) - dz * math.sin(q)   # point on the moving face (rotation about −Y by q)
    return FACE_X_PIVOT - x


def set_gripper(name):
    """Select the task-sim hand model ("rack1" | "pivot") for the next model built."""
    global GRIPPER, FACE_X
    assert name in ("rack1", "pivot"), name
    GRIPPER = name
    FACE_X = R1["F"] / 1000 if name == "rack1" else FACE_X_PIVOT


def _bx(parent, name, lo, hi, cls, extra):
    """Box from CAD bounds (mm, hand frame) into a body whose frame is CAD + (dx, 0, dz) mm: extra = dict(off=(dx, dz), **attrs)."""
    dx, dz = extra.get("off", (0.0, 40.0))
    a = {k: v for k, v in extra.items() if k != "off"}
    c = [((lo[0] + hi[0]) / 2 + dx) / 1000, (lo[1] + hi[1]) / 2 / 1000, ((lo[2] + hi[2]) / 2 + dz) / 1000]
    h = [abs(hi[i] - lo[i]) / 2000 for i in range(3)]
    return ET.SubElement(parent, "geom", name=name, type="box", pos=" ".join(f"{v:.6g}" for v in c), size=" ".join(f"{v:.6g}" for v in h),
                         **{"class": cls}, **a)


def gripper_assets(root):
    """rack1: the hand_sim contact classes (pads / hard) as <default> classes and the finger prism meshes (both hands)."""
    if GRIPPER != "rack1":
        return
    from ..hand_sim.grippers import CAD_GRIPPERS, _prism
    g = CAD_GRIPPERS["cad_rack1"]
    de = root.find("default")
    if de is None:
        de = ET.Element("default")
        root.insert(1, de)
    if de.find("default[@class='pad']") is None:
        for e in ET.fromstring(f"<d>{g.defaults(0.7)}</d>"):            # pad μ 0.7 (silicone / EPDM, hand_sim's default)
            de.append(e)
    asset = root.find("asset")
    for side in SIDES:
        for nm, (face, back, z_top) in _finger_specs().items():
            for k, pc in enumerate(_finger_pieces(face, back, z_top)):
                for e in ET.fromstring(f"<a>{_prism(f'{nm}{k}_{side}', pc, -R1['w'] / 2, R1['w'] / 2)}</a>"):
                    asset.append(e)


def _finger_specs():
    """{name: (pad face x, back direction, root z)} in the CAD hand frame (mm); the moving finger in its own frame (face x 0)."""
    return {"r1fix": (R1["F"], 1, -118.0), "r1mov": (0.0, -1, R1["c_top"])}


def _finger_pieces(face, s, z_top):
    """Convex x-z pieces of a rack1 finger (gripper_rack.finger): 10 mm thick, 4 mm V-groove from 4 mm under the end block's
    bottom (z −122, both fingers) over 28 mm, the last 10 mm chamfered on the outer face to a 2 mm tip at z −168."""
    t, tip, zt = R1["t"], R1["tip"], R1["z_tip"]
    v0 = -118.0 - R1["v_top"]
    v1 = v0 - R1["v_len"]
    vm = (v0 + v1) / 2
    X = lambda u: face + s * u
    return [[(X(0), z_top), (X(t), z_top), (X(t), v0), (X(0), v0)],
            [(X(0), v0), (X(t), v0), (X(t), vm), (X(4.0), vm)],
            [(X(4.0), vm), (X(t), vm), (X(t), v1), (X(0), v1)],
            [(X(0), v1), (X(t), v1), (X(t), zt + 10.0), (X(tip), zt), (X(0), zt)]]


def _hand_xml_rack1(hand, side, collide=True):
    """The drawn rack1 gripper in the twin's hand (wrist-roll) body: the twin's gripper hulls off, the CAD parts as
    primitives (hard) + the finger prisms (pads), the moving finger on a slide joint (opening 0 … 110 mm)."""
    for g in list(hand.findall("geom")):
        if g.get("type") == "mesh" and any(k in (g.get("mesh") or "") for k in ("jaws", "gripbase")):
            g.set("contype", "0"); g.set("conaffinity", "0"); g.set("group", "3")
    pay = hand.find(f"body[@name='payload_{side}']")
    if pay is not None:
        hand.remove(pay)
    ct = "1" if collide else "0"
    A = dict(contype=ct, conaffinity="0", mass="0")
    G = R1
    # mass: the moving body carries R1_MOV; the rest of the twin's hand box moves in x so the hand's own roll moment at full
    # opening is the CAD's (R1_ROLL_SELF)
    for g in hand.findall("geom"):
        if g.get("type") == "box" and float(g.get("mass", "0")) > 0.1:
            m_box = float(g.get("mass"))
            m_s = m_box - R1_MOV["mass"]
            x_mov = (G["F"] - G["stroke"] + R1_MOV["com"][0]) / 1000
            x_s = (-R1_ROLL_SELF / 9.81 - R1_MOV["mass"] * x_mov) / m_s
            p = [float(v) for v in g.get("pos").split()]
            g.set("mass", f"{m_s:.4f}"); g.set("pos", f"{x_s:.5f} {p[1]} {p[2]}")
    for nm, lo, hi in (
            ("plate", (G["x0"], G["y_plate"][0], G["zp"]), (G["x1"], G["y_plate"][1], G["zb"])),
            ("spindle", (-12.0, -12.0, G["zb"]), (12.0, 12.0, -83.0)),                    # roll spindle / dog over the plate
            ("endwall", (G["x0"], G["y_plate"][0], G["c_bot"] - 4.0), (G["x0"] + G["wall"], G["y_plate"][1], G["zp"])),
            ("garage", (G["x0"], G["c_y"][0] - 4.5, G["z_sh"][0] - 4.0), (G["x0"] + G["garage"], G["y_plate"][1], G["zp"])),
            ("rack", (G["rack_x"][0], G["y_pin"][0], G["z_pitch"] - 1.0), (G["rack_x"][1], G["y_pin"][1], G["zp"])),
            ("endblock", (G["F"], G["c_y"][0], -118.0), (G["x1"], G["y_pin"][0] - 2.0, G["zp"])),
            ("hookplate", (G["F"] + G["t"], -G["w"] / 2, G["z_tip"] + G["hook_above"]), (G["F"] + G["t"] + G["hook_plate"], G["w"] / 2, G["hook_top"])),
            ("hooklip", (G["F"] + G["t"], -G["w"] / 2, G["z_tip"] + G["hook_above"]),
             (G["F"] + G["t"] + G["hook_plate"] + G["hook_seat"] / 2, G["w"] / 2, G["z_tip"] + G["hook_above"] + G["hook_h"])),
            ("hooklip2", (G["F"] + G["t"] + G["hook_plate"] + G["hook_seat"] / 2, -G["w"] / 2, G["z_tip"] + G["hook_above"] + G["hook_rise"] / 2),
             (G["F"] + G["t"] + G["hook_proud"], G["w"] / 2, G["z_tip"] + G["hook_above"] + G["hook_h"])),
            ("hookstand", (G["F"] + G["t"] + G["hook_proud"] - G["hook_stand"][0], -G["w"] / 2, G["z_tip"] + G["hook_above"] + G["hook_h"]),
             (G["F"] + G["t"] + G["hook_proud"], G["w"] / 2, G["z_tip"] + G["hook_above"] + G["hook_h"] + G["hook_stand"][1])),
            ("cam", (G["cam"][0][0], G["cam"][1][0], G["cam"][2][0]), (G["cam"][0][1], G["cam"][1][1], G["cam"][2][1])),
            ("cheek0", (12.0, -60.0, -104.4), (17.0, -30.5, -94.0)), ("cheek1", (43.0, -60.0, -104.4), (48.0, -30.5, -94.0))):
        _bx(hand, f"g{nm}_{side}", lo, hi, "hard", A)
    for k, y in enumerate(G["rod_y"]):
        z = (G["z_rod"] + 40) / 1000
        ET.SubElement(hand, "geom", name=f"grod{k}_{side}", type="cylinder", size="0.003",
                      fromto=f"{G['rod_x'][0] / 1000} {y / 1000} {z} {G['rod_x'][1] / 1000} {y / 1000} {z}", **{"class": "hard"}, **A)
    for k in range(4):
        ET.SubElement(hand, "geom", name=f"gfix{k}_{side}", type="mesh", mesh=f"r1fix{k}_{side}", pos="0 0 0.04", **{"class": "pad"}, **A)
    # moving body: frame = CAD frame shifted to the moving pad face (x = F + 0.5 mm at opening 0); geoms at z + 40
    jb = ET.SubElement(hand, "body", name=f"jaw_{side}", pos=f"{(G['F'] + 0.5) / 1000} 0 0")
    ET.SubElement(jb, "joint", name=f"jaw_{side}", type="slide", axis="-1 0 0", range=f"0 {(G['stroke'] + 0.5) / 1000}", damping="3", armature="0.05")
    c = R1_MOV["com"]
    ET.SubElement(jb, "inertial", pos=f"{c[0] / 1000} {c[1] / 1000} {(c[2] + 40) / 1000}", mass=f"{R1_MOV['mass']}", diaginertia="4e-5 4e-5 4e-5")
    for k in range(4):
        ET.SubElement(jb, "geom", name=f"gmov{k}_{side}", type="mesh", mesh=f"r1mov{k}_{side}", pos="0 0 0.04", **{"class": "pad"}, **A)
    for nm, lo, hi in (
            ("carriage", (-G["t"] - G["c_len"], G["c_y"][0], G["c_bot"]), (-G["t"], G["c_y"][1], G["c_top"])),
            ("root", (-G["t"], G["c_y"][0], -118.0), (0.0, G["c_y"][1], G["c_top"])),
            ("shroud", (-44.0, G["c_y"][1], G["z_sh"][0]), (0.0, G["y_sh"][1], G["z_s"] + G["r_p"] + 1.0)),
            ("pull", (-G["t"] - 3.0, -G["w"] / 2, G["z_tip"] + 12.0), (-G["t"], G["w"] / 2, G["z_tip"] + 16.0))):
        _bx(jb, f"gm{nm}_{side}", lo, hi, "hard", A)
    ET.SubElement(hand, "site", name=f"tool_{side}", pos=f"{FACE_X} 0 -0.116", size="0.004", rgba="0 1 0 .5")


def _hand_xml(hand, side, collide=True):
    """Replace the twin's hand collision with the gripper model in force (GRIPPER)."""
    if GRIPPER == "rack1":
        return _hand_xml_rack1(hand, side, collide)
    return _hand_xml_pivot(hand, side, collide)


def _hand_xml_pivot(hand, side, collide=True):
    """W23b / W25a: the CAD pivot jaw primitives (a convex hull of both jaws fills the gap)."""
    for g in list(hand.findall("geom")):
        if g.get("type") == "mesh" and "jaws" in (g.get("mesh") or ""):
            g.set("contype", "0"); g.set("conaffinity", "0"); g.set("group", "3")
    pay = hand.find(f"body[@name='payload_{side}']")
    if pay is not None:
        hand.remove(pay)
    ct = "1" if collide else "0"
    fr = dict(friction="0.9 0.02 0.002", condim="6", solref="0.005 1", solimp="0.95 0.99 0.001", contype=ct, conaffinity="0")
    (x0, x1), (z0, z1) = FIXED["x"], FIXED["z"]
    ET.SubElement(hand, "geom", name=f"jawfix_{side}", type="box", size=f"{(x1 - x0) / 2} {FIXED['y']} {abs(z1 - z0) / 2}",
                  pos=f"{(x0 + x1) / 2} 0 {(z0 + z1) / 2}", mass="0.001", rgba=".95 .5 .1 1", **fr)
    (x0, x1), (z0, z1) = HOOK["x"], HOOK["z"]
    if HOOK_FITTED:
        ET.SubElement(hand, "geom", name=f"hook_{side}", type="box", size=f"{(x1 - x0) / 2} {HOOK['y']} {abs(z1 - z0) / 2}",
                      pos=f"{(x0 + x1) / 2} 0 {(z0 + z1) / 2}", mass="0.001", rgba=".2 .2 .2 1", **fr)
    ET.SubElement(hand, "geom", name=f"palm_{side}", type="box", size=" ".join(map(str, PALM["size"])),
                  pos=" ".join(map(str, PALM["pos"])), mass="0.001", rgba=".9 .9 .9 1", **fr)
    jb = ET.SubElement(hand, "body", name=f"jaw_{side}", pos=f"{SHAFT[0]} 0 {SHAFT[1]}")
    ET.SubElement(jb, "joint", name=f"jaw_{side}", axis="0 -1 0", range=f"{math.degrees(JAW_OPEN):.1f} {math.degrees(JAW_CLOSED):.1f}",
                  damping="0.02", armature="0.002")
    (x0, x1), (z0, z1), (y0, y1) = MOVING["x"], MOVING["z"], MOVING["y"]
    ET.SubElement(jb, "geom", name=f"jawmov_{side}", type="box", size=f"{(x1 - x0) / 2} {(y1 - y0) / 2} {abs(z1 - z0) / 2}",
                  pos=f"{(x0 + x1) / 2} {(y0 + y1) / 2} {(z0 + z1) / 2}", mass="0.02", rgba=".15 .15 .15 1", **fr)
    ET.SubElement(jb, "geom", type="box", size="0.004 0.012 0.013", pos="-0.006 0.01 -0.012", mass="0.001", rgba=".15 .15 .15 1",
                  contype="0", conaffinity="0")
    ET.SubElement(hand, "site", name=f"tool_{side}", pos=f"{FACE_X_PIVOT} 0 -0.116", size="0.004", rgba="0 1 0 .5")


def build_xml(d, extra_world="", extra_assets="", extra_root="", timestep=0.002):
    """Dynamic MJCF: the twin + base joints + jaws + actuators. extra_world: furniture / objects (XML string)."""
    root = ET.fromstring(twin.build_xml(d))
    world = root.find("worldbody")
    for g in world.findall("geom"):
        if g.get("type") == "plane":
            g.set("contype", "2"); g.set("conaffinity", "3"); g.set("friction", "0.8 0.01 0.001"); g.set("name", "floor")
        elif g.get("name") == "table":
            world.remove(g)
    robot = world.find("body[@name='robot']")
    for i, (n, t, ax) in enumerate((("base_x", "slide", "1 0 0"), ("base_y", "slide", "0 1 0"), ("base_yaw", "hinge", "0 0 1"))):
        robot.insert(i, ET.Element("joint", name=n, type=t, axis=ax, damping="30" if t == "slide" else "10"))
    for g in robot.iter("geom"):
        if g.get("contype") != "0":
            g.set("contype", "1"); g.set("conaffinity", "0")
    gripper_assets(root)
    for side in SIDES:
        _hand_xml(robot.find(f".//body[@name='hand_{side}']"), side)
    # joint friction / armature (reflected rotor inertia) from the datasheet actuator model
    for side in SIDES:
        for j in ARM:
            jt = robot.find(f".//joint[@name='{j}_{side}']")
            am = twin.actuator_model(j)
            jt.set("armature", f"{am['armature']}"); jt.set("frictionloss", f"{am['coulomb_nm']}")
    lim = joint_limits(d)
    acts = ET.SubElement(root, "actuator")
    wl = wheel_limits(d)
    for n in ("base_x", "base_y"):
        ET.SubElement(acts, "position", name=f"a_{n}", joint=n, kp="4000", kv="800", forcerange=f"{-wl['fx_peak']:.0f} {wl['fx_peak']:.0f}")
    ET.SubElement(acts, "position", name="a_base_yaw", joint="base_yaw", kp="1500", kv="250", forcerange=f"{-wl['tz_peak']:.0f} {wl['tz_peak']:.0f}")
    ET.SubElement(acts, "motor", name="a_lift", joint="lift", ctrllimited="true", ctrlrange=f"{-lim['lift'][1]:.0f} {lim['lift'][1]:.0f}")   # PD + gravity feed-forward (runner)
    for side in SIDES:
        for j in ARM:
            pk = lim[j][1]
            if j == "wroll":
                ET.SubElement(acts, "position", name=f"a_{j}_{side}", joint=f"{j}_{side}", kp="20", kv="0.6", forcerange=f"{-pk:.2f} {pk:.2f}")
            else:
                ET.SubElement(acts, "motor", name=f"a_{j}_{side}", joint=f"{j}_{side}", ctrllimited="true", ctrlrange=f"{-pk:.2f} {pk:.2f}")
        if GRIPPER == "rack1":                                        # hand_sim's parallel-jaw servo: 30 N over 2 mm
            ET.SubElement(acts, "position", name=f"a_jaw_{side}", joint=f"jaw_{side}", kp=f"{R1_F_HOLD / 0.002:.0f}", kv="40",
                          forcerange=f"{-R1_F_HOLD} {R1_F_HOLD}", ctrllimited="true", ctrlrange=f"-0.004 {R1['stroke'] / 1000}")
        else:
            ET.SubElement(acts, "position", name=f"a_jaw_{side}", joint=f"jaw_{side}", kp="8", kv="0.15",
                          forcerange=f"{-JAW_TAU[1]} {JAW_TAU[1]}")
    opt = root.find("option")
    opt.set("timestep", str(timestep)); opt.set("integrator", "implicitfast"); opt.set("cone", "elliptic"); opt.set("impratio", "10")
    ET.SubElement(opt, "flag", multiccd="enable")
    vis = root.find("visual")
    vis.find("global").set("offwidth", "1280"); vis.find("global").set("offheight", "960")
    if extra_assets:
        asset = root.find("asset")
        for e in ET.fromstring(f"<a>{extra_assets}</a>"):
            asset.append(e)
    if extra_world:
        for e in ET.fromstring(f"<w>{extra_world}</w>"):
            world.append(e)
    if extra_root:
        for e in ET.fromstring(f"<r>{extra_root}</r>"):
            root.append(e)
    return ET.tostring(root, encoding="unicode")


# ---------------------------------------------------------------------------------------------------------------- IK
class Kin:
    """Kinematic two-arm IK on the twin (CAD hulls for self-collision) with the task's furniture for clearance checks.
    q vector: [lift, pitch_r … wroll_r, pitch_l … wroll_l] (13). Base pose (x, y, yaw) is set, not solved."""
    N_PLACED = 6                 # W46a: boxes available to model a load being set down (Kin.placed)
    PLACED_CLEAR = 0.010         # the arm links' clearance to it (m): the load clearance of the held box
    LIFT_SCAN = True             # W46a: solve() retries a pose whose every solution collides with the lift held higher
    _placed_set = False

    def __init__(self, d, furniture_xml="", furn_clear=0.004):
        root = ET.fromstring(twin.build_xml(d))
        world = root.find("worldbody")
        for g in world.findall("geom"):
            if g.get("name") == "table":
                world.remove(g)
        robot = world.find("body[@name='robot']")
        for i, (n, t, ax) in enumerate((("base_x", "slide", "1 0 0"), ("base_y", "slide", "0 1 0"), ("base_yaw", "hinge", "0 0 1"))):
            robot.insert(i, ET.Element("joint", name=n, type=t, axis=ax))
        gripper_assets(root)
        for side in SIDES:
            hand = robot.find(f".//body[@name='hand_{side}']")
            _hand_xml(hand, side, collide=True)
            if GRIPPER == "rack1":                            # rack1: the moving finger at its planned opening (jaw_q, fk())
                continue
            jb = hand.find(f"body[@name='jaw_{side}']")
            hand.remove(jb)                                   # jaws open, rigid: a box over the open moving jaw's sweep
            ET.SubElement(hand, "geom", name=f"jawenv_{side}", type="box", size="0.009 0.014 0.011",
                          pos=f"{SHAFT[0] - 0.012} 0.008 {SHAFT[1] - 0.034}", rgba=".2 .2 .2 1")
        for g in robot.iter("geom"):
            if g.get("contype") != "0":
                g.set("contype", "1"); g.set("conaffinity", "1")
        ET.SubElement(world, "geom", name="floor", type="box", pos="0 0 -0.05", size="6 6 0.05", contype="2", conaffinity="1", rgba="0 0 0 0")
        hb = ET.SubElement(world, "body", name="held", mocap="true", pos="0 0 -20")
        ET.SubElement(hb, "geom", name="held", type="box", size="0.6 0.6 0.6", contype="2", conaffinity="1", rgba="0 1 0 .3", margin="0.01")
        # W25a: the carried object against the furniture too (the shelf box hit the boards on a transfer in W23b's runs)
        ET.SubElement(hb, "geom", name="heldf", type="box", size="0.6 0.6 0.6", contype="4", conaffinity="0", rgba="0 1 0 .3", margin=str(furn_clear))
        # W45a: a disc-shaped load (the kitchen plate) as a cylinder (axis = its local z), not its inscribed square: the square
        # left 40 mm of the Ø270 plate unchecked and the plate scraped the dishwasher top and tub on the transfer to the slot
        hc = ET.SubElement(world, "body", name="heldc", mocap="true", pos="0 0 -20")
        ET.SubElement(hc, "geom", name="heldc", type="cylinder", size="0.6 0.6", contype="2", conaffinity="1", rgba="0 1 0 .3", margin="0.01")
        ET.SubElement(hc, "geom", name="heldcf", type="cylinder", size="0.6 0.6", contype="4", conaffinity="0", rgba="0 1 0 .3", margin=str(furn_clear))
        # W46a: a load the hands are setting down or releasing (the basket on the floor) as its walls, not the held box: boxes
        # placed in the world (Kin.placed), checked against the arm links with the load clearance (hands and base excluded)
        # (one mocap body each, compiled large and resized at use, as the held box: the broadphase keeps the compiled bounds)
        for k in range(self.N_PLACED):
            pb = ET.SubElement(world, "body", name=f"placed{k}", mocap="true", pos="0 0 -20")
            ET.SubElement(pb, "geom", name=f"placed{k}", type="box", size="0.6 0.6 0.6", contype="2", conaffinity="1",
                          rgba="1 .5 0 .3", margin="0.05")
        if furniture_xml:
            for e in ET.fromstring(f"<w>{furniture_xml}</w>"):
                for g in e.iter("geom"):
                    g.set("contype", "2"); g.set("conaffinity", "5"); g.set("margin", str(furn_clear))
                world.append(e)
        self.m = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        self.d = mujoco.MjData(self.m)
        m = self.m
        jn = ["lift"] + [f"{j}_{s}" for s in SIDES for j in ARM]
        ids = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in jn]
        self.adr = np.array([m.jnt_qposadr[i] for i in ids])
        self.lo = np.array([m.jnt_range[i][0] for i in ids]); self.hi = np.array([m.jnt_range[i][1] for i in ids])
        mg = math.radians(3.0)                               # sw/safety.py: targets are clamped 3° inside every joint limit
        self.lo[1:] += mg; self.hi[1:] -= mg
        self.badr = [m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in ("base_x", "base_y", "base_yaw")]
        self.jaw_adr = {s: m.jnt_qposadr[j] for s in SIDES if (j := mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"jaw_{s}")) >= 0}
        self.jaw_q = {s: jaw_open() for s in self.jaw_adr}  # rack1: the planned opening of each moving finger (m)
        self.site = {s: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, f"grasp_{s}") for s in SIDES}
        self.hand = {s: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f"hand_{s}") for s in SIDES}
        self.robot = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "robot")
        self.furn_clear = furn_clear
        self.robot_bodies = set()
        for b in range(m.nbody):
            p = b
            while p > 0 and p != self.robot:
                p = m.body_parentid[p]
            if p == self.robot:
                self.robot_bodies.add(b)
        self.hand_bodies = {s: {b for b in self.robot_bodies if self._under(b, self.hand[s])} for s in SIDES}
        self.base = np.zeros(3)
        self.allow_hand_contact = set()          # sides whose hand may touch furniture (cloth pinch on the table)
        self.held = None                         # dict(half, off, sides[, yaw]): a carried object as a box obstacle
        self.roll_min = None                     # rad: a lower bound on both shoulder rolls (abduction: elbows out; W28b basket (c))
        self.n_random = 12                       # random IK restarts after the structured seeds
        self.held_gid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "held")
        self.heldf_gid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "heldf")
        self.heldc_gid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "heldc")
        self.heldcf_gid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "heldcf")
        self.placed = None                       # W46a: [(centre (3,) world, half (3,), yaw rad)] boxes of a load being set down
        self.placed_gids = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, f"placed{k}") for k in range(self.N_PLACED)]
        self.lift_min = None                     # W46a: a lower bound on the lift (m) while a set-down needs the elbows high
        self.furn_gids = [g for g in range(m.ngeom) if m.geom_bodyid[g] == 0 and m.geom_contype[g] == 2 and m.geom_conaffinity[g] == 5]

    def _under(self, b, top):
        while b > 0:
            if b == top:
                return True
            b = self.m.body_parentid[b]
        return False

    def set_base(self, xyyaw):
        self.base = np.asarray(xyyaw, float)

    def set_furn_clear(self, c):
        """The furniture clearance the checks demand (m; default 4 mm); returns the previous one (W46a: a transfer that sweeps
        an arm past a furniture edge can ask for more)."""
        old = self.furn_clear
        self.furn_clear = float(c)
        self.m.geom_margin[self.furn_gids] = max(float(c), 0.004)
        return old

    def fk(self, q):
        self.d.qpos[self.badr] = self.base
        self.d.qpos[self.adr] = q
        for s_, a_ in self.jaw_adr.items():
            self.d.qpos[a_] = max(self.jaw_q[s_], 0.0)
        mujoco.mj_kinematics(self.m, self.d)

    def hand_pose(self, s):
        """(tool point = grasp site, approach axis = hand −z, jaw axis = hand +x) in the world."""
        R = self.d.xmat[self.hand[s]].reshape(3, 3)
        return self.d.site_xpos[self.site[s]].copy(), -R[:, 2].copy(), R[:, 0].copy(), R

    def collisions(self, q=None, pen=0.002):
        """List of (kind, body1, body2, dist) for self-penetration > pen or furniture clearance < furn_clear."""
        if q is not None:
            self.fk(q)
        m, d = self.m, self.d
        cyl = self.held is not None and self.held.get("shape") == "cyl"
        mi, gids = (1, (self.heldc_gid, self.heldcf_gid)) if cyl else (0, (self.held_gid, self.heldf_gid))
        d.mocap_pos[1 - mi] = (0, 0, -20)                    # the other shape parked
        held_g, held_fg = gids
        if self.held is not None:                            # the carried object, placed from the hands (an obstacle for the arms)
            h = self.held
            if "hand_off" in h:                              # held in one hand: rigid in that hand's frame (W25a)
                Rh = d.xmat[self.hand[h["sides"][0]]].reshape(3, 3)
                c = d.site_xpos[self.site[h["sides"][0]]] + Rh @ np.asarray(h["hand_off"])
                qv = np.zeros(4)
                mujoco.mju_mat2Quat(qv, (Rh @ np.asarray(h["R_rel"])).reshape(-1))
                d.mocap_quat[mi] = qv
            else:
                c = np.mean([d.site_xpos[self.site[s]] for s in h["sides"]], axis=0) + np.asarray(h["off"])
                yaw = h.get("yaw", 0.0)
                d.mocap_quat[mi] = (math.cos(yaw / 2), 0, 0, math.sin(yaw / 2))
            d.mocap_pos[mi] = c
            for gid in gids:
                if cyl:                                      # half = (r, r, half-length): radius, axis along the local z
                    m.geom_size[gid] = (h["half"][0], h["half"][2], 0)
                    m.geom_rbound[gid] = float(math.hypot(h["half"][0], h["half"][2]))
                else:
                    m.geom_size[gid] = h["half"]
                    m.geom_rbound[gid] = float(np.linalg.norm(h["half"]))
                m.geom_aabb[gid] = (0, 0, 0, *h["half"])
            mujoco.mj_kinematics(m, d)
        else:
            d.mocap_pos[0] = (0, 0, -20)
            mujoco.mj_kinematics(m, d)
        if self.placed is not None or self._placed_set:
            for k, g in enumerate(self.placed_gids):
                mid = m.body_mocapid[m.geom_bodyid[g]]
                if self.placed is not None and k < len(self.placed):
                    c, half, yaw = self.placed[k]
                    d.mocap_pos[mid] = c
                    d.mocap_quat[mid] = (math.cos(yaw / 2), 0, 0, math.sin(yaw / 2))
                    m.geom_size[g] = half
                    m.geom_rbound[g] = float(np.linalg.norm(half))
                    m.geom_aabb[g] = (0, 0, 0, *half)
                else:
                    d.mocap_pos[mid] = (0, 0, -20)
            self._placed_set = self.placed is not None
            mujoco.mj_kinematics(m, d)
        mujoco.mj_collision(m, d)
        out = []
        pset = set(self.placed_gids) if self.placed is not None else ()
        for i in range(d.ncon):
            c = d.contact[i]
            b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            r1, r2 = b1 in self.robot_bodies, b2 in self.robot_bodies
            if r1 and r2:
                if c.dist < -pen:
                    out.append(("self", mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b1), mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b2), c.dist))
            elif r1 or r2:
                rb = b1 if r1 else b2
                if held_g in (c.geom1, c.geom2):
                    if any(rb in self.hand_bodies[s] for s in SIDES) or c.dist > 0.01:      # 10 mm clearance to the load
                        continue
                    out.append(("held object", mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, rb), "held", c.dist))
                    continue
                if c.geom1 in pset or c.geom2 in pset:               # W46a: the load being set down / released
                    if rb == self.robot or any(rb in self.hand_bodies[s] for s in SIDES) or c.dist > self.PLACED_CLEAR:
                        continue
                    out.append(("held object", mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, rb), "placed load", c.dist))
                    continue
                if not pset and (c.geom1 in self.placed_gids or c.geom2 in self.placed_gids):
                    continue
                if any(rb in self.hand_bodies[s] for s in self.allow_hand_contact):
                    continue
                if c.dist < self.furn_clear:
                    out.append(("furniture", mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, rb),
                                mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, c.geom2 if r1 else c.geom1), c.dist))
        if self.held is not None and self.held.get("furniture", True):
            # the carried object vs the furniture (W25a): a mocap body is static, so mj_collision skips it against the world's
            # geoms; measured directly instead
            for g in self.furn_gids:
                dist = mujoco.mj_geomDistance(m, d, held_fg, g, self.furn_clear + 0.01, None)
                if dist < self.furn_clear:
                    out.append(("furniture", "held", mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g), dist))
        return out

    def seeds(self, sides, down=True):
        r_ = math.radians
        arm_seeds = [[r_(-90), r_(10), 0, r_(-10), r_(90 if down else 0), 0],
                     [r_(-45), r_(10), 0, r_(-60), r_(100 if down else 10), 0],
                     [r_(-120), r_(10), 0, r_(-30), r_(60 if down else -60), 0],
                     [r_(-20), r_(20), 0, r_(-20), r_(40 if down else 0), 0],
                     [r_(-60), r_(30), r_(-60), r_(-90), r_(30), 0],
                     [r_(-100), r_(25), r_(60), r_(-70), r_(-20), 0]]
        out = []
        for lift in (0.5, 0.8, 1.0):
            for a in arm_seeds:
                q = np.zeros(13); q[0] = lift
                for k, j in enumerate(ARM):
                    q[1 + k] = a[k]; q[7 + k] = a[k] * MIRROR[j]
                out.append(np.clip(q, self.lo, self.hi))
        return out

    def solve(self, targets, q0, free=None, seeds=True, flip=True, **kw):
        """Wrapper: with flip, each jaw-axis target may be met either way round (the parallel jaw closes the same with
        either jaw on either side; the tool offset stays in the hand frame), and the solution nearest q0 is kept."""
        import itertools
        sides = [s for s, t in targets.items() if t.get("x") is not None and t.get("flip", flip)]
        best, info0 = None, None
        for signs in itertools.product((1, -1), repeat=len(sides)):
            tg = {s: dict(t) for s, t in targets.items()}
            for s, sg in zip(sides, signs):
                tg[s]["x"] = sg * np.asarray(targets[s]["x"], float)
            q, info = self._solve(tg, q0, free=free, seeds=seeds, **kw)
            if q is not None and (best is None or info["dist"] < info0["dist"]):
                best, info0 = q, dict(info, signs=signs)
            elif best is None and (info0 is None or info.get("err", 9) < info0.get("err", 9)):
                info0 = info
        if best is None and seeds and info0 is not None and info0.get("col") and self.LIFT_SCAN:
            # W46a planner rule ($0): the pose is reachable but every solution clips something (the D20 upper arm on a counter
            # or table edge): the lift is the arms' free coordinate, so hold it higher in 2 cm steps and solve the arms alone
            qc = np.asarray(info0["q"], float)
            free = [i for s in targets for i in range(1 + 6 * SIDES.index(s), 7 + 6 * SIDES.index(s))]
            tg = {s: dict(t) for s, t in targets.items()}
            for lift in np.arange(qc[0] + 0.02, self.hi[0] - 1e-3, 0.02):
                q1 = qc.copy(); q1[0] = lift
                q, info = self._solve(tg, q1, free=free, seeds=False, **{k: v for k, v in kw.items() if k != "seeds"})
                if q is not None:
                    return q, dict(info, lift_scan=float(lift))
        return best, info0

    def _solve(self, targets, q0, free=None, seeds=True, w_axis=0.15, w_jaw=0.10, w_reg=0.002, tol=(0.006, 10.0, 12.0),
              bounds=None, check=True):
        """targets: {side: dict(p=(3,), a=(3,) approach axis or None, x=(3,) jaw axis or None, off=(3,) tool offset in the
        hand frame)}. free: indices of q that may move (default lift + the target sides' arms). Returns (q, info)."""
        q0 = np.asarray(q0, float)
        if free is None:
            free = [0] + [i for s in targets for i in range(1 + 6 * SIDES.index(s), 7 + 6 * SIDES.index(s))]
        free = np.array(sorted(set(free)))
        lo, hi = (self.lo.copy(), self.hi.copy()) if bounds is None else bounds
        if self.roll_min is not None and bounds is None:
            for i in (2, 8):                                 # roll_r, roll_l (q index): elbows held out (positive roll abducts)
                lo[i] = min(max(lo[i], self.roll_min), hi[i] - 1e-3)
        if self.lift_min is not None and bounds is None:     # W46a: the lift held up (elbows over a load being set down)
            lo[0] = min(max(lo[0], self.lift_min), hi[0] - 1e-3)

        def full(x):
            q = q0.copy(); q[free] = x
            return q

        def res(x):
            q = full(x)
            self.fk(q)
            r = []
            for s, t in targets.items():
                p, a, jx, R = self.hand_pose(s)
                pt = p + R @ np.asarray(t.get("off", (0, 0, 0)))
                r += list(pt - np.asarray(t["p"]))
                if t.get("a") is not None:
                    r += list(w_axis * (a - np.asarray(t["a"])))
                if t.get("x") is not None:
                    r += list(w_jaw * (jx - np.asarray(t["x"])))
            r += list(w_reg * (x - q0[free]))
            return np.array(r)

        def errs(q):
            self.fk(q)
            e = []
            for s, t in targets.items():
                p, a, jx, R = self.hand_pose(s)
                pt = p + R @ np.asarray(t.get("off", (0, 0, 0)))
                ep = float(np.linalg.norm(pt - np.asarray(t["p"])))
                ea = 0.0 if t.get("a") is None else math.degrees(math.acos(np.clip(a @ np.asarray(t["a"]), -1, 1)))
                ex = 0.0 if t.get("x") is None else math.degrees(math.acos(np.clip(jx @ np.asarray(t["x"]), -1, 1)))
                e.append((ep, ea, ex))
            return e

        starts = [np.clip(q0, lo, hi)]
        if seeds:
            starts += [np.clip(np.where(np.isin(np.arange(13), free), s_, q0), lo, hi) for dn in (True, False) for s_ in self.seeds(list(targets), down=dn)]
            rr = np.random.default_rng(len(starts))                       # + random restarts (deterministic)
            starts += [np.where(np.isin(np.arange(13), free), rr.uniform(lo, hi), q0) for _ in range(self.n_random)]
        best, best_info = None, dict(ok=False, why="no IK solution within tolerance")
        for k, qs in enumerate(starts):
            r = least_squares(res, qs[free], bounds=(lo[free], hi[free]), xtol=1e-8, ftol=1e-10, max_nfev=400)
            q = full(r.x)
            e = errs(q)
            if not all(ep < tol[0] and ea < tol[1] and ex < tol[2] for ep, ea, ex in e):
                if best is None and max(x[0] for x in e) < best_info.get("err", 9.0):
                    best_info = dict(ok=False, why="no IK solution within tolerance (closest " + ", ".join(f"{ep * 1000:.0f} mm / {ea:.0f}°" for ep, ea, _ in e) + ")",
                                     err=max(x[0] for x in e), q=q)
                continue
            col = self.collisions(q) if check else []
            idle = [s for s in SIDES if s not in targets]
            if col and idle:                                  # the idle arm may re-park (twin.TUCKS) to clear
                s = idle[0]
                k = 1 + 6 * SIDES.index(s)
                for pose in twin.TUCKS:
                    q2 = q.copy()
                    q2[k:k + 6] = [pose[j] * (MIRROR[j] if s == "l" else 1) for j in ARM]
                    if not self.collisions(q2):
                        q, col = q2, []
                        break
            if col:
                if best is None:
                    best_info = dict(ok=False, why="collision: " + "; ".join(f"{c[0]} {c[1]}×{c[2]} {c[3] * 1000:.0f} mm" for c in col[:3]),
                                     err=0.0, q=q, col=col)
                continue
            dist = float(np.linalg.norm(q - q0))
            if best is None or dist < best_info["dist"]:
                best, best_info = q, dict(ok=True, dist=dist, err=e)
            if k == 0:
                break                                        # the continuation from q0 is the preferred solution
        return best, best_info

    def line(self, targets_from, targets_to, q0, n=8, **kw):
        """Waypoints along straight Cartesian lines for each side (continuation IK). Returns (list of q, info)."""
        qs, q = [], np.asarray(q0, float)
        for t in np.linspace(0, 1, n + 1)[1:]:
            tg = {}
            for s in targets_to:
                a, b = targets_from[s], targets_to[s]
                tg[s] = dict(b, p=np.asarray(a["p"]) + t * (np.asarray(b["p"]) - np.asarray(a["p"])))
            qn, info = self.solve(tg, q, seeds=False, flip=False, **kw)
            if qn is None:
                qn, info = self.solve(tg, q, seeds=True, flip=False, **kw)
                if qn is None:
                    return qs, dict(info, at=float(t), ok=False)
                step = float(np.max(np.abs(qn[1:] - q[1:])))
                if step > 0.6:                                     # a jump to another IK branch: the line is not continuous
                    return qs, dict(ok=False, at=float(t), why=f"no continuous IK along the line (the arm would have to swing "
                                                               f"{math.degrees(step):.0f}° to another configuration; closest on this branch: {info.get('why', '')})")
            q = qn
            qs.append(q.copy())
        return qs, dict(ok=True)


def rest_q(lift=0.70, pose=None):
    """Both arms parked at the twin's tuck (left mirrored), lift at `lift`."""
    q = np.zeros(13); q[0] = lift
    for k, j in enumerate(ARM):
        v = (pose or twin.TUCK)[j]
        q[1 + k] = v; q[7 + k] = v * MIRROR[j]
    return q


def to_world(base, p_robot):
    """Robot-frame point → world, for a base pose (x, y, yaw)."""
    c, s = math.cos(base[2]), math.sin(base[2])
    p = np.asarray(p_robot, float)
    return np.array([base[0] + c * p[0] - s * p[1], base[1] + s * p[0] + c * p[1], p[2]])


def rot_world(base, v):
    c, s = math.cos(base[2]), math.sin(base[2])
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]])


def to_robot(base, p_world):
    c, s = math.cos(base[2]), math.sin(base[2])
    dx, dy = p_world[0] - base[0], p_world[1] - base[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy, p_world[2]])


# ------------------------------------------------------------------------------------------------ supervisor caps
class Caps:
    """The supervisor's rules a plan must respect (sw/safety.py, read-only): per-joint slew, people-near hand speed and
    joint slew, workspace boxes (load mode, SW-T1), base speed / accel (SW-T1/T2/T6/T7/T8), torque bound (rated unless
    allow_peak)."""

    def __init__(self):
        from sw import safety as S
        self.S = S

    def supervisor(self, payload=0.0, people="clear", area_clear=True, transit=False, mode="carry"):
        S = self.S
        sv = S.Supervisor(power=False)
        sv.set_payload(payload, mode=mode)
        sv.set_area_clear(area_clear)
        if people == "approach":
            sv.set_person_approach(True)
        elif people == "near":
            sv.set_people_near(True)
        if transit:
            sv.release_casters("transit")
        return sv

    def base(self, payload=0.0, people="clear", area_clear=True, transit=False, mode="carry"):
        sv = self.supervisor(payload, people, area_clear, transit, mode)
        return sv.base_speed_limit(), sv.base_accel_limit(), sv.caster_state()["state"]

    def joint_v(self, people="clear"):
        return self.S.PN_JOINT_V if people == "near" else 1.5

    def hand_v(self, payload, people):
        if people != "near":
            return math.inf
        for kg, v in self.S.V_HAND_PN:
            if payload <= kg + 1e-9:
                return v
        return self.S.V_HAND_PN[-1][1]

    def workspace(self, payload, people="clear", mode="carry"):
        """(lo, hi) hand box in the base frame (m), or None (no box beyond the joint limits). Read from sw/safety.py's
        Supervisor itself (set_payload with the task's load mode, LOAD_MODES; people boxes intersected), not re-implemented."""
        S = self.S
        if payload <= S.LOAD_KG and people not in ("approach", "near"):
            return None
        sv = S.Supervisor(power=False, ws_lo=(-9.0, -9.0, -9.0), ws_hi=(9.0, 9.0, 9.0))
        sv.set_payload(payload, mode=mode)
        if people == "approach":
            sv.set_person_approach(True)
        elif people == "near":
            sv.set_people_near(True)
        return (sv.ws_lo.copy(), sv.ws_hi.copy())
