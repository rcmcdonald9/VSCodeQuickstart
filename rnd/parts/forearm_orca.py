"""D37 route B: our forearm for an ORCA v2.1 hand (first pass, 2026-12-28). Forearm frame as rnd/parts/arm.py: origin on the
elbow axis at the arm's centre plane, arm along −Z, +X is up with the forearm level (elbow −90°).

One printed part (hub disc on the elbow shaft, side plate, box web, DM-J4310 can, bag hook) and one machined plate. The
DM-J4310 (the wrist-pitch motor of the gripper arm) turns the whole ORCA hand about the forearm axis. ORCA keeps its own
forearm, tendons and belt-driven wrist; only its wrist servo changes (rnd/forearm_orca.py). The hook is on the part that
does not roll, so a bag never loads the roll motor, the hand or its tendons.

ORCA geometry read from github.com/orcahand/orcahand_hardware @ 0ce2646 and orcahand_description v2 (hardware CC BY 4.0,
© ORCA Dexterity; connector() reproduces the hole pattern of 06_CNC/FrankaConnector.step). Not in the default robot: the
rack gripper arm is unchanged. DM-J4310 from the maker's drawing (hand.J4310): 4 × M3 rear, plugs at ±Y, 1.5 … 6 mm from the
rear face; hard stop at ±95° = one M3 × 5 socket screw in a front housing hole, running in a groove in the plate."""
from __future__ import annotations

import math

import numpy as np
from build123d import Align, Box, Cylinder, Part, Plane, Polygon, Pos, Rot, chamfer, extrude

from .arm import FORE_Y
from .arm import ESPRING, HX
from .hand import J4310
from .shoulder import wire_channel

MIN = (Align.CENTER, Align.CENTER, Align.MIN)
Z_CAN, FLOOR, CAN_R = 95.0, 5.0, J4310["od"] / 2 + 0.3 + 3.2      # can rear face below the elbow axis
Z_MOT = Z_CAN + FLOOR                                             # motor rear face
Z_BASE = Z_MOT + J4310["h"]                                       # ORCA's base plane (the plate sits flush in it)
CAN_END = Z_BASE - 2.5                                            # 2.5 mm to the turning hand
LINK_T, LINK_W = 22.0, 60.0
HOOK = dict(z=(90.0, 134.0), y=28.0, t=10.0, drop=88.0, lip=22.0, turn=6.0)   # z span, width, thickness, x of the underside, lip height,
# lip's inward turn. Slot 24 mm (18 at the turn), 24 mm mouth to the can, 12 mm to the turning hand. Open sides on purpose: a strap
# or handle runs across the slot (along Y) and hangs down both sides, so side walls would hold it out of the slot.
STOP = dict(deg=95.0, head=5.5, w=6.5, depth=2.4)                 # M3 socket head (3 mm tall, 1 mm of it in the gap) in the plate's groove
CABLE = dict(s=122.0, y0=68.0, d=9.0, at=(43.3, 7.6), dir=(-0.259, -0.966), back=(26.0, 36.0), r=7.0)   # roll_cable.PICK; saddle `back` mm up the cable from the free end
HOOK_AT = (HOOK["z"][0] + HOOK["z"][1]) / 2000.0                  # m from the elbow, centre of the 18 mm strap slot
# ORCA stations above its base (mm): wrist axis from the URDF; palm grasp = middle of the palm to finger root (ESTIMATE)
ORCA = dict(wrist=150.3, grasp=240.0, length=333.0)


def _box(x0, x1, y0, y1, z0, z1):
    """Box from corners; z given as distances below the elbow axis."""
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, -(z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def forearm() -> Part:
    from .belt_stage import DD_AF, dd_prism
    y = FORE_Y
    p = Pos(0, y, 0) * Rot(90, 0, 0) * Cylinder(40, LINK_T)
    p += _box(-LINK_W / 2, LINK_W / 2, y - LINK_T / 2, y + LINK_T / 2, 15, CAN_END)
    # box web from the side plate to the can: 6 mm floor, 6 mm side walls, open toward the hand (motor leads run in it)
    p += _box(-28, 28, 0, y, Z_CAN, CAN_END)
    p -= _box(-22, 22, CAN_R + 1.0, y - LINK_T / 2 - 0.01, Z_CAN + 5, CAN_END + 1)
    p += Pos(0, 0, -CAN_END) * Cylinder(CAN_R, CAN_END - Z_CAN, align=MIN)
    # hook: in the XZ plane, hanging toward −X (down with the forearm level), mouth toward the can and the hand
    h = HOOK
    (z0, z1), t, w = h["z"], h["t"], h["y"] / 2
    x0, xf = -h["drop"], -h["drop"] + t                            # underside, slot floor
    xl = xf + h["lip"]                                             # lip top
    zs, zl = z0 + t, z1 - t                                        # slot, from the stem to the lip
    prof = [(-20, z0), (x0, z0), (x0, z1), (xl, z1), (xl, zl - h["turn"]), (xl - 5, zl - h["turn"]), (xl - 5, zl), (xf, zl), (xf, zs), (-20, zs)]
    k = Pos(0, w, 0) * extrude(Plane.XZ * Polygon(*[(x, -z) for x, z in prof], align=None), 2 * w)       # (lip's inward turn holds a strap with the forearm hanging)
    k = chamfer(k.edges().filter_by(lambda e: abs(abs(e.center().Y) - w) < 0.01 and abs(e.center().X - xf) < 0.01), 3.0)   # strap edges of the slot floor
    p += k
    # motor bore, rear screws (4 × M3), lead window into the web
    p -= Pos(0, 0, -CAN_END - 1) * Cylinder(J4310["od"] / 2 + 0.3, CAN_END + 1 - Z_MOT, align=MIN)
    for k in range(J4310["rear_holes"]):
        a = 2 * math.pi * k / J4310["rear_holes"] + math.pi / 4
        p -= Pos(J4310["rear_pcd"] / 2 * math.cos(a), J4310["rear_pcd"] / 2 * math.sin(a), -Z_MOT - 1) * Cylinder(1.7, FLOOR + 2, align=MIN)
    w, h1 = J4310["plug"]
    p -= _box(-w / 2, w / 2, 20, CAN_R + 3, Z_MOT, Z_MOT + h1 + 1)  # XT30(2+2) plug, pushed in along −Y from the web
    # elbow ribbon: the clock spring's dog pockets and channel as today's forearm, then a groove in the outer face, a window into the web
    fy, k = y - LINK_T / 2, ESPRING
    p -= wire_channel(HX["fore_in"], 12.0, 4.4, wdir=(1, 0, 0))
    for a in k["dog"]["ang"]:
        d, t = k["dog"], math.radians(a)
        rc = (d["r"][0] + d["r"][1]) / 2
        p -= Pos(rc * math.sin(t), fy + (d["depth"] + 0.3) / 2 - 0.01, rc * math.cos(t)) * Rot(0, a, 0) * Box(d["w"] + 0.6, d["depth"] + 0.3, d["r"][1] - d["r"][0] + 0.6)
    p -= _box(-6.5, 6.5, 92.5, y + LINK_T, 45, 106)
    p -= _box(-9, 9, fy - 1, y + LINK_T, 104, 122)
    # hand cable: hole in the web's back wall, saddle with a zip-tie groove (roll_cable)
    c = CABLE
    ux, uy = c["dir"]; ang = math.degrees(math.atan2(-uy, -ux))
    line = lambda r, t0, t1: Pos(c["at"][0] - ux * t0, c["at"][1] - uy * t0, -c["s"]) * Rot(0, 0, ang) * Rot(0, 90, 0) * Cylinder(r, t1 - t0, align=MIN)
    b0, b1 = c["back"]
    xm = c["at"][0] - ux * (b0 + b1) / 2
    ym = c["at"][1] - uy * (b0 + b1) / 2
    sad = _box(27, xm + 1, ym - 5, ym + 5, c["s"] - c["r"], c["s"] + c["r"])
    sad -= line(c["d"] / 2 - 0.4, b0 - 9, b1 + 9)
    sad -= _box(xm - 7.5, xm - 5.5, ym - 2.2, ym + 2.2, c["s"] - 9, c["s"] + 9)      # zip tie behind the cable
    p += sad
    p -= _box(20, 30, c["y0"] - c["d"] / 2, c["y0"] + c["d"] / 2, c["s"] - c["d"] / 2, c["s"] + c["d"] / 2)
    # elbow clamp: as arm.forearm() (double-D bore, slot, 2 × M5)
    p -= Pos(0, y - LINK_T / 2, 0) * Rot(-90, 0, 0) * dd_prism(LINK_T, DD_AF + 0.3, 20.15)
    p -= Pos(0, y, 30) * Box(1.5, LINK_T + 1, 21)
    for yy in (y - 5.5, y + 5.5):
        p -= Pos(0, yy, 29) * Rot(0, 90, 0) * Cylinder(2.75, 60)
    return p


def connector() -> Part:
    """Aluminium plate Ø63 × 8 on the DM-J4310's output, in place of ORCA's Franka plate. z = 0 is the motor side. Holes as
    ORCA's drawing for its forearm: 2 × M4 on ±X (r 17), 4 × M3 in the rim at 45°. Its Ø26 centre, 4 × M6 and the 2 × M5 on
    ±Y (they face an open servo bay) are left out; 6 × M3 for the motor and the stop groove added. ORCA advises against
    printing this plate."""
    p = Cylinder(31.5, 8, align=MIN)
    for x in (-17, 17):
        p -= Pos(x, 0, 0) * Cylinder(1.65, 8, align=MIN)
    for k in range(4):                                             # M3 tapped radially, 5 mm deep, mid-thickness
        p -= Rot(0, 0, 45 + 90 * k) * Pos(26.5, 0, 4) * Rot(0, 90, 0) * Cylinder(1.25, 6, align=MIN)
    for k in range(J4310["out_holes"]):                            # M3 × 8: 4.5 mm of plate, 3.5 in the motor (5 deep)
        a = 2 * math.pi * (k + 0.5) / J4310["out_holes"]
        at = Pos(J4310["out_pcd"] / 2 * math.cos(a), J4310["out_pcd"] / 2 * math.sin(a), 0)
        p -= at * Cylinder(1.7, 8, align=MIN)
        p -= at * Pos(0, 0, 4.5) * Cylinder(3.0, 4, align=MIN)
    # stop groove round the screw at −Y (forearm frame; this plate is drawn flipped, so +Y here)
    q, r = STOP, J4310["front_pcd"] / 2
    half = q["deg"] + math.degrees((q["head"] / 2) / r) - math.degrees((q["w"] / 2) / r)       # to the groove's end-mill centres
    ring = Cylinder(r + q["w"] / 2, q["depth"], align=MIN) - Cylinder(r - q["w"] / 2, q["depth"], align=MIN)
    pts = [(0, 0)] + [(60 * math.cos(math.radians(90 + t)), 60 * math.sin(math.radians(90 + t))) for t in np.linspace(-half, half, 13)]
    g = ring & extrude(Polygon(*pts, align=None), q["depth"])
    for t in (-half, half):
        g += Pos(r * math.cos(math.radians(90 + t)), r * math.sin(math.radians(90 + t)), 0) * Cylinder(q["w"] / 2, q["depth"], align=MIN)
    return p - g


def assembly():
    """(name, part, colour) in the forearm frame, without ORCA's own parts (not copied into this repo)."""
    return [("forearm_orca", forearm(), "white"),
            ("roll_motor", Pos(0, 0, -Z_MOT - J4310["h"]) * Cylinder(J4310["od"] / 2, J4310["h"], align=MIN), "dark"),
            ("orca_plate", Pos(0, 0, -Z_BASE) * Rot(180, 0, 0) * connector(), "steel")]
