"""D37 route B: our forearm for an ORCA v2.1 hand (first pass, 2026-12-28). Forearm frame as rnd/parts/arm.py: origin on the
elbow axis at the arm's centre plane, arm along −Z, +X is up with the forearm level (elbow −90°).

One printed part (hub disc on the elbow shaft, side plate, box web, DM-J4310 can, bag hook) and one machined plate. The
DM-J4310 (the wrist-pitch motor of the gripper arm) turns the whole ORCA hand about the forearm axis. ORCA keeps its own
forearm, tendons and belt-driven wrist; only its wrist servo changes (rnd/forearm_orca.py). The hook is on the part that
does not roll, so a bag never loads the roll motor, the hand or its tendons.

ORCA geometry read from github.com/orcahand/orcahand_hardware @ 0ce2646 and orcahand_description v2 (hardware CC BY 4.0,
© ORCA Dexterity; connector() reproduces the hole pattern of 06_CNC/FrankaConnector.step). Not in the default robot: the
rack gripper arm is unchanged. DM-J4310 bolt circles are ESTIMATEs, as in hand.py."""
from __future__ import annotations

import math

from build123d import Align, Box, Cylinder, Part, Plane, Polygon, Pos, Rot, chamfer, extrude

from .arm import FORE_Y
from .hand import J4310

MIN = (Align.CENTER, Align.CENTER, Align.MIN)
Z_CAN, FLOOR, CAN_R = 95.0, 5.0, J4310["od"] / 2 + 0.3 + 3.2      # can rear face below the elbow axis
Z_MOT = Z_CAN + FLOOR                                             # motor rear face
Z_BASE = Z_MOT + J4310["h"] + 0.5                                 # ORCA's base plane (the plate sits flush in it)
CAN_END = Z_BASE - 2.5                                            # 2.5 mm to the turning hand
LINK_T, LINK_W = 22.0, 60.0
HOOK = dict(z=(90.0, 134.0), y=28.0, t=10.0, drop=88.0, lip=22.0, turn=6.0)   # z span, width, thickness, x of the underside, lip height,
# lip's inward turn. Slot 24 mm (18 at the turn), 24 mm mouth to the can, 12 mm to the turning hand. Open sides on purpose: a strap
# or handle runs across the slot (along Y) and hangs down both sides, so side walls would hold it out of the slot.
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
    p -= _box(-22, 22, CAN_R + 1.0, y - LINK_T / 2 - 0.01, Z_CAN + 6, CAN_END + 1)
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
    p -= _box(-7, 7, 20, CAN_R + 3, Z_MOT + 4, Z_MOT + 18)
    # elbow clamp: as arm.forearm() (double-D bore, slot, 2 × M5)
    p -= Pos(0, y - LINK_T / 2, 0) * Rot(-90, 0, 0) * dd_prism(LINK_T, DD_AF + 0.3, 20.15)
    p -= Pos(0, y, 30) * Box(1.5, LINK_T + 1, 21)
    for yy in (y - 5.5, y + 5.5):
        p -= Pos(0, yy, 29) * Rot(0, 90, 0) * Cylinder(2.75, 60)
    return p


def connector() -> Part:
    """Aluminium plate Ø63 × 8 on the DM-J4310's output, in place of ORCA's Franka plate (same fixing holes to its forearm;
    its Ø26 centre and 4 × M6 are left out, 6 × M3 for the motor added). ORCA advises against printing this plate."""
    p = Cylinder(31.5, 8, align=MIN)
    for x in (-17, 17):
        p -= Pos(x, 0, 0) * Cylinder(1.675, 8, align=MIN)
        p -= Pos(0, x, 0) * Cylinder(2.125, 8, align=MIN)
    for k in range(4):                                             # M3 tapped radially, 4 mm from the inner face
        p -= Rot(0, 0, 45 + 90 * k) * Pos(29, 0, 4) * Rot(0, 90, 0) * Cylinder(1.25, 7.6)
    for k in range(J4310["out_holes"]):                            # clear of the four axial holes on the axes
        a = 2 * math.pi * (k + 0.5) / J4310["out_holes"]
        at = Pos(J4310["out_pcd"] / 2 * math.cos(a), J4310["out_pcd"] / 2 * math.sin(a), 0)
        p -= at * Cylinder(1.7, 8, align=MIN)
        p -= at * Pos(0, 0, 4.5) * Cylinder(3.0, 4, align=MIN)
    return p


def assembly():
    """(name, part, colour) in the forearm frame, without ORCA's own parts (not copied into this repo)."""
    return [("forearm_orca", forearm(), "white"),
            ("roll_motor", Pos(0, 0, -Z_MOT - J4310["h"]) * Cylinder(J4310["od"] / 2, J4310["h"], align=MIN), "dark"),
            ("orca_plate", Pos(0, 0, -Z_BASE) * Rot(180, 0, 0) * connector(), "steel")]
