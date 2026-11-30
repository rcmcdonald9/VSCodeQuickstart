"""Parallel-jaw grippers on the hand's STS3215 (W25b; docs/rnd/hand_study.md §5, RND_PLAN §4 item 11).

    PIP_GRIPPER=rack1 (default) | rack2 | pivot        (rnd/params.py GRIPPER; rnd/parts/hand.py dispatches on it)
    python -m rnd.parts.gripper_rack [--quick]         → docs/rnd/gripper_rack.md + .json (checks below)

Hand frame (as rnd/parts/hand.py): origin on the wrist-pitch axis, fingers along −Z, the jaws close along X, the
gripper bolts under the wrist-roll spindle (base-plate top at z = wrist_roll_face_z − SPINDLE_DROP = −100.4).

Why the one-rack jaw (a′) carries its servo. With the servo fixed, one straight rack of stroke S has to engage the
pinion over the whole stroke and move by S, so it sweeps 2·S + mesh ≈ 226 mm for S = 110: the hand would be ≈ 230 mm
long or the rack would stick out of it. The symmetric jaw (a) avoids this because each of its two racks moves S/2.
Also, a single rack needs a pitch circle of S/π ≥ 35 mm to stay inside one turn (the STS3215's absolute range): the
Ø18 pinion gives 56.5 mm per turn, which is 113 mm only with two racks. So:

- rack1 (a′, the lead's default): one fixed finger, part of the gripper base, plus one finger on a carriage. The
  STS3215 rides on the carriage with a 36T module-1 pinion (Ø36: 113 mm per turn, 110 mm = 350°) that rolls on a
  FIXED printed rack under the base plate, so the rack sweeps nothing and the housing is S + carriage long. The servo
  lies on its side (shaft along Y) on the outboard side of the moving finger, so nothing sits over the grasp zone:
  the fingers hang 48 mm clear below the rods, and nothing static hangs beside the jaw (the pinion guard is a shroud on the
  carriage; the servo lead's rolling loop lies flat in a 6 mm layer under the plate). Costs: a longer hand (≈ 194 mm
  along X; 111 today) and the servo lead flexes ±55 mm (the tactile pad, its lead, the hook and the camera stay static,
  as hand_study.md §5 wanted).
- rack2 (a): Robonine-style. The STS3215 is fixed, lying on its side over the grasp zone; an 18T pinion (Ø18) drives
  two racks (one above, one below the pinion), each on a finger carriage riding two Ø6 rods beside the servo; the
  finger carriages close under the servo. Narrower (≈ 160 mm) but the fingers hang only 28 mm below the carriages.
- pivot: today's jaw (hand.py _gripper_parts_pivot), kept for comparison.

Both rack variants keep the fingertips where today's fixed fingertip is (z −168), so l_hand stays 0.156 m
(grasp point = pad centre, 12 mm above the tip). Common finger spec (hand_study.md §5, Fable #1): PETG-CF, 10 mm
thick, 22 mm wide, the last 10 mm chamfered on the outer face to a 2 mm tip (38.7°), 1.5 mm silicone/EPDM pad flush
in a pocket starting 1 mm above the tip edge, 0.5° toe-in on the moving finger (tips touch first; 30 N bends each
finger ≈ 0.2 mm, check()), a 4 mm deep V-groove at the finger roots, a 3 mm pull lip on the back of the moving
finger, the basket hook (D21) as a lip with a Ø3 steel pin on the back of the fixed finger (rack1; finger B in
rack2), 2 mm above the tip line so it never reaches below the tips or across the pinch face. W29a: the lip is a 13.5 mm
seat past the 4 mm hook plate (the 12 mm basket bar fits on it whole) with a 2 mm up-stand at its end (the bar cannot
walk off), its underside rising 4 mm toward the end (hook()).
Print orientation: every finger is printed on its side (its Y face on the bed) so the 2 mm tip, the chamfer and the
gear/rack tooth profiles lie in the layer plane (bending of the tip and of the teeth is in-layer, no layer peel).
"""
from __future__ import annotations

import math

from build123d import Align, Box, Cone, Cylinder, Part, Polygon, Pos, Rot, extrude

MIN = (Align.CENTER, Align.CENTER, Align.MIN)
MOD = 1.0                                  # gear module (mm)
ADD, DED = 1.0 * MOD, 1.25 * MOD           # addendum, dedendum
FACE_B = 8.0                               # gear / rack face width (mm, along Y)
SERVO = dict(l=45.4, w=24.8, h=36.0)       # STS3215 case (cartridge_s.SERVO: l, w, case_h 32 + bottom 4)
SHAFT_OFF = 10.2                           # shaft from the case end (cartridge_s.SERVO shaft_off)
HORN_T = 1.6
FINGER = dict(t=10.0, w=22.0, chamfer=10.0, tip=2.0, pad_t=1.5, pad_gap=1.0, toe_deg=0.5,
              v_top=4.0, v_len=28.0, v_depth=4.0, pull_lip=3.0)
# W29a (task_sim.md W28b R2: only 5 mm of the 9 mm lip sat under the 12 mm bar, the 4 mm plate took the rest; no stop at
# its end): a clear seat of `seat` mm from the plate face (bar 12 + 1.5), an up-stand stand_t × stand_h at its end, the
# underside rising `rise` mm from the plate face to the end (table / floor clearance, mass). proud = from the finger back.
HOOK = dict(h=7.0, above_tip=2.0, plate_t=4.0, pin_d=3.0, seat=13.5, stand_t=2.5, stand_h=2.0, rise=4.0, top=-118.6,
            win=((3.0, 9.5), (-145.0, -131.0)))       # lightening windows in the plate, |y| and z between the two M3s (rack1)
HOOK["proud"] = HOOK["plate_t"] + HOOK["seat"] + HOOK["stand_t"]        # 20 mm (W25b: 9)
HOOK_OLD = dict(proud=9.0, h=8.0, above_tip=2.0, plate_t=4.0)          # W25b's lip, for the comparison rows
# R2 mass cut (c): Ø6 pultruded carbon-fibre rods (1.55 g/cm³) instead of h6 steel (7.85): −65 g per gripper, ≈ +$4. The
# failed R2 whole-workspace gate is the demonstrated need (RND_PLAN §1 rule 1). PIP_ROD=steel keeps the steel rods.
import os as _os
RODS = {"cf": dict(rho=1.55e-3, colour="dark", label="Ø6 pultruded CF rods"), "steel": dict(rho=7.85e-3, colour="steel", label="Ø6 h6 steel rods")}
ROD = RODS[_os.environ.get("PIP_ROD", "cf")]
ROD_D, BORE_D = 6.0, 6.6                    # Ø6 rods (CF by default, ROD); printed bores Ø6.6 in the CAD (0.3 running clearance, R15), reamed to a slide fit on the print; bushings only if B8 shows binding
Z_TIP = -168.0                              # fingertip edge (today's fixed fingertip), both rack variants
GRASP_ABOVE_TIP = 12.0                      # grasp point = pad centre, 12 mm above the tip (as today: pad_fixed −154)
STROKE = 110.0                              # max opening at the tips (≥ 110, hand_study.md §5 / Fable #2)
BAR_T, BAR_H = 12.0, 30.0                   # the task-sim basket's end bar (rnd/tasks_sim/world.BASKET bar_t, bar_h), the hook's design case

VARIANTS = ("rack1", "rack2")


def _zb():
    from . import hand
    return hand.wrist_roll_face_z() - hand.SPINDLE_DROP          # gripper base-plate top (−100.4)


def B(x0, x1, y0, y1, z0, z1):
    """Axis-aligned box from bounds (mm)."""
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(abs(x1 - x0), abs(y1 - y0), abs(z1 - z0))


def prism_xz(pts, y0, y1):
    """Prism from an x-z polygon between y0 and y1."""
    p = Rot(90, 0, 0) * extrude(Polygon(*pts, align=None), y1 - y0)
    bb = p.bounding_box()
    return Pos(0, y0 - bb.min.Y, 0) * p


def cyl_y(x, z, r, y0, y1):
    return Pos(x, (y0 + y1) / 2, z) * Rot(90, 0, 0) * Cylinder(r, y1 - y0)


def cyl_x(y, z, r, x0, x1):
    return Pos((x0 + x1) / 2, y, z) * Rot(0, 90, 0) * Cylinder(r, x1 - x0)


def cyl_z(x, y, r, z0, z1):
    return Pos(x, y, z0) * Cylinder(r, z1 - z0, align=MIN)


# ------------------------------------------------------------------------------------------------ gears (simplified)
def _tooth_hw(h):
    """Half-width of a 20° rack tooth at height h above the pitch line (module 1)."""
    return math.pi * MOD / 4 - h * math.tan(math.radians(20.0))


def rack(x0, x1, z_pitch, down, y0, y1, back=4.0, phase=0.0):
    """Printed module-1 rack along X. down=True: teeth point −Z (the rack sits above its pinion). Trapezoid 20° teeth
    (visual + clash envelope; the mesh is checked analytically in check())."""
    s = -1.0 if down else 1.0
    z_root, z_back = z_pitch - s * DED, z_pitch - s * (DED + back)
    p = math.pi * MOD
    pts = [(x0, z_back), (x1, z_back), (x1, z_root)]
    k1 = math.ceil((x1 - phase) / p)
    k0 = math.floor((x0 - phase) / p)
    for k in range(k1, k0 - 1, -1):
        c = phase + k * p
        tw, rw = _tooth_hw(ADD), _tooth_hw(-DED)
        for x, z in ((c + rw, z_root), (c + tw, z_pitch + s * ADD), (c - tw, z_pitch + s * ADD), (c - rw, z_root)):
            if x0 < x < x1:
                pts.append((x, z))
    pts.append((x0, z_root))
    return prism_xz(pts, y0, y1)


def pinion(n, x, z, y0, y1, theta=0.0):
    """n-tooth module-1 pinion about Y at (x, z), turned by theta (rad). Trapezoid teeth on the pitch circle."""
    r = n * MOD / 2
    ra, rf = r + ADD, r - DED
    pts = []
    for k in range(n):
        a = theta + 2 * math.pi * k / n
        for rr, h in ((rf, -DED), (ra, ADD), (ra, ADD), (rf, -DED)):
            pass
        da_t, da_r = _tooth_hw(ADD) / ra, _tooth_hw(-DED) / rf
        for rr, da in ((rf, -da_r), (ra, -da_t), (ra, da_t), (rf, da_r)):
            pts.append((x + rr * math.cos(a + da), z + rr * math.sin(a + da)))
    g = prism_xz(pts, y0, y1) + cyl_y(x, z, 7.0, y0 - 2.0, y0 + 0.01)   # 2 mm hub on the horn
    return g - cyl_y(x, z, 1.7, y0 - 3, y1 + 1)                # horn centre screw


# ------------------------------------------------------------------------------------------------ fingers
def finger(face_x, back, z_top, z_tip=Z_TIP, toe=0.0, pull_lip=False, hook_lead=False, z_v=None):
    """Finger body (PETG-CF): pad face at face_x, back toward `back` (+1: back at +X, the fixed finger of rack1;
    −1: back at −X). Returns (body, pad, pad pocket z range). V-groove at the root, pad pocket near the tip."""
    f = FINGER
    s = back
    t, c, tip = f["t"], f["chamfer"], f["tip"]
    pts = [(face_x, z_top), (face_x + s * t, z_top), (face_x + s * t, z_tip + c), (face_x + s * tip, z_tip), (face_x, z_tip)]
    body = prism_xz(pts, -f["w"] / 2, f["w"] / 2)
    # V-groove (inner face), Fable #1 / hand_sim: apex 4 mm deep over 28 mm, starting v_top below the root
    zv = z_top - f["v_top"] if z_v is None else z_v                     # V top (both fingers of a jaw use the same height)
    v_len = min(f["v_len"], (zv - z_tip) - 18.0)                         # keep ≥ 17 mm of pad under the V (rack2's short fingers)
    v0, v1 = zv, zv - v_len
    vm = (v0 + v1) / 2
    body -= prism_xz([(face_x, v0), (face_x + s * f["v_depth"], vm), (face_x, v1), (face_x - s * 1.0, v1), (face_x - s * 1.0, v0)],
                     -f["w"] / 2 - 1, f["w"] / 2 + 1)
    # pad pocket: 1.5 mm deep, from 1 mm above the tip edge up to 1 mm under the V, 20 mm wide
    pz0, pz1 = z_tip + f["pad_gap"], v1 - 1.0
    pocket = B(face_x, face_x + s * f["pad_t"], -10.0, 10.0, pz0, pz1)
    body -= pocket
    pad = B(face_x, face_x + s * f["pad_t"], -10.0, 10.0, pz0, pz1)
    if pull_lip:                         # 3 mm pull step on the back, 4 mm tall, 6 mm above the tip (above the chamfer)
        body += B(face_x + s * t, face_x + s * (t + f["pull_lip"]), -f["w"] / 2, f["w"] / 2, z_tip + c + 2.0, z_tip + c + 6.0)
    if toe:
        body = Pos(face_x, 0, z_tip) * Rot(0, s * toe, 0) * Pos(-face_x, 0, -z_tip) * body       # root leans back: the tips touch first
        pad = Pos(face_x, 0, z_tip) * Rot(0, s * toe, 0) * Pos(-face_x, 0, -z_tip) * pad
    return body, pad, (pz0, pz1)


def hook(back_x, s=+1, z_tip=Z_TIP, z_top=None, screws_z=None):
    """D21 basket hook on the back of a finger (PETG-CF, Ø3 steel pin along Y in the lip). back_x = the finger's back
    face; s = +1 if the back faces +X. The plate (4 mm) bolts to the finger back (2 × M3 into inserts); the bar's inner
    face bears on the plate face. W29a lip: underside HOOK above_tip (2 mm) over the tip line at the plate, rising
    HOOK rise toward the end; seat (top) HOOK h above that, a clear HOOK seat long; an up-stand HOOK stand_t thick,
    stand_h tall at the end. A Ø4 groove on the plate's inner face clears the tactile lead in the finger's back channel."""
    h, w = HOOK, FINGER["w"]
    z_top = h["top"] if z_top is None else z_top
    zl0 = z_tip + h["above_tip"]                   # underside at the plate
    zs = zl0 + h["h"]                              # seat
    pf = back_x + s * h["plate_t"]                 # plate face
    xe = back_x + s * h["proud"]                   # lip end
    xs = xe - s * h["stand_t"]                     # up-stand inner face
    plate = B(back_x, pf, -w / 2, w / 2, zl0, z_top)
    lip = prism_xz([(back_x, zl0), (pf, zl0), (xe, zl0 + h["rise"]), (xe, zs + h["stand_h"]), (xs, zs + h["stand_h"]), (xs, zs), (back_x, zs)],
                   -w / 2, w / 2)
    p = plate + lip
    xp = pf + s * 2.5                              # pin: 2.5 mm past the plate face, mid-way between the underside and the seat
    zu = zl0 + h["rise"] * 2.5 / (h["proud"] - h["plate_t"])
    p -= cyl_y(xp, (zu + zs) / 2, h["pin_d"] / 2 + 0.1, -w / 2 - 1, w / 2 + 1)
    ly = TAC_CH if screws_z is None else (-2.0, 2.0)                               # W33a rack1: the channel runs beside the screws (y 2.6 … 5.6), not across them
    p -= B(back_x - s * 0.1, back_x + s * 1.6, ly[0], ly[1], zl0 - 1, z_top + 1)  # lead groove (matches the finger's)
    for z in (screws_z or HOOK_SCREW_Z):
        p -= cyl_x(0.0, z, 1.7, min(back_x, back_x + s * 10), max(back_x, back_x + s * 10))
    if screws_z is None:                           # rack1: lightening windows through the plate between the screws (W29a mass)
        (y0, y1), (wz0, wz1) = h["win"]
        for sy in (-1, 1):
            p -= B(back_x - s * 0.1, pf + s * 0.1, sy * y0, sy * y1, wz0, wz1)
    return p


def hook_geom():
    """rack1 hook lip key points (hand frame, mm), for the sims and the report."""
    h, F = HOOK, R1["F"] + FINGER["t"]
    zl0 = Z_TIP + h["above_tip"]
    return dict(back_x=F, plate_face_x=F + h["plate_t"], seat_x=(F + h["plate_t"], F + h["proud"] - h["stand_t"]), end_x=F + h["proud"],
                underside_z=(zl0, zl0 + h["rise"]), seat_z=zl0 + h["h"], stand_top_z=zl0 + h["h"] + h["stand_h"],
                seat_below_grasp=Z_TIP + GRASP_ABOVE_TIP - (zl0 + h["h"]))


HOOK_SCREW_Z = (-128.0, -148.0)
HOOK_SCREW_Z2 = (-151.0,)                                        # rack2: finger B is shorter (root at the bridge)


# ------------------------------------------------------------------------------------------------ rack1 (a′)
R1 = dict(F=30.0, plate_t=6.0, plate_thin=4.0, rod_y=(-12.0, 6.0), loop=6.0, n=36, stop_gap=2.0, wall=4.0,
          garage=34.0, y_pin=(17.0, 17.0 + FACE_B))           # the pinion stands 2 mm off the horn on its hub (moving rack ≥ 2 mm from the horn)
# v2 (W25b, after the pole-hold check): nothing static hangs beside the jaw. The servo lead's rolling loop lies flat in a
# 6 mm layer between the plate and the carriage top (fixed run under the plate at y −26, moving run on the carriage at
# y 0, the bend toward −X), and the pinion guard is a shroud on the carriage. v1 had a static guard (+Y) and a flex
# channel (−Y) down to z −153 / −147 beside the jaw: a pole or handle across the jaw rested on them.
LOOP = dict(y_fix=-26.0, y_mov=0.0, x_fix=-50.0, R=13.0, mov_in=14.0)   # W33a: fixed end −30 → −50 (its riser now comes up behind the palm, into the bay)
# W33a (guide v5 harness sweep: the hand's 167 interferences): every hand lead has its own lane, and every plug sits where a
# Ø20 finger reaches it. The lightening pocket behind the palm (x −68.5 … −38, outside the palm and the wrist-roll cap) is the
# hand ribbon's breakout bay: the ribbon ends there (through-slot from the hub), and the gripper servo, ToF and tactile leads
# plug DOWN into its three sockets from above (open sky over the plate's back). The camera lead is the ribbon's USB tail and
# plugs into the camera's back. Lanes (hand frame, mm; harness_cad.py's rack1 routes follow them):
#   ribbon (L/R-TRK-W): spindle bore → groove under the spindle face and the cap (centre z −103.4, ≥ 2 mm under the static
#     cap for the roll sweep) → through-slot to the bay (y 0); the bay floor is cut under its end;
#   GRP: rolling loop in the layer as before; fixed run y −26 → riser slot at x −50 → service loop → socket (−50, −12);
#   TOF: ToF board → its own Ø3.2 hole up through the end block (33, −19) → plate-top groove x 33 → +Y lane y 28.2 → socket (−46, 6);
#   TAC: MLX pocket → finger back channel → the Ø4 hole (x 38) → plate-top groove x 39.2 → +Y lane y 30.4 → socket (−62, 6);
#   CAM: bay → −Y lane on the plate top (y −29.2, open) → over the camera → its back (USB header).
# The +Y / −Y lanes run outside r 28 (the cap's lugs reach r 25.5: R15's 2 mm over the roll) and under nothing (the palm
# body is 32 mm above the plate there): every lead is laid from above or the side after the gripper is built.
# W39a (fastener audit, D33): the ToF board (10 × 5) had nothing holding it in its 11 × 6 pocket. Four 1 mm crush ribs on the
# pocket's long walls (x F + 4.5, F + 10.5) are drawn line-to-line with the board and printed 0.15 mm proud: a press, no
# screw (the pocket opens downward and the board weighs < 1 g; its Qwiic lead leaves upward through its own hole).
TOF_RIB_X = (4.5, 10.5)
TAC_CH = (2.6, 5.6)          # W33a: rack1's tactile lead channel (y) on the fixed finger's back and in the hook plate (the screws are at y 0)
HARNESS_R1 = dict(bay=(-68.5, -38.0, -22.0, 12.0), trk=dict(z=-103.4, w=4.2, w_slot=5.6, floor=-105.2, x_end=-42.0),
                  sock=dict(GRP=(-50.0, -12.0), TOF=(-46.0, 6.0), TAC=(-62.0, 6.0)),
                  tof=dict(hole=(33.0, -19.0), r=1.6, y=28.2), tac=dict(x=40.3, r=1.3, y=30.8),
                  cam=dict(y=-29.2, x_up=6.0), groove=(2.0, 1.8), riser=(3.5, 2.0), lane_r=10.0)


def r1_geom():
    g = dict(R1)
    zb = _zb()
    g["zb"] = zb
    g["zp"] = zb - g["plate_t"]                                   # plate bottom (−106.4)
    g["rack_back"] = 4.0 + g["loop"]                              # the rack reaches down through the loop layer
    g["z_pitch"] = g["zp"] - g["rack_back"] - DED                 # rack pitch line (teeth down)
    g["r_p"] = g["n"] * MOD / 2                                   # 18
    g["z_s"] = g["z_pitch"] - g["r_p"]                            # servo shaft height
    g["c_top"] = g["zp"] - g["loop"]                              # carriage top (the loop layer above it)
    g["z_rod"] = g["c_top"] - 5.0
    g["y_servo"] = (g["y_pin"][0] - 2.0 - HORN_T - SERVO["h"], g["y_pin"][0] - 2.0 - HORN_T)   # (−22.6, 13.4): shaft face at +Y
    g["c_y"] = (g["y_servo"][0] - 1.6, g["y_servo"][1])
    g["c_bot"] = g["z_s"] - SERVO["w"] / 2 - 1.6
    g["c_len"] = SERVO["l"] + 2 * 1.6 + 0.0                       # carriage outboard of the moving finger (48.6)
    g["x0"] = g["F"] - STROKE - FINGER["t"] - g["c_len"] - g["stop_gap"] - g["wall"]
    g["x1"] = g["F"] + FINGER["t"] + 4.0                          # end block over the fixed finger (+ the hook plate below)
    g["y_sh"] = (g["y_pin"][1] + 1.5, g["y_pin"][1] + 3.0)        # carriage shroud's +Y wall
    g["z_sh"] = (g["z_s"] - g["r_p"] - ADD - 2.5, g["z_pitch"] - ADD - 2.0)   # shroud lip bottom … top of its walls (2 mm under the rack tips)
    g["y_plate"] = (-30.5, g["y_sh"][1] + 4.0)
    g["rod_x1"] = g["F"] + 8.0                                    # rods end 8 mm into the end block (the carriage never passes x F − 10)
    g["shaft_in"] = FINGER["t"] + 1.6 + SHAFT_OFF                 # shaft x = M − shaft_in
    g["rack_x"] = (g["F"] - STROKE - g["shaft_in"] - 6.0 * math.pi / 2, g["F"] - g["shaft_in"] + 6.0 * math.pi / 2)
    return g


def r1_parts(opening=STROKE, cam=True):
    g = r1_geom()
    F, zb, zp = g["F"], g["zb"], g["zp"]
    M = F - opening                                               # moving pad face
    y0c, y1c = g["c_y"]
    py0, py1 = g["y_plate"]
    x0, x1 = g["x0"], g["x1"]
    zr = g["z_rod"]
    out = []
    # ---- grip_base: plate + −X end wall + garage + end block + the fixed finger
    zt = zb - g["plate_thin"]                                                                       # R2 mass cut: 4 mm plate …
    base = B(x0, x1, py0, py1, zt, zb)
    base += B(-18.0, 18.0, -16.0, 12.0, zp, zt + 0.01)                                              # … 6 mm at the spindle hub (the 4 × M3)
    base += B(16.0, F + 0.01, y0c, g["y_pin"][0] - 2.0, zp, zt + 0.01)                              # … and from the hub to the end block (the hook's load path)
    base += Pos(0, 0, zb) * (Cylinder(11.5, 2.3, align=MIN) - Cylinder(10.2, 10, align=MIN))     # spacer boss (lower inner race)
    base += B(x0, x0 + g["wall"], py0, py1, g["c_bot"] - 4.0, zt)                                   # −X end wall (rod ends)
    gx1 = x0 + g["garage"]                                                                          # garage (R17: encloses the open stop)
    base += B(x0, gx1, y0c - 4.5, y1c - 2.5, g["c_bot"] - 4.0, g["c_bot"] - 2.0)                    # … floor under the carriage
    base += B(x0, gx1, y1c - 4.5, py1, g["z_sh"][0] - 4.0, g["z_sh"][0] - 2.0)                      # … and stepped down under its shroud
    base += B(x0, gx1, y1c - 4.5, y1c - 2.5, g["z_sh"][0] - 4.0, g["c_bot"] - 2.0)                  # … the step (2 mm off the shroud lip)
    base += B(x0, gx1, y0c - 4.5, y0c - 2.5, g["c_bot"] - 4.0, zt)                                  # … −Y wall
    base += B(x0, gx1, g["y_sh"][1] + 2.0, py1, g["z_sh"][0] - 4.0, zt)                             # … +Y wall (outside the carriage shroud)
    base += B(F, x1, y0c, g["y_pin"][0] - 2.0, -118.0, zt)                                          # end block over the fixed finger
    fb, fpad, (pz0, pz1) = finger(F, +1, -118.0)
    base += fb
    base -= B(F + FINGER["t"] - 1.5, F + FINGER["t"] + 0.1, TAC_CH[0], TAC_CH[1], -156.0, -118.5)     # tactile lead channel up the back (W33a: beside the hook screws at y 0, which it crossed)
    base -= B(F + 1.5, F + 6.2, -6.5, 6.5, -163.5, -150.5)                                          # MLX90393 pocket behind the pad (W33a: 1.2 deeper: the lead leaves the board's back)
    yc = sum(TAC_CH) / 2                                                                            # its lead to the back channel: a diagonal slot beside the lower hook screw
    base -= Pos(F + 7.85, yc, -150.5) * Rot(0, -50.0, 0) * Box(10.5, TAC_CH[1] - TAC_CH[0], 3.2)
    base -= B(F + 7.0, F + FINGER["t"] + 0.1, TAC_CH[0], TAC_CH[1], -151.0, -145.0)
    # (W33a: the W25b Ø4 channel at (F + 8, 0) is gone: the tactile lead goes straight up from the back channel, HARNESS_R1 tac)
    base -= B(F + 5.0, F + 8.5, -8.5, 1.5, -112.0, zb + 0.01)                                     # W33a: end-block lightening pocket between the ToF and tactile lanes, over the rod seats (keeps the harness cuts mass-neutral)
    for z in HOOK_SCREW_Z:
        base -= cyl_x(0.0, z, 2.0, F + 4.0, F + FINGER["t"] + 0.1)                                  # hook screw inserts (M3 heat-set)
    for y in g["rod_y"]:
        base -= cyl_x(y, zr, BORE_D / 2 - 0.2, x0 - 1, g["rod_x1"] + 0.5)                           # rod seats (press fit), blind in the end block
    base -= cyl_z(0, 0, 4.0, zp - 1, zb + 3)                                                        # Ø8 wire pass (spindle bore)
    for px0, px1 in ((-136.0, -101.5), (-98.5, -71.5), (-68.5, -38.0)):                             # lightening pockets from the top (1.2 mm floor, 3 mm ribs)
        base -= B(px0, px1, -22.0, 12.0, zt + 1.2, zb + 0.01)
    for k in range(4):                                                                              # 4 × DIN 7984 M3 × 8 into the 6061 spindle
        a = math.pi / 2 * k + math.pi / 4
        base -= cyl_z(7.0 * math.cos(a), 7.0 * math.sin(a), 1.7, zp - 1, zb + 1)
        base -= cyl_z(7.0 * math.cos(a), 7.0 * math.sin(a), 3.25, zp - 1, zp + 2.6)
    for xr in RACK_SCREW_X:                                                                         # rack screws from the plate top
        base -= cyl_z(xr, (g["y_pin"][0] + g["y_pin"][1]) / 2, 1.7, zp - 1, zb + 1)
        base -= cyl_z(xr, (g["y_pin"][0] + g["y_pin"][1]) / 2, 2.9, zb - 2.0, zb + 1)
    for y in g["rod_y"]:                                                                            # rod retaining set screws in the end wall (−X)
        base -= cyl_z(x0 + g["wall"] / 2, y, 1.25, zr, zb + 0.01)
    lp = LOOP
    base -= B(F + 2.0, F + 13.0, -22.0, -16.0, -118.5, -116.4)                                      # ToF board pocket in the end block (flush)
    for xr in TOF_RIB_X:                                                                            # W39a: 4 crush ribs on its long walls hold the board (press, no screw)
        base += B(F + xr - 0.5, F + xr + 0.5, -22.0, -21.5, -118.0, -116.4) + B(F + xr - 0.5, F + xr + 0.5, -16.5, -16.0, -118.0, -116.4)
    base -= r1_harness_cuts(g)                                                                      # W33a: the lanes, slots and holes of HARNESS_R1
    out.append(("grip_base", base, "white"))
    # ---- fixed rack (printed on its side, 3 × M3 from the plate top into heat-set inserts)
    rk = rack(g["rack_x"][0], g["rack_x"][1], g["z_pitch"], True, g["y_pin"][0], g["y_pin"][1], back=g["rack_back"] + (zt - zp), phase=0.0)
    rz0, rz1 = g["z_pitch"] + DED + 1.5, zt - 1.5                                                  # R2 mass cut: a 4 mm web behind the teeth
    for ya, yb in ((g["y_pin"][0] - 0.1, g["y_pin"][0] + 2.0), (g["y_pin"][1] - 2.0, g["y_pin"][1] + 0.1)):
        rk -= B(g["rack_x"][0] + 3.0, g["rack_x"][1] - 3.0, ya, yb, rz0, rz1)
    for xr in RACK_SCREW_X:
        rk -= cyl_z(xr, (g["y_pin"][0] + g["y_pin"][1]) / 2, 2.0, zp - 4.0, zp + 0.1)
    out.append(("grip_rack", rk, "dark"))
    out += [(f"grip_rod_{k}", cyl_x(y, zr, ROD_D / 2, x0 + 0.5, g["rod_x1"]), ROD["colour"]) for k, y in enumerate(g["rod_y"])]
    # ---- moving: carriage + finger + pinion shroud (one print), STS3215, 36T pinion
    cx0, cx1 = M - FINGER["t"] - g["c_len"], M - FINGER["t"]
    car = B(cx0, cx1, y0c, y1c, g["c_bot"], g["c_top"])
    sx0, sx1 = cx1 - 1.6 - SERVO["l"], cx1 - 1.6
    ys0, ys1 = g["y_servo"]
    car -= B(sx0 - 0.3, sx1 + 0.3, ys0 - 0.3, ys1 + 1.0, g["z_s"] - SERVO["w"] / 2 - 0.3, g["z_s"] + SERVO["w"] / 2 + 0.3)  # servo pocket (open +Y)
    xs = M - g["shaft_in"]
    zs0, zs1 = g["z_sh"]
    ysa, ysb = g["y_sh"]
    sh = B(M - 44.0, M, ysa, ysb, zs0, zs1)                                                         # shroud +Y wall
    sh += B(M - 44.0, M, y1c - 0.01, ysb, zs0, zs0 + 1.5)                                           # … lip under the pinion
    sh += B(M - 44.0, M - 42.5, y1c - 0.01, ysb, zs0, zs1) + B(M - 1.5, M, y1c - 0.01, ysb, zs0, zs1)   # … end walls
    fm, mpad, _ = finger(M, -1, g["c_top"], toe=FINGER["toe_deg"], pull_lip=True, z_v=-118.0 - FINGER["v_top"])
    root = B(M - FINGER["t"], M, y0c, y1c, -118.0, g["c_top"])                  # full-width root block: the jaw's root closes flush on the end block
    root = Pos(M, 0, Z_TIP) * Rot(0, -FINGER["toe_deg"], 0) * Pos(-M, 0, -Z_TIP) * root
    for xx in (M - 43.25, M - 0.75):                                             # 2 × M2.5 up through the lip into the carriage
        sh -= cyl_z(xx, (y1c + ysb) / 2, 1.4, zs0 - 1, zs0 + 1.6)
    jaw = car + fm + root
    for y in g["rod_y"]:                                                         # the rods run through the carriage and the root block
        jaw -= cyl_x(y, zr, BORE_D / 2, cx0 - 1, M + 1)
    zpk = g["z_s"] + SERVO["w"] / 2 + 0.3 + 1.5                                  # R2 mass cut: pockets in the carriage's top block beside the rods
    for ya, yb in ((y0c + 1.6, g["rod_y"][0] - BORE_D / 2 - 1.5), (g["rod_y"][1] + BORE_D / 2 + 1.5, y1c - 1.0)):
        jaw -= B(cx0 + 2.0, cx1 - 1.0, ya, yb, zpk, g["c_top"] + 0.01)
    jaw -= cyl_z(M - lp["mov_in"], lp["y_mov"], 3.0, g["z_s"], g["c_top"] + 0.01)  # servo lead hole: the loop's moving end into the servo pocket (W33a: Ø5 → Ø6, the lead's turn into the layer)
    out.append(("jaw_moving", jaw, "white"))
    out.append(("grip_shroud", sh, "white"))                                     # pinion shroud: a separate print, off for the pinion screws
    out.append(("grip_servo", B(sx0, sx1, ys0, ys1, g["z_s"] - SERVO["w"] / 2, g["z_s"] + SERVO["w"] / 2)
                + cyl_y(xs, g["z_s"], 10.0, ys1, ys1 + HORN_T), "dark"))
    theta = -(opening / g["r_p"])                                  # rolls on the fixed rack (phase from the closed pose)
    pn = pinion(g["n"], xs, g["z_s"], g["y_pin"][0], g["y_pin"][1], theta + PIN_PHASE[g["n"]])
    pn -= cyl_y(xs, g["z_s"], 14.5, g["y_pin"][0] + 2.5, g["y_pin"][1] + 0.1) - cyl_y(xs, g["z_s"], 8.0, g["y_pin"][0], g["y_pin"][1] + 1)   # R2 mass cut: 2.5 mm web
    out.append(("grip_pinion", pn, "dark"))
    out += [("finray_fixed", fpad, "orange"), ("pad_moving", mpad, "orange"),
            ("pad_fixed", B(F + 1.6, F + 4.4, -6.0, 6.0, -163.0, -151.0), "dark"),
            ("finger_hook", hook(F + FINGER["t"], +1), "dark"),
            ("palm_tof", B(F + 2.5, F + 12.5, -21.5, -16.5, -118.0, -116.5), "dark")]
    if cam:
        out[0] = ("grip_base", out[0][1] + camera("rack1")[1], "white")
        out.append(("wrist_cam", camera("rack1")[0], "dark"))
    return out


def loop_bend_x(opening):
    """x of the rolling loop's bend apex (toward −X) at a given opening: it moves half the carriage's travel."""
    g, lp = r1_geom(), LOOP
    xm = R1["F"] - opening - lp["mov_in"]
    c = (lp["x_fix"] - (R1["F"] - STROKE - lp["mov_in"])) / 2 + lp["R"]
    return (lp["x_fix"] + xm) / 2 - c - lp["R"]


RACK_SCREW_X = (-95.0, -45.0, 5.0)
def r1_harness_cuts(g=None):
    """W33a: everything rack1's grip_base loses for the hand harness (HARNESS_R1). All of it removes material: W25b's
    plate-top grooves (never cut where the routes ran) and the 2 mm strips added under them are gone."""
    g = g or r1_geom()
    H, F, zb, zp = HARNESS_R1, g["F"], g["zb"], g["zp"]
    zt = zb - g["plate_thin"]
    t = H["trk"]
    hw, sw = t["w"] / 2, t["w_slot"] / 2
    c = B(-18.01, 4.0, -hw, hw, t["floor"], zb + 0.01)                              # ribbon: groove from the wire pass under the spindle face and the cap (6 mm hub)
    c += B(-12.5, -8.5, -hw, hw, zb - 0.01, zb + 2.5)                                # … and a gap in the spacer boss over it (the plate goes up round the laid ribbon)
    c += B(t["x_end"], -17.99, -sw, sw, zp - 0.01, zb + 0.01)                        # … through-slot (4 mm plate) into the bay, its floor cut under the ribbon's end
    lp = LOOP
    rx0, rx1 = H["riser"]
    c += B(lp["x_fix"] - rx0, lp["x_fix"] + rx1, lp["y_fix"] - 3.0, lp["y_fix"] + 2.5, zp - 0.01, zb + 0.01)   # GRP: the loop's fixed end rises through the plate
    gw, gd = H["groove"]
    (hx, hy), hr = H["tof"]["hole"], H["tof"]["r"]
    c += cyl_z(hx, hy, hr, -118.6, zb + 0.01)                                        # TOF: its own hole from the board pocket up through the end block
    zg = zb - gd + 1.2                                                               # its lead's centre in the lane groove (the guide draws a Qwiic lead r 0.8)
    c += B(hx - hr, hx + hr, hy - hr, hy + 9.0, zg - 5.8, zb + 0.01)                 # … the R 5 turn from the hole into the lane
    ty, rc = H["tof"], H["lane_r"]
    x0, y1, x1 = hx, ty["y"], H["sock"]["TOF"][0]                                    # TOF lane: x 33 to the +Y edge, then along it to the bay's socket row
    c += groove((x0, hy + 6.0), (x0, y1 - rc), zb + 0.005, w=gw, d=gd)
    c += groove((x0 - rc, y1), (x1 + 3.0, y1), zb + 0.005, w=gw, d=gd)
    o = (x0 - rc, y1 - rc)                                                           # the lead's R 10 corner (harness_cad's fillet): an arc of groove
    ring = Pos(o[0], o[1], zb + 0.005 - gd) * (Cylinder(rc + gw / 2, gd, align=MIN) - Cylinder(rc - gw / 2 - 1.2, gd, align=MIN))   # (+1.2 inside: the drawn lead cuts the arc)
    c += ring & B(o[0], o[0] + rc + gw, o[1], o[1] + rc + gw, zb - gd - 1.0, zb + 1.0)
    tx = H["tac"]                                                                    # TAC: straight up from the finger's back channel through the end block,
    c += cyl_z(tx["x"], sum(TAC_CH) / 2, tx["r"], -118.7, zb + 0.01)                 # then on the plate top along the +Y edge, outboard of the TOF groove
    zc = zb + 1.0                                                                    # (a lead r 0.8 lying on the plate)
    c += B(tx["x"] - tx["r"], tx["x"] + tx["r"], sum(TAC_CH) / 2 - tx["r"], sum(TAC_CH) / 2 + 9.0, zc - 5.8, zb + 0.01)   # … its R 5 turn onto the plate
    return c


def groove(q0, q1, zb, w=5.0, d=4.0):      # a straight groove (square ends w/2 past each point), d deep under zb
    import math as _m
    (x0, y0), (x1, y1) = q0, q1
    L = _m.hypot(x1 - x0, y1 - y0) + w
    a = _m.degrees(_m.atan2(y1 - y0, x1 - x0))
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, zb - d / 2 + 0.005) * Rot(0, 0, a) * Box(L, w, d + 0.01)
PIN_PHASE = {36: math.pi / 36, 18: math.pi / 18}               # tooth phase that meshes the rack at the closed pose (visual)


# ------------------------------------------------------------------------------------------------ rack2 (a)
R2 = dict(plate_t=6.0, n=18, rod_y=(-31.5, 30.5), blk=20.0, wall=4.0, stop_gap=2.0, y_pin=(17.0, 17.0 + FACE_B),
          bridge=None)


def r2_geom():
    g = dict(R2)
    zb = _zb()
    g["zb"], g["zp"] = zb, zb - g["plate_t"]
    g["r_p"] = g["n"] * MOD / 2                                    # 9
    g["zA_back"] = g["zp"] - 2.0                                   # upper rack slides 2 mm under the plate (moving ≥ 2, R15)
    g["zA"] = g["zA_back"] - 4.0 - DED                             # its pitch line (teeth down)
    g["z_s"] = g["zA"] - g["r_p"]
    g["zB"] = g["z_s"] - g["r_p"]                                  # lower rack pitch line (teeth up)
    g["y_servo"] = (g["y_pin"][0] - 2.0 - HORN_T - SERVO["h"], g["y_pin"][0] - 2.0 - HORN_T)
    g["sl"] = (-SERVO["l"] + SHAFT_OFF - 1.6, SHAFT_OFF + 1.6)    # fixed sleeve x
    g["sl_bot"] = g["z_s"] - SERVO["w"] / 2 - 1.6
    g["z_rod"] = g["z_s"]
    g["bridge"] = (g["sl_bot"] - 5.0, g["sl_bot"] - 2.0)           # finger bridges pass 2 mm under the fixed servo sleeve (moving, R15)
    half = STROKE / 2
    g["x1"] = half + g["blk"] + g["stop_gap"] + g["wall"]
    g["x0"] = -g["x1"]
    g["rackL"] = half + 6.0 + g["blk"]                             # rack length (covers the pinion over the half stroke)
    return g


def r2_parts(opening=STROKE, cam=True):
    g = r2_geom()
    zb, zp = g["zb"], g["zp"]
    a, b = -opening / 2, opening / 2                               # pad faces of finger A (−X) and B (+X)
    x0, x1, zr = g["x0"], g["x1"], g["z_rod"]
    ry0, ry1 = g["rod_y"]
    yl, yh = ry0 - 5.0, ry1 + 5.0
    out = []
    base = B(x0, x1, yl, yh, zp, zb)
    base += Pos(0, 0, zb) * (Cylinder(11.5, 2.3, align=MIN) - Cylinder(10.2, 10, align=MIN))
    for xe in (x0, x1 - g["wall"]):
        base += B(xe, xe + g["wall"], yl, yh, g["bridge"][0] - 3.0, zp)
    for y in (ry0, ry1):
        base -= cyl_x(y, zr, BORE_D / 2 - 0.2, x0 - 1, x1 + 1)
    base -= cyl_z(0, 0, 4.0, zp - 1, zb + 3)
    for k in range(4):
        aa = math.pi / 2 * k + math.pi / 4
        base -= cyl_z(7.0 * math.cos(aa), 7.0 * math.sin(aa), 1.7, zp - 1, zb + 1)
        base -= cyl_z(7.0 * math.cos(aa), 7.0 * math.sin(aa), 3.25, zp - 1, zp + 2.6)
    out.append(("grip_base", base, "white"))
    ys0, ys1 = g["y_servo"]
    sl = B(g["sl"][0], g["sl"][1], ys0 - 1.6, ys1, g["sl_bot"], zp)
    sl -= B(g["sl"][0] + 1.6, g["sl"][1] - 1.6, ys0 - 0.3, ys1 + 1, g["z_s"] - SERVO["w"] / 2 - 0.3, g["z_s"] + SERVO["w"] / 2 + 0.3)
    sl -= B(-24.5, -13.5, -21.5, -15.5, g["sl_bot"] - 0.1, g["sl_bot"] + 1.6)          # ToF pocket (looks down between the fingers)
    out.append(("grip_servo_sleeve", sl, "white"))
    out.append(("grip_servo", B(g["sl"][0] + 1.6, g["sl"][1] - 1.6, ys0, ys1, g["z_s"] - SERVO["w"] / 2, g["z_s"] + SERVO["w"] / 2)
                + cyl_y(0.0, g["z_s"], 10.0, ys1, ys1 + HORN_T), "dark"))
    th = -(opening / 2) / g["r_p"]
    out.append(("grip_pinion", pinion(g["n"], 0.0, g["z_s"], g["y_pin"][0], g["y_pin"][1], th + PIN_PHASE[g["n"]]), "dark"))
    py0, py1 = g["y_pin"]
    L = g["rackL"]
    for nm, face, sgn, zp_, down in (("A", a, -1, g["zA"], True), ("B", b, +1, g["zB"], False)):
        # carriage: −Y and +Y rod blocks outboard of the finger face, a bridge under the servo, the finger below
        bx0, bx1 = (face - g["blk"], face) if sgn < 0 else (face, face + g["blk"])
        zt = g["zA_back"] if nm == "A" else -116.0
        zbt = -127.0 if nm == "A" else g["bridge"][1]
        car = B(bx0, bx1, yl + 0.5, ry0 + 5.0, -127.0, -116.0) + B(bx0, bx1, py1 + 2.0, yh - 0.5, zbt, zt)
        car += B(bx0, bx1, yl + 0.5, yh - 0.5, g["bridge"][0], g["bridge"][1])
        car += B(bx0, bx1, yl + 0.5, ry0 + 5.0, g["bridge"][1] - 0.01, -127.0)
        car += B(bx0, bx1, py1 + (4.0 if nm == "A" else 2.0), yh - 0.5, g["bridge"][1] - 0.01, -116.0)   # A: 2 mm clear of rack B's web
        for y in (ry0, ry1):
            car -= cyl_x(y, zr, BORE_D / 2, bx0 - 1, bx1 + 1)
        fb, pad, (pz0, pz1) = finger(face, sgn, g["bridge"][1], toe=FINGER["toe_deg"] if nm == "A" else 0.0, pull_lip=(nm == "A"))
        out.append((f"jaw_{'moving' if nm == 'A' else 'b'}", car + fb, "white"))
        rx0, rx1 = (bx0, bx0 + L) if sgn < 0 else (bx1 - L, bx1)
        shift = (-(opening / 2)) if nm == "A" else (opening / 2)
        web = B(rx0, rx1, py1 - 0.01, py1 + 2.0, zp_ + DED, zp_ + DED + 4.0) if down else B(rx0, rx1, py1 - 0.01, py1 + 2.0, zp_ - DED - 4.0, zp_ - DED)
        out.append((f"grip_rack_{nm.lower()}", rack(rx0, rx1, zp_, down, py0, py1, back=4.0, phase=shift) + web, "dark"))   # web to the +Y rod block
        if nm == "B":
            out += [("finray_fixed", pad, "orange"), ("finger_hook", hook(face + FINGER["t"], +1, z_top=g["bridge"][1] - 1.0, screws_z=HOOK_SCREW_Z2), "dark"),
                    ("pad_fixed", B(face + 1.6, face + 4.4, -6.0, 6.0, -163.0, -151.0), "dark")]
        else:
            out.append(("pad_moving", pad, "orange"))
    out += [(f"grip_rod_{k}", cyl_x(y, zr, ROD_D / 2, x0 + 0.5, x1 - 0.5), ROD["colour"]) for k, y in enumerate((ry0, ry1))]
    out.append(("palm_tof", B(-24.0, -14.0, -21.0, -16.0, g["sl_bot"] + 0.05, g["sl_bot"] + 1.55), "dark"))   # in a pocket in the sleeve floor
    if cam:
        out[0] = ("grip_base", out[0][1] + camera("rack2")[1], "white")
        out.append(("wrist_cam", camera("rack2")[0], "dark"))
    return out


# ------------------------------------------------------------------------------------------------ shared
MOVING = {"rack1": ("jaw_moving", "grip_servo", "grip_pinion", "pad_moving", "grip_shroud"),
          "rack2": ("jaw_moving", "jaw_b", "grip_rack_a", "grip_rack_b", "pad_moving", "finray_fixed", "finger_hook", "pad_fixed")}


def parts(variant, opening=STROKE):
    return (r1_parts if variant == "rack1" else r2_parts)(opening)


def geom(variant):
    return r1_geom() if variant == "rack1" else r2_geom()


# Wrist camera (W25b): on the static side of the gripper, as hand_study.md §5 / Fable #1 ask: 35–40 mm out of the jaw
# plane on −Y (away from the forearm), tilted ≈ 30–35° to look into the jaw. A palm mount (W24c's proposal, hand frame
# before the roll) was drawn first and rejected: from anywhere on the palm the gripper's base plate (±30 mm, 190 mm long)
# hides the fingertips (gripper_rack.md, camera rows). Consequence: the camera rides the wrist roll, so its lead must cross
# the roll cassette: a USB UVC OV9281 board (4-core lead, ≈ 2.5 mm) instead of the CSI module + the wrist CSI bridge
# (a 16 mm FFC cannot wind there); the roll cassette grows 8 → 10 mm (hand.WR_CASS). Electrical owner's call (BOM, report).
CAMS = {"rack1": dict(c=(30.0, -50.0, -87.0), target=(15.0, 0.0, -160.0)),   # above the plate, off its −Y edge: R17-shielded from the carriage by the plate
        "rack2": dict(c=(48.0, -59.0, -118.0), target=(20.0, 0.0, -160.0))}
CAM = dict(size=(25.0, 25.0, 16.0))                                # OV9281 USB board + lens (ESTIMATE)


def camera(variant):
    """(camera part, bracket part) in the hand frame, at roll 0. The bracket is part of grip_base."""
    c, t = CAMS[variant]["c"], CAMS[variant]["target"]
    d = [t[i] - c[i] for i in range(3)]
    ry = math.degrees(math.atan2(-d[0], -d[2]))
    rx = math.degrees(math.atan2(d[1], math.hypot(d[0], d[2])))
    cam = Pos(*c) * Rot(rx, -ry, 0) * Box(*CAM["size"])
    if variant == "rack1":
        br = B(12.0, 17.0, -60.0, -30.49, -104.4, -94.0) + B(43.0, 48.0, -60.0, -30.49, -104.4, -94.0)   # two cheeks off the plate −Y edge clamp the camera (its view passes between them)
    else:
        br = B(36.0, 60.0, -50.0, -36.5, -106.4, -100.4) + B(40.0, 56.0, -60.0, -44.0, -112.0, -106.39)   # ear on the plate −Y edge, the camera seats on its foot
    return cam, br


def camera_back(variant="rack1"):
    """W33a: the camera board's back face (its USB header, the camera lead's plug): centre and outward normal, hand frame."""
    c, t = CAMS[variant]["c"], CAMS[variant]["target"]
    d = [t[i] - c[i] for i in range(3)]
    ry = math.degrees(math.atan2(-d[0], -d[2]))
    rx = math.degrees(math.atan2(d[1], math.hypot(d[0], d[2])))
    n = (Rot(rx, -ry, 0) * Pos(0, 0, 1)).position
    n = (n.X, n.Y, n.Z)
    return tuple(c[i] + n[i] * CAM["size"][2] / 2 for i in range(3)), n


def camera_tilt(variant):
    c, t = CAMS[variant]["c"], CAMS[variant]["target"]
    return math.degrees(math.acos((c[2] - t[2]) / math.dist(c, t))), round(abs(c[1]), 1)


def camera_view(variant, openings=(STROKE, 30.0, 0.0)):
    """Line of sight from the camera to three points in the jaw (just inside the fixed face, 15 mm in, 40 mm in): blocked
    by which parts (the camera's own bracket excluded)."""
    import numpy as np
    c = np.array(CAMS[variant]["c"], float)
    rows = []
    for o in openings:
        P = [(n, p) for n, p, _ in parts(variant, o) if n != "wrist_cam"]
        F = R1["F"] if variant == "rack1" else o / 2
        for dx in (3.0, 15.0, 40.0):
            t = np.array((F - dx, 0.0, -162.0))
            if variant == "rack1" and F - dx < F - o:
                continue
            a = c + (t - c) / np.linalg.norm(t - c) * 15.0           # start outside the camera body
            names = [n for n, p in P if _shielded(tuple(a), tuple(t), [p])]
            rows.append(dict(opening=o, target=[round(v, 1) for v in t], blocked_by=names))
    return rows


def camera_seat(variant="rack1"):
    """W29a: line of sight from the wrist camera to the hook lip's seat (by the plate, mid-seat, at the up-stand) and the
    up-stand's top, jaw open: the camera's bar fix (σ 3 mm, tasks_sim) is taken on what the lip will go under."""
    import numpy as np
    if variant != "rack1":
        return []
    c = np.array(CAMS[variant]["c"], float)
    hg = hook_geom()
    P = [(n, p) for n, p, _ in parts(variant, STROKE) if n != "wrist_cam"]
    rows = []
    for what, x, z in (("seat by the plate", hg["plate_face_x"] + 2.0, hg["seat_z"] + 1.0), ("mid-seat", sum(hg["seat_x"]) / 2, hg["seat_z"] + 1.0),
                       ("seat at the up-stand", hg["seat_x"][1] - 1.0, hg["seat_z"] + 1.0), ("up-stand top", hg["end_x"] - 1.0, hg["stand_top_z"] + 0.5)):
        t = np.array((x, 0.0, z))
        a = c + (t - c) / np.linalg.norm(t - c) * 15.0
        rows.append(dict(target=what, at=[round(float(v), 1) for v in t], blocked_by=[n for n, p in P if _shielded(tuple(a), tuple(t), [p])]))
    return rows


def fasteners(variant):
    """Every gripper fastener (hand frame, mm), in rnd/video/web_export_cad.py's entry format minus the world placement:
    label, kind (shcs, lowhead, set, insert, pin), nominal d, length L, head-top point, axis (unit, out of the hole toward
    the driver), src, removed (part-name keys taken off before the tool can reach it: the service order)."""
    g = geom(variant)
    out = []

    def add(label, kind, d, L, head, axis, src, removed=(), at=STROKE):
        out.append(dict(label=label, kind=kind, d=d, L=L, head=tuple(round(v, 2) for v in head), axis=axis, src=src, removed=tuple(removed), at=at))
    zp = g["zp"]
    rem = ("jaw_moving", "grip_servo", "grip_pinion", "pad_moving", "grip_rod", "jaw_b", "grip_rack_a", "grip_rack_b", "finray_fixed",
           "finger_hook", "pad_fixed", "grip_servo_sleeve")
    for k in range(4):
        a = math.pi / 2 * k + math.pi / 4
        add(f"base → spindle M3 {45 + 90 * k}°", "lowhead", 3.0, 8.0, (7 * math.cos(a), 7 * math.sin(a), zp + 2.6 - 2.0), (0, 0, -1),
            "DIN 7984 M3 × 8 into the 6061 spindle's tapped holes (hand.wrist_roll_parts); head in a Ø6.5 × 2.6 counterbore",
            removed=rem if variant == "rack2" else ("jaw_moving", "grip_servo", "grip_pinion", "pad_moving", "grip_rod"))
    if variant == "rack1":
        yr = (g["y_pin"][0] + g["y_pin"][1]) / 2
        for xr in RACK_SCREW_X:
            add(f"rack M3 x {xr:+.0f}", "shcs", 3.0, 8.0, (xr, yr, g["zb"]), (0, 0, 1),
                "ISO 4762 M3 × 8 from the plate top (head in a Ø5.8 × 2 counterbore) into a heat-set insert in the rack", removed=("hand_wr_", "hand_palm"))
        for y in g["rod_y"]:
            add(f"rod set screw y {y:+.0f}", "set", 2.5, 4.0, (g["x0"] + g["wall"] / 2, y, g["zb"]), (0, 0, 1),
                "ISO 4026 M2.5 × 4 cup point down through the plate onto the rod end (gripper off the spindle)", removed=("hand_wr_", "hand_palm"))
        M = g["F"] - STROKE
        sx1 = M - FINGER["t"] - 1.6
        for dz in (-8.0, 8.0):                   # the servo goes into the carriage on the bench, before the carriage goes on the rods
            add(f"servo retainer M2.5 z {g['z_s'] + dz:+.0f} (carriage on the bench)", "shcs", 2.5, 8.0, (sx1 - SERVO["l"] + 4.0, g["y_servo"][1] + 0.6, g["z_s"] + dz), (0, 1, 0),
                "M2.5 × 8 through the STS3215's outboard-end mounting ear into a carriage insert (ESTIMATE: ear pattern from the SO-ARM100 model)",
                removed=("grip_pinion", "grip_rack", "grip_base", "grip_rod"))
        xs = M - g["shaft_in"]
        h = 9.9 / 2
        for dx, dz in ((h, h), (h, -h), (-h, h), (-h, -h)):
            add(f"pinion → horn M3 ({dx:+.0f}, {dz:+.0f})", "shcs", 3.0, 8.0, (xs + dx, g["y_pin"][1], g["z_s"] + dz), (0, 1, 0),
                "ISO 4762 M3 × 8 on the horn's 9.9 mm square (as the KX44 horn adapter); shroud off", removed=("grip_base", "grip_shroud"))
        for xx in (M - 43.25, M - 0.75):
            add(f"shroud M2.5 x {xx:+.1f}", "shcs", 2.5, 6.0, (xx, (g["c_y"][1] + g["y_sh"][1]) / 2, g["z_sh"][0]), (0, 0, -1),
                "ISO 4762 M2.5 × 6 up through the shroud lip into carriage inserts (carriage on the bench)", removed=("grip_base", "grip_rod", "grip_rack"))
        hb = g["F"] + FINGER["t"] + HOOK["plate_t"]
    else:
        for xs_ in (-25.0, 5.0):
            add(f"sleeve → plate M3 x {xs_:+.0f}", "shcs", 3.0, 10.0, (xs_, 0.0, g["zb"]), (0, 0, 1), "ISO 4762 M3 × 10 from the plate top into sleeve inserts",
                removed=("hand_wr_", "hand_palm"))
        h = 9.9 / 2
        for dx, dz in ((h, h), (h, -h), (-h, h), (-h, -h)):
            add(f"pinion → horn M3 ({dx:+.0f}, {dz:+.0f})", "shcs", 3.0, 8.0, (dx, g["y_pin"][1], g["z_s"] + dz), (0, 1, 0),
                "ISO 4762 M3 × 8 on the horn's 9.9 mm square (before the carriages and rods go on)", removed=("grip_rack", "jaw_", "grip_base", "grip_rod", "finray", "pad_", "finger_hook"))
        for nm, sgn in (("a", -1), ("b", 1)):
            for xx in (6.0, 14.0):
                add(f"rack {nm} → carriage M3 x {sgn * (STROKE / 2 + xx):+.0f}", "shcs", 3.0, 10.0,
                    (sgn * (STROKE / 2 + xx), g["rod_y"][1] + 5.0, g["zA"] + 2.0 if nm == "a" else g["zB"] - 2.0), (0, 1, 0),
                    "ISO 4762 M3 × 10 through the +Y rod block into the rack (jaw open)", removed=())
        hb = STROKE / 2 + FINGER["t"] + HOOK["plate_t"]
    for z in (HOOK_SCREW_Z if variant == "rack1" else HOOK_SCREW_Z2):
        add(f"hook M3 z {z:.0f}", "shcs", 3.0, 10.0, (hb if variant == "rack1" else FINGER["t"] + HOOK["plate_t"], 0.0, z), (1, 0, 0),
            "ISO 4762 M3 × 10 into heat-set inserts in the finger back" + ("" if variant == "rack1" else " (jaw closed)"), removed=(), at=STROKE if variant == "rack1" else 0.0)
    zl0 = Z_TIP + HOOK["above_tip"]
    add("hook pin Ø3 × 22", "pin", 3.0, 22.0, (hb + 2.5, FINGER["w"] / 2, zl0 + (HOOK["rise"] * 2.5 / (HOOK["proud"] - HOOK["plate_t"]) + HOOK["h"]) / 2),
        (0, 1, 0), "ISO 2338 Ø3 m6 × 22 steel dowel along the lip (D21)", removed=())
    cc = CAMS[variant]["c"]
    for dx in (-6.0, 6.0):
        add(f"camera M2 x {cc[0] + dx:+.0f}", "shcs", 2.0, 8.0, (cc[0] + dx, cc[1] - 13.0, cc[2] + 4.0), (0, -1, 0),
            "M2 × 8 through the camera board into the bracket (ESTIMATE)", removed=("wrist_cam",))
    return out


def masses(variant, density=1.30):
    """kg, FROM CAD volumes: printed PETG-CF at 70 % effective density (as hand.masses), steel 7.85, silicone 1.2."""
    P = dict((n, p) for n, p, _ in parts(variant))
    pr = sum(P[n].volume for n in P if n in ("grip_base", "jaw_moving", "jaw_b", "grip_rack", "grip_rack_a", "grip_rack_b", "grip_pinion", "grip_shroud",
                                                  "grip_servo_sleeve")) / 1e6 * density * 0.7
    out = {"printed (base, carriage(s) + fingers, rack(s), pinion)": pr,
           ROD["label"]: sum(P[n].volume for n in P if n.startswith("grip_rod")) * ROD["rho"] / 1000,
           "hook (PETG-CF 80 %) + Ø3 pin": P["finger_hook"].volume / 1e6 * density * 0.8 + 0.0012,
           "silicone pads": (P["finray_fixed"].volume + P["pad_moving"].volume) * 1.2e-6,
           "screws, inserts, set screws (ESTIMATE)": 0.006 + 0.0004 * len(fasteners(variant)),
           "tactile board + ToF board (ESTIMATE, as today)": 0.006}
    return out


def pivot_gripper_mass(density=1.27):
    """The same roll-up for today's pivot gripper (hand.py), so the params delta compares like with like."""
    from . import hand
    P = dict((n, p) for n, p, _ in hand._gripper_parts_pivot())
    pr = sum(P[n].volume for n in ("grip_base", "grip_servo_sleeve", "jaw_moving", "jaw_fixed")) / 1e6 * density * 0.7
    return {"printed (base, sleeve, moving jaw, fixed stem)": pr,
            "D21 finger hook (PETG-CF, 80 %) + Ø3 pin": hand.finger_hook().volume / 1e6 * 1.3 * 0.8 + 0.004,
            "TPU fin-ray fingers + pads, screws (ESTIMATE, hand.masses)": 0.02}


# Harness features cut in the CAD above (docs/rnd/harness.md "Harness as built": hand-side rows), hand frame, mm.
HARNESS_FEATURES = {
    "rack1": [  # W33a (HARNESS_R1): one lane per lead, plugs in the breakout bay / at the camera
        ("grip_base", "Ø8 wire pass (spindle bore) through the plate", (0, 0, -103), "L/R-TRK-W"),
        ("grip_base", "ribbon groove 4.2 wide from the wire pass under the spindle face and the cap (centre z −103.4: ≥ 2 mm under the static cap over the roll), a 4 mm gap in the spacer boss over it, a 5.6 mm through-slot from x −18 into the bay", (-20, 0, -103.4), "L/R-TRK-W"),
        ("grip_base", "breakout bay = the lightening pocket x −68.5 … −38 behind the palm: the ribbon ends there (floor cut under its end); 3 sockets (GRP, TOF, TAC) on its floor, plugged from above", (-53, -5, -103.2), "L/R-TRK-W, GRP, TOF, TAC"),
        ("grip_base", "GRP riser slot through the plate at x −53.5 … −48, y −29 … −23.5 (the loop's fixed end, now behind the palm)", (-50, -26, -103), "L/R-GRP"),
        ("grip_base", "6 mm loop layer under the plate (enclosed by the plate, the carriage top, the end wall): the servo lead's rolling loop lies flat, fixed run at y −26 under the plate, moving run at y 0 on the carriage, bend toward −X, R 13, ±55 mm", (-80, -13, -109.4), "L/R-GRP"),
        ("jaw_moving", "Ø6 lead hole through the carriage top into the servo pocket (the loop's moving end, 14 mm behind the pad face; W33a: Ø5 → Ø6)", (-94, 0, -116), "L/R-GRP"),
        ("grip_base", "ToF: its own Ø3.2 hole from the board pocket up through the end block, an R 5 turn pocket, a 2 × 1.8 plate-top groove x 33 → the +Y lane y 28.2 (R 10 arc)", (33, -19, -110), "L/R-TOF"),
        ("grip_base", "tactile: channel 1.5 × 3 up the fixed finger's back beside the hook screws (y 2.6 … 5.6; W25b's y 0 channel crossed both screws), a diagonal slot from the MLX90393 pocket (1.2 mm deeper), a Ø2.6 hole straight up through the end block; the W25b Ø4 channel at x 38 is gone", (40.3, 4.1, -135), "L/R-TAC"),
        ("finger_hook", "matching groove in the hook plate over the finger's back channel (y 2.6 … 5.6)", (40.8, 4.1, -140), "L/R-TAC"),
        ("grip_base", "camera USB lead (the ribbon's USB tail): open lane on the plate top along the −Y edge (y −29.2), no cut; plugs into the camera's back", (-10, -29.2, -99), "L/R-CAM"),
    ],
    "rack2": [
        ("grip_base", "Ø8 wire pass (spindle bore) through the plate", (0, 0, -103), "L/R-TRK-W"),
        ("jaw_b", "tactile lead: the pad is on moving finger B, so its lead needs a flex loop (not drawn: rack2 is the comparison)", (60, 0, -150), "L/R-TAC"),
    ],
}


# ------------------------------------------------------------------------------------------------ checks
def _fuse(ps):
    out = None
    for p in ps:
        out = p if out is None else out + p
    return out


def sweep(variant, steps=None):
    """Jaw sweep over the full stroke: every moving part against every static part (volume of intersection), the
    minimum distance moving ↔ static outside the finger pair (nips against the servo or the body), and the finger
    gap. The pinion ↔ rack mesh is excluded here and checked analytically (mesh())."""
    steps = steps or [STROKE, 90, 70, 50, 30, 15, 6, 2, 0.5, 0.0]
    mv = MOVING[variant]
    rows = []
    for o in steps:
        P = parts(variant, o)
        mov = [(n, p) for n, p, _ in P if n in mv]
        sta = [(n, p) for n, p, _ in P if n not in mv]
        clash, near = [], []
        for nm, pm in mov:
            for ns, ps in sta:
                if {nm, ns} & {"grip_pinion"} and ({nm, ns} & {"grip_rack"} or any(x.startswith("grip_rack") for x in (nm, ns))):
                    continue
                if variant == "rack2" and ("grip_pinion" in (nm, ns)) and any(x.startswith("grip_rack") for x in (nm, ns)):
                    continue
                bm, bs = pm.bounding_box(), ps.bounding_box()
                if bm.min.X > bs.max.X + 3 or bs.min.X > bm.max.X + 3 or bm.min.Y > bs.max.Y + 3 or bs.min.Y > bm.max.Y + 3 or bm.min.Z > bs.max.Z + 3 or bs.min.Z > bm.max.Z + 3:
                    continue
                try:
                    v = (pm & ps).volume
                except Exception:
                    v = 0.0
                jaw_pair = _is_jaw_pair(nm, ns)
                if v > 0.01 and not (jaw_pair and o == 0.0 and v < 2.0) and not _is_running(nm, ns):
                    clash.append((nm, ns, round(v, 2)))
                if not jaw_pair and not _is_running(nm, ns):
                    try:
                        near.append((round(pm.distance_to(ps), 2), nm, ns))
                    except Exception:
                        pass
        if variant == "rack2":                                   # A and B move against each other
            a = [p for n, p in mov if n in ("jaw_moving", "grip_rack_a", "pad_moving")]
            b = [p for n, p in mov if n in ("jaw_b", "grip_rack_b", "finray_fixed", "finger_hook", "pad_fixed")]
            for pa in a:
                for pb in b:
                    try:
                        v = (pa & pb).volume
                    except Exception:
                        v = 0.0
                    if v > 0.01 and o > 0.0:
                        clash.append(("A side", "B side", round(v, 2)))
        gap = _finger_gap(P, variant)
        rows.append(dict(opening=o, clash=clash, min_static=min(near) if near else None, tip_gap=gap["tip"], root_gap=gap["root"]))
    return rows


def _is_jaw_pair(a, b):
    s = {a, b}
    jaw = {"jaw_moving", "pad_moving", "grip_base", "finray_fixed", "jaw_b", "finger_hook", "pad_fixed", "grip_shroud"}
    return s <= jaw and ("jaw_moving" in s or "pad_moving" in s or "grip_shroud" in s)


def _is_running(a, b):
    """Designed sliding fits: the rods in their carriage bores."""
    s = {a, b}
    return any(x.startswith("grip_rod") for x in s) and (s & {"jaw_moving", "jaw_b"})


def _finger_gap(P, variant):
    """Gap between the two finger faces at the tip edge and at the V-groove top (mm), from the CAD vertices."""
    D = dict((n, p) for n, p, _ in P)
    if variant == "rack1":
        fa, fb = D["jaw_moving"], D["grip_base"]
    else:
        fa, fb = D["jaw_moving"], D["jaw_b"]
    g = geom(variant)

    if variant == "rack1":
        win = {-1: (g["F"] - 200, g["F"] + 0.01), +1: (g["F"] - 0.01, g["F"] + 5)}
    else:
        win = {-1: (-90, 0.5), +1: (-0.5, 90)}

    def face_x(part, z, side):
        sl = part & B(win[side][0], win[side][1], -FINGER["w"] / 2 + 1, FINGER["w"] / 2 - 1, z - 0.25, z + 0.25)
        if sl.volume < 1e-6:
            return None
        xs = [v.X for v in sl.vertices()]
        return max(xs) if side < 0 else min(xs)
    out = {}
    for k, z in (("tip", Z_TIP + 0.3), ("root", -120.0 if variant == "rack1" else g["bridge"][1] - 1.0)):
        xa, xb = face_x(fa, z, -1), face_x(fb, z, +1)
        out[k] = None if xa is None or xb is None else round(xb - xa, 2)
    return out


def mesh(variant):
    """Analytic mesh check: centre distance vs pitch radius + rack pitch line, radial clearance at the root (≥ 0.25 m),
    turns over the stroke (single-turn: < 1), and the tooth stress at the firmware cap (Lewis, tip load, one tooth)."""
    g = geom(variant)
    n = g["n"]
    r = n * MOD / 2
    if variant == "rack1":
        cd = g["z_pitch"] - g["z_s"]
        travel = STROKE
        F_cap = 1.0 / (r / 1000)                   # one rack: F = τ / r
        F_hold = 30.0
        tau_hold = F_hold * r / 1000
    else:
        cd = g["zA"] - g["z_s"]
        travel = STROKE / 2
        F_cap = 1.0 / (2 * r / 1000)               # two racks: τ = 2·F·r per finger force F … each mesh carries F
        F_hold = 30.0
        tau_hold = 2 * F_hold * r / 1000
    turns = travel / (math.pi * 2 * r)
    Y = {18: 0.309, 36: 0.377}[n]                   # Lewis form factor, 20° full depth (Shigley table 14-2; 36T interpolated 34–38)
    sig_p = F_cap / (FACE_B * MOD * Y)
    sig_r = F_cap / (FACE_B * MOD * 0.485)          # rack (n → ∞)
    stall = 2.94
    return dict(n=n, pitch_d=2 * r, centre_dist=round(cd, 3), expected=r, clearance=round(DED - ADD, 2), turns=round(turns, 3),
                deg=round(turns * 360, 1), F_cap_N=round(F_cap, 1), tau_hold_Nm=round(tau_hold, 3), sigma_pinion_MPa=round(sig_p, 1),
                sigma_rack_MPa=round(sig_r, 1), sigma_hold_MPa=round(F_hold / (FACE_B * MOD * Y), 1),
                F_stall_N=round(stall / (r / 1000) / (2 if variant == "rack2" else 1), 0),
                sigma_stall_MPa=round(stall / (r / 1000) / (2 if variant == "rack2" else 1) / (FACE_B * MOD * Y), 1))


def hand_calcs():
    """Fingertip at 30 N and the hook lip at 100 N static (hand calcs; PETG-CF printed on its side, in-layer)."""
    E, S_y = 4000.0, 45.0                          # MPa: PETG-CF in-layer modulus / strength, ESTIMATE (datasheets 3.5–5 GPa, 40–55 MPa)
    f = FINGER
    b, t = f["w"], f["t"]
    I = b * t ** 3 / 12
    rows = []
    for L, what in ((47.6, "rack1 finger (48 mm free, root at the rod layer)"), (31.0, "rack2 finger (31 mm free, root at the bridge)")):
        F = 30.0
        a = L - 3.0                                # load 3 mm above the tip (pad contact)
        M = F * a
        sig = 6 * M / (b * t ** 2)
        d = F * a ** 2 * (3 * L - a) / (6 * E * I)
        rows.append(dict(case=f"{what}: 30 N grip 3 mm above the tip", M_Nmm=round(M), sigma_MPa=round(sig, 1), SF=round(S_y / sig, 1),
                         deflection_mm=round(d, 2)))
    # the 2 mm tip itself: 30 N edge-on over the 22 mm width at the land, section 3 mm up (4.4 mm thick)
    th = f["tip"] + (f["t"] - f["tip"]) * 3.0 / f["chamfer"]
    M = 30.0 * 2.0
    sig = 6 * M / (b * th ** 2)
    rows.append(dict(case="2 mm tip: 30 N at the land, section 3 mm up (4.4 mm)", M_Nmm=round(M), sigma_MPa=round(sig, 2), SF=round(S_y / sig, 0),
                     deflection_mm=None, note=f"contact pressure on the 1 × 22 mm land {30.0 / (1.0 * b):.1f} MPa"))
    h, hg = HOOK, hook_geom()
    Fh = 100.0
    # W29a lip: the 100 N at the bar's centre with the bar pushed out against the up-stand (worst lever), the bar 12 mm
    xl = hg["seat_x"][1] - BAR_T / 2
    for xc, what, hole in ((hg["plate_face_x"], "root at the plate face", False), (hg["plate_face_x"] + 2.5, "through the Ø3 pin bore (bore not counted as material)", True)):
        th = hg["seat_z"] - (hg["underside_z"][0] + h["rise"] * (xc - hg["plate_face_x"]) / (hg["end_x"] - hg["plate_face_x"]))
        M = Fh * (xl - xc)
        I = b * (th ** 3 - ((h["pin_d"] + 0.2) ** 3 if hole else 0.0)) / 12
        sig = M * (th / 2) / I
        rows.append(dict(case=f"hook lip: 100 N static (B7) at the bar centre against the up-stand, section {what}, 22 × {th:.1f}", M_Nmm=round(M),
                         sigma_MPa=round(sig, 2), SF=round(S_y / sig, 1), deflection_mm=None, note="the Ø3 pin is not counted (it stiffens the lip)"))
    sig = 6 * (0.2 * Fh * h["stand_h"] / 2) / (b * h["stand_t"] ** 2)
    rows.append(dict(case=f"hook up-stand: 20 % side load (20 N) at mid-height, root section 22 × {h['stand_t']}", M_Nmm=round(0.2 * Fh * h["stand_h"] / 2),
                     sigma_MPa=round(sig, 2), SF=round(S_y / sig, 1), deflection_mm=None))
    e = FINGER["t"] / 2 + (xl - hg["back_x"])
    sig = 6 * Fh * e / (b * t ** 2) + Fh / (b * t)
    rows.append(dict(case=f"fixed finger root (rack1) under the 100 N hook load: bending at e = {e:.1f} mm + axial", M_Nmm=round(Fh * e), sigma_MPa=round(sig, 2),
                     SF=round(S_y / sig, 1), deflection_mm=None, note="load path hook → finger → end block → plate → spindle; the rack, rods and carriage carry none of it"))
    # bracket action: the lip's moment about the plate's bottom bearing on the finger back (z −158, where the chamfer starts)
    # is carried by the two M3s in tension, linearly with their distance from it
    zc = Z_TIP + FINGER["chamfer"]
    d = [z - zc for z in HOOK_SCREW_Z]
    Mb = Fh * (xl - hg["back_x"])
    T = max(Mb * di / sum(x * x for x in d) for di in d)
    rows.append(dict(case="hook screws in tension (the lip's moment about the plate's bearing at z −158)", M_Nmm=round(Mb), sigma_MPa=round(T / 5.03, 1),
                     SF=round(0.6 * 640 * 5.03 / T, 0), deflection_mm=None, note=f"top screw {T:.0f} N against ≈ 700 N insert pull-out (ESTIMATE)"))
    tau = Fh / 2 / (math.pi * 2.5 ** 2 / 4 * 0.85)
    rows += plate_calcs(E, S_y)
    rows.append(dict(case="hook screws 2 × M3 in shear (100 N), and the heat-set inserts", M_Nmm=None, sigma_MPa=round(tau, 1), SF=round(0.6 * 640 / tau, 0),
                     deflection_mm=None, note="8.8 steel τ_allow ≈ 0.6 × 640; the inserts see 50 N each (pull-out ≈ 700 N, ESTIMATE)"))
    return rows


def lip_capture(V=67.0, side=0.2, mus=(0.15, 0.3), lip="new"):
    """Is the basket bar captured on the hook lip under a side load? MuJoCo, one hand's share: the 12 × 30 mm bar (or a
    fully round Ø12 bar, the worst corner) carrying V newtons, free to translate (x, y, z; the basket keeps it level) on
    the lip, a side load `side`·V ramped in over 0.5 s and held 1 s outward (+x, toward the lip's end), inward (−x) and
    along the bar (y; the bar is continuous there: a slide is not a release, it ends at the hand slot's end). Also
    outward with the hand tilted 5° (the seat sloping down toward the lip end). Captured = at the end the bar is at rest
    (< 1 mm/s), not lifted (Δz ≤ 0.5 mm) and within 5 mm in x of where it sat (it stopped on the plate or the up-stand,
    or friction held it). lip = "new" (W29a) or "old" (W25b: 9 mm proud from the finger back, no up-stand). Returns rows."""
    import mujoco
    import numpy as np
    mm = 1e-3
    hg = hook_geom()
    pf = hg["plate_face_x"]
    if lip == "new":
        zs, xe, xs = hg["seat_z"], hg["end_x"], hg["seat_x"][1]
        boxes = [(pf - 4.0, xs, zs - 6.0, zs), (xs, xe, zs - 6.0, hg["stand_top_z"])]
    else:
        zs = Z_TIP + HOOK_OLD["above_tip"] + HOOK_OLD["h"]
        boxes = [(pf - 4.0, R1["F"] + FINGER["t"] + HOOK_OLD["proud"], zs - 8.0, zs)]
    boxes.append((pf - 4.0, pf, zs, zs + 40.0))                             # the hook plate face (the bar's inner face rests on it)
    m = V / 9.81
    rows = []
    for shape in ("box", "round"):
        for mu in mus:
            for case, f, tilt in (("outward", (1, 0), 0.0), ("inward", (-1, 0), 0.0), ("along the bar", (0, 1), 0.0), ("outward, hand tilted 5°", (1, 0), 5.0)):
                g = "".join(f'<geom type="box" pos="{(a + b) / 2 * mm} 0 {(c + d) / 2 * mm}" size="{(b - a) / 2 * mm} {FINGER["w"] / 2 * mm} {(d - c) / 2 * mm}"/>' for a, b, c, d in boxes)
                x0 = pf + BAR_T / 2 + 0.05
                if shape == "box":
                    bar = f'<geom type="box" size="{BAR_T / 2 * mm} 0.15 {BAR_H / 2 * mm}" mass="{m}"/>'
                    z0 = zs + BAR_H / 2 + 0.05
                else:
                    bar = f'<geom type="capsule" fromto="0 -0.15 0 0 0.15 0" size="{BAR_T / 2 * mm}" mass="{m}"/>'
                    z0 = zs + BAR_T / 2 + 0.05
                gx, gz = 9.81 * math.sin(math.radians(tilt)), -9.81 * math.cos(math.radians(tilt))
                xml = (f'<mujoco><option timestep="0.0005" gravity="{gx} 0 {gz}" cone="elliptic" impratio="10"/>'
                       f'<default><geom friction="{mu} 0.005 0.0001" condim="4" solref="0.002 1" solimp="0.95 0.99 0.001"/></default>'
                       f'<worldbody>{g}<body name="bar" pos="{x0 * mm} 0 {z0 * mm}"><joint type="slide" axis="1 0 0" damping="20"/>'
                       f'<joint type="slide" axis="0 1 0" damping="20"/><joint type="slide" axis="0 0 1" damping="20"/>{bar}</body></worldbody></mujoco>')
                M = mujoco.MjModel.from_xml_string(xml)
                D = mujoco.MjData(M)
                for _ in range(400):
                    mujoco.mj_step(M, D)
                p0 = D.qpos.copy()
                n = int(1.5 / M.opt.timestep)
                for k in range(n):
                    fr = min(1.0, k * M.opt.timestep / 0.5) * side * V
                    D.xfrc_applied[1, :3] = (f[0] * fr, f[1] * fr, 0.0)
                    mujoco.mj_step(M, D)
                d = (D.qpos - p0) / mm
                rest = bool(np.abs(D.qvel).max() < 1e-3)
                ok = bool((rest or f[1] != 0) and d[2] <= 0.5 and abs(d[0]) < 5.0)          # along the bar: a slide stays on the seat
                rows.append(dict(lip=lip, bar=shape, mu=mu, load=case, side_N=round(side * V, 1), dx_mm=round(float(d[0]), 2), dy_mm=round(float(d[1]), 2),
                                 dz_mm=round(float(d[2]), 2), captured=bool(ok), slides=not rest))
    return rows


def _section(rects):
    """[(b, h, z_centre)] rectangles → (area, centroid z, I about the centroid) (mm)."""
    A = sum(b * h for b, h, z in rects)
    zc = sum(b * h * z for b, h, z in rects) / A
    I = sum(b * h ** 3 / 12 + b * h * (z - zc) ** 2 for b, h, z in rects)
    c = max(max(abs(z + h / 2 - zc), abs(z - h / 2 - zc)) for b, h, z in rects)
    return A, zc, I, c


def plate_calcs(E, S_y):
    """rack1's 4 mm plate after the R2 mass cut (hand calcs, beam sections across X)."""
    g = r1_geom()
    zb, zp = g["zb"], g["zp"]
    zt = zb - g["plate_thin"]
    rows = []
    # (1) the hook's 100 N into the end block, carried to the spindle hub: section at x 16 (6 mm, end-block width 39) + the 4 mm flanks
    w6 = (g["y_pin"][0] - 2.0) - g["c_y"][0]
    A, zc, I, c = _section([(w6, zb - zp, (zb + zp) / 2), (g["y_plate"][1] - g["y_plate"][0] - w6, zb - zt, (zb + zt) / 2)])
    xl = hook_geom()["seat_x"][1] - BAR_T / 2                       # the bar's centre against the up-stand (worst lever)
    M = 100.0 * (xl - 16.0)
    sig = M * c / I
    rows.append(dict(case=f"rack1 plate at the hub edge (x 16) under the 100 N hook load (lever to the bar centre {xl - 16.0:.1f} mm)", M_Nmm=round(M), sigma_MPa=round(sig, 1),
                     SF=round(S_y / sig, 1), deflection_mm=None, note="6 mm from the hub to the end block, 4 mm flanks"))
    # (2) the moving side's share of a 1 kg payload × 2 (10 N) at the −X end wall (carriage fully open), section at x −18: 4 mm
    # plate + the rack's 4 mm web and tooth band (bolted, 3 × M3); the two CF rods carry it too (not counted)
    root = g["z_pitch"] + DED
    A, zc, I, c = _section([(g["y_plate"][1] - g["y_plate"][0], zb - zt, (zb + zt) / 2), (4.0, zt - root, (zt + root) / 2), (FACE_B, ADD + DED, root - (ADD + DED) / 2)])
    M = 10.0 * (-18.0 - g["x0"])
    sig = M * c / I
    rows.append(dict(case="rack1 plate + rack at x −18 under 10 N at the −X end wall (half a 1 kg payload ×2, jaw fully open)", M_Nmm=round(M), sigma_MPa=round(sig, 1),
                     SF=round(S_y / sig, 1), deflection_mm=round(10.0 * (-18.0 - g["x0"]) ** 3 / (3 * E * I), 2), note="the CF rods carry part of it (not counted)"))
    return rows


def envelope(variant):
    """Hand-length truth: l_hand, the clear finger depth below everything above the grasp zone, the hand's X length
    open / closed, Y width, and the swept radius about the wrist-roll axis."""
    out = {}
    for o in (STROKE, 0.0):
        P = parts(variant, o)
        bbs = [p.bounding_box() for n, p, _ in P]
        out[o] = (min(b.min.X for b in bbs), max(b.max.X for b in bbs), min(b.min.Y for b in bbs), max(b.max.Y for b in bbs))
    g = geom(variant)
    roof = (g["z_rod"] - ROD_D / 2) if variant == "rack1" else g["bridge"][0]
    x0 = min(out[STROKE][0], out[0.0][0])
    x1 = max(out[STROKE][1], out[0.0][1])
    y0 = min(out[STROKE][2], out[0.0][2])
    y1 = max(out[STROKE][3], out[0.0][3])
    r = max(math.hypot(x, y) for x in (x0, x1) for y in (y0, y1))
    return dict(l_hand_mm=round(-(Z_TIP + GRASP_ABOVE_TIP), 1), tip_z=Z_TIP, grasp_roof_z=round(roof, 2), clear_depth_mm=round(roof - Z_TIP, 1),
                x_open=[round(v, 1) for v in out[STROKE][:2]], x_closed=[round(v, 1) for v in out[0.0][:2]], y=[round(y0, 1), round(y1, 1)],
                length_mm=round(x1 - x0, 1), roll_swept_r_mm=round(r, 1))


def pivot_envelope():
    from . import hand
    P = hand._gripper_parts_pivot(45.4)
    bbs = [p.bounding_box() for n, p, _ in P]
    return dict(l_hand_mm=156.0, tip_z=-168.0, grasp_roof_z=-137.8, clear_depth_mm=30.2, length_mm=round(max(b.max.X for b in bbs) - min(b.min.X for b in bbs), 1),
                y=[round(min(b.min.Y for b in bbs), 1), round(max(b.max.Y for b in bbs), 1)])


def _closest(a, b):
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    d = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    d.Perform()
    p1, p2 = d.PointOnShape1(1), d.PointOnShape2(1)
    return d.Value(), (p1.X(), p1.Y(), p1.Z()), (p2.X(), p2.Y(), p2.Z())


def _shielded(p1, p2, others):
    """True if the straight segment between two closest points passes through a third part (the gap cannot close on
    a finger: another solid sits in it, e.g. the moving finger between the servo and the fixed pad)."""
    import numpy as np
    from build123d import Plane
    a, b = np.array(p1), np.array(p2)
    L = float(np.linalg.norm(b - a))
    if L < 1.0:
        return False
    u = (b - a) / L
    rod = Plane(origin=tuple(a + 0.3 * u), z_dir=tuple(u)).location * Cylinder(0.6, L - 0.6, align=MIN)
    rb = rod.bounding_box()
    for q in others:
        qb = q.bounding_box()
        if rb.min.X > qb.max.X or qb.min.X > rb.max.X or rb.min.Y > qb.max.Y or qb.min.Y > rb.max.Y or rb.min.Z > qb.max.Z or qb.min.Z > rb.max.Z:
            continue
        try:
            if (rod & q).volume > 0.05:
                return True
        except Exception:
            pass
    return False


GUARDED = ("grip_pinion", "grip_rack")       # inside the pinion channel: guard + lip + rack, openings <= 1.4 mm (ISO 13857 <= 8)


def pinch_rows(variant, steps=(STROKE, 80, 50, 25, 10, 3, 0.0)):
    """R17 rule (rnd/pinch.py: a gap that closes from > 8 into < 25 mm fails; one held constant is a shear point, listed),
    applied to the jaw's own stroke, which rnd.pinch does not sweep (the gripper is not a pose key and its SKIP_GAP
    exempts the fingers). Each moving part against each static part, at every step: the distance, its closest points,
    and whether a third part sits in the gap (shielded). The jaw itself (finger faces, pads, root blocks; closing at
    <= 15 N, hand_study.md section 5) is exempt as in rnd.pinch; parts in the guarded pinion channel are listed as guarded."""
    mv = MOVING[variant]
    track = {}
    for o in steps:
        P = parts(variant, o)
        allp = [(n, p) for n, p, _ in P]
        mov = [(n, p) for n, p in allp if n in mv]
        sta = [(n, p) for n, p in allp if n not in mv]
        for nm, pm in mov:
            for ns, ps in sta:
                if _is_jaw_pair(nm, ns) or _is_running(nm, ns):
                    continue
                try:
                    d, c1, c2 = _closest(pm, ps)
                except Exception:
                    continue
                track.setdefault((nm, ns), []).append((round(d, 1), c1, c2, o))
    rows = []
    for (a, b), ds in track.items():
        lo, hi = min(x[0] for x in ds), max(x[0] for x in ds)
        if hi <= 8 or lo >= 25:
            verdict = "ok (always <= 8 or >= 25)"
        elif a in GUARDED or b in GUARDED or a.startswith("grip_rack") or b.startswith("grip_rack"):
            verdict = "guarded (pinion channel)"
        else:
            d, c1, c2, o = min(ds, key=lambda x: x[0])
            P = dict((n, p) for n, p, _ in parts(variant, o))
            others = [p for n, p in P.items() if n not in (a, b)]
            vx = abs(c2[0] - c1[0]) / max(d, 1e-6)
            if hi - lo < 1.0:
                verdict = "shear (constant gap)"
            elif _shielded(c1, c2, others):
                verdict = "shielded (a part sits in the gap)"
            elif vx < 0.5:
                verdict = "shear (gap across the motion)"
            else:
                verdict = "FAIL: closes 8->25"
        rows.append(dict(moving=a, static=b, gaps=[x[0] for x in ds], verdict=verdict))
    return rows


def tool_access(variant):
    """R14 (c) probe (rnd/assembly_seq.py _driver: 12 x 50 straight, then 15/25 deg ball-end) on the hand assembly with the
    fastener's removed parts taken off, at the jaw opening the fastener is serviced at."""
    from .. import assembly_seq as aseq
    from build123d import Location
    from . import hand
    keep = ("palm", "wr_sleeve", "wr_cassette_hub", "wp_cassette_face", "wr_dog", "wr_spindle", "wr_cap", "wr_brg_U", "wr_brg_L")
    H = [(n, p) for n, p, _ in [("palm", hand.palm(), ""), ("wr_sleeve", hand.wrist_roll_sleeve(), ""), ("wr_cassette_hub", hand.wr_cassette_hub(), ""),
                                ("wp_cassette_face", hand.wp_cassette_face(), "")] + hand.wrist_roll_parts() if n in keep]
    cache = {}
    rows = []
    T = Location()
    for f in fasteners(variant):
        o = f.get("at", STROKE)
        if o not in cache:
            cache[o] = [(f"hand_{n}", p, p.bounding_box()) for n, p in H + [(n, p) for n, p, _ in parts(variant, o)]]
        Q = [q for q in cache[o] if not any(k in q[0] for k in f["removed"])]
        ok, how, hit = False, "", []
        for tilt in (0.0, 15.0, 25.0):
            for az in ((0.0,) if tilt == 0 else tuple(range(0, 360, 45))):
                pr = aseq._driver(T, f["head"], f["axis"], 0.0, tilt, az)
                hit = aseq._hits(pr, Q)
                if not hit:
                    ok, how = True, ("straight" if tilt == 0 else f"ball-end {tilt:.0f} deg")
                    break
            if ok:
                break
        rows.append(dict(label=f["label"], ok=ok, how=how, blocked_by=hit if not ok else [], removed=f["removed"], at=o))
    return rows


def printability(variant):
    """≤ 256 mm on every axis (P2S), with the print orientation for the parts that carry the thin tips / teeth."""
    orient = {"grip_base": "on its −Y face: the fixed finger's 2 mm tip, chamfer and V-groove and the guard lie in the layer plane",
              "jaw_moving": "on its −Y face: the moving finger's tip in-layer; rod bores horizontal (teardrop)",
              "jaw_b": "on its −Y face (tip in-layer)", "grip_rack": "on its side (tooth profile in-layer)",
              "grip_rack_a": "on its side", "grip_rack_b": "on its side", "grip_pinion": "flat, axis vertical (tooth profile in-layer)",
              "finger_hook": "on its side (lip and pin bore in-layer), PETG-CF", "grip_servo_sleeve": "flat, open face up",
              "grip_shroud": "on its +Y wall (lip and end walls up)"}
    rows = []
    for n, p, _ in parts(variant):
        if n not in orient:
            continue
        bb = p.bounding_box()
        dims = sorted([bb.max.X - bb.min.X, bb.max.Y - bb.min.Y, bb.max.Z - bb.min.Z], reverse=True)
        o = orient[n] if not (variant == "rack2" and n == "grip_base") else "flat on its top face (plate, end walls, camera ear; no finger)"
        rows.append(dict(part=n, dims=[round(x, 1) for x in dims], fits=dims[0] <= 256.0, orientation=o))
    return rows


def run(quick=False):
    import json
    from pathlib import Path
    docs = Path(__file__).resolve().parents[2] / "docs" / "rnd"
    res = {}
    for v in VARIANTS:
        r = dict(envelope=envelope(v), mesh=mesh(v), masses=masses(v), printability=printability(v))
        r["mass_kg"] = round(sum(r["masses"].values()), 4)
        r["sweep"] = sweep(v, [STROKE, 55, 20, 5, 0.0] if quick else None)
        r["pinch"] = pinch_rows(v, (STROKE, 50, 10, 0.0) if quick else (STROKE, 80, 50, 25, 10, 3, 0.0))
        r["tools"] = tool_access(v) if not quick else []
        r["fasteners"] = fasteners(v)
        r["harness"] = HARNESS_FEATURES[v]
        r["camera"] = camera_view(v)
        r["camera_seat"] = camera_seat(v)
        res[v] = r
    res["pivot"] = dict(envelope=pivot_envelope(), masses=pivot_gripper_mass())
    res["pivot"]["mass_kg"] = round(sum(res["pivot"]["masses"].values()), 4)
    res["calcs"] = hand_calcs()
    res["hook"] = dict(geom=hook_geom(), params={k: v for k, v in HOOK.items()}, old=HOOK_OLD, capture=lip_capture(lip="new") + lip_capture(lip="old"))
    (docs / "gripper_rack.json").write_text(json.dumps(res, indent=1, default=str))
    write_report(res)
    return res


def write_report(res=None):
    """docs/rnd/gripper_rack.md from gripper_rack.json (or res), hand_sim_cad.json, hand_sim.json and gripper_rack_dep.json."""
    import json
    from pathlib import Path
    docs = Path(__file__).resolve().parents[2] / "docs" / "rnd"
    rd = lambda n: json.loads((docs / n).read_text()) if (docs / n).exists() else None
    res = res or rd("gripper_rack.json")
    (docs / "gripper_rack.md").write_text(report(res, rd("hand_sim_cad.json"), rd("hand_sim.json"), rd("gripper_rack_dep.json")))



# ------------------------------------------------------------------------------------------------ report
SIM_OBJ = ["towel_edge", "sock", "fork_arched", "fork_flat", "plate_rack", "mug_rim", "shoe_heel", "remote", "bottle_neck", "glass_rack",
           "mug_body", "drawer", "vacuum", "vacuum_collar"]
BOM = [  # (item, need it closes, qty, $ each ESTIMATE, alternatives considered, when)
    ("Ø6 pultruded carbon-fibre rod, 2 × 182 mm (rack1) / 2 × 159 mm (rack2), cut from 2 × 200 mm", "carriage guide: the only way to keep a 30 N grip parallel over 110 mm "
     "(hand_study §5 (a′); a printed slide on printed rails binds and wears, Fable #2), and CF not steel because steel rods fail R2's whole-workspace gate "
     "(1.459× vs 1.5× even with the printed lightening, §1b: a failed gate is the demonstrated need)", 2, 2.00,
     "Ø6 h6 steel rod (≈ $1.50 each, +64 g: fails R2; `PIP_ROD=steel` models it); Ø6 × 1 stainless tube (+28 g vs CF, ≈ $5); a MGN7 rail ≈ $8–12 (Fable #2 fallback, only if B8 shows binding)", "after bench (B1–B3 + the $3 (c) print, B4–B5)"),
    ("Silicone or EPDM sheet 30–40 Shore A, 1.5 mm, 100 × 100 (pads, 2 per gripper)", "the 2 mm tips need a compliant pad for glass, mugs and cloth (hand_study §5, Fable #1: grip tape rejected)",
     1, 4.00, "TPU 85A printed pads ($0, B6 coupon decides: μ ≥ 0.4 on wet glass); the B6 coupon sheet is the same purchase", "after bench (B6)"),
    ("Screws: DIN 7984 M3 × 8 ×4, ISO 4762 M3 × 8/10 ×9, M2.5 × 8 ×2, ISO 4026 M2.5 × 4 ×2, M2 × 8 ×2, M3 heat-set inserts ×8, Ø3 × 22 dowel ×1",
     "fasteners of the drawn gripper (gripper_rack.fasteners)", 1, 3.00, "already in the M1 kit's M3 / M2.5 assortments for most lines (then $0)", "after bench"),
    ("Bronze or igus sleeve bushings Ø6 × Ø8 × 8 (×4)", "only if the printed bores on the steel rods bind or wear (friction takes 20–30 % of the grip, hand_study §5)",
     4, 0.60, "printed Ø6.6 bores reamed to fit ($0, the default)", "deferred: only if B8 shows binding"),
    ("USB UVC OV9281 camera board (replaces the CSI module + the wrist CSI bridge, D12)", "the camera has to ride the wrist roll to see into the jaw (palm view blocked by the "
     "gripper plate, camera rows); a 16 mm CSI FFC cannot wind in the roll cassette, a 4-core USB lead can", 1, 0.0,
     "palm camera (W24c, $0, view blocked); CSI FFC through a ±120° FFC loop round the skirt (not drawn: Ø74 loop, harness.md)", "electrical owner's call: ESTIMATE net ≈ $0–15 per hand (board ≈ $45–60 vs module + bridge ≈ $40–50)"),
]


def _rate(sim, g, o):
    try:
        v = sim["summary"][g][o]
        return v["rate"], v.get("n")
    except (KeyError, TypeError):
        return None, None


def _mass_options():
    """docs/rnd/gripper_rack_mass.json rows (W25b R2 mass options), or []."""
    import json as _j
    import pathlib as _pl
    f = _pl.Path(__file__).resolve().parents[2] / "docs" / "rnd" / "gripper_rack_mass.json"
    try:
        return _j.loads(f.read_text())["rows"]
    except (OSError, ValueError, KeyError):
        return []


def report(res, sim_cad=None, sim_study=None, dep=None):
    L = []
    w = L.append
    r1, r2, pv = res["rack1"], res["rack2"], res["pivot"]
    e1, e2, ep = r1["envelope"], r2["envelope"], pv["envelope"]
    w("# Parallel gripper as drawn: (a′) rack1 and (a) rack2 (W25b; generated by `python -m rnd.parts.gripper_rack`)")
    w("")
    w("RND_PLAN §4 item 11: the lead's decision was to draw (a′) (hand_study.md §5) as the default behind `PIP_GRIPPER` "
      "(`rack1` default, `rack2` = the symmetric (a), `pivot` = today's jaw for comparison). CAD: rnd/parts/gripper_rack.py; hand.py "
      "dispatches on the switch; params.GRIPPERS carries l_hand and the mass delta. Numbers without a source are ESTIMATEs.")
    w("")
    w("## Summary")
    w("")
    w(f"- **Loop 16's ‘+40 mm of hand’ is not true for these layouts.** Both rack variants keep the fingertips at today's z −168, "
      f"so l_hand stays **{e1['l_hand_mm'] / 1000:.3f} m** (grasp point = pad centre, 12 mm above the tip). rack1 also gives more clear "
      f"finger depth than today ({e1['clear_depth_mm']:.0f} mm under the rods vs {ep['clear_depth_mm']:.0f} mm under today's servo sleeve); "
      f"rack2 gives {e2['clear_depth_mm']:.0f} mm (its servo sits over the grasp zone, as in loop 16's picture: for today's depth it would "
      f"need tips ≈ 4 mm lower, for 40 mm ≈ 14 mm lower).")
    _mo = _mass_options()
    _ad = next((o for o in _mo if "adopted" in o["option"]), None)
    w(f"- **The real costs are mass and width.** Gripper below the roll, FROM CAD after the R2 mass cut (4 mm plate with a 6 mm hub "
      f"band, pocketed carriage, webbed rack and pinion, Ø6 CF rods): rack1 {r1['mass_kg'] * 1000:.0f} g, rack2 {r2['mass_kg'] * 1000:.0f} g, "
      f"against {pv['mass_kg'] * 1000:.0f} g for today's pivot on the same roll-up (**+{(r1['mass_kg'] - pv['mass_kg']) * 1000:.0f} g / "
      f"+{(r2['mass_kg'] - pv['mass_kg']) * 1000:.0f} g**; the study guessed +25 / +35 g; with steel rods and no lightening it was +144 g). "
      f"Length along the jaw: rack1 {e1['length_mm']:.0f} mm, rack2 {e2['length_mm']:.0f} mm, today {ep['length_mm']:.0f} mm. "
      + (f"**R2's whole-workspace rated margin** (rnd.spring, 1.54× today, gate 1.5×, ≤ +57 g at the hand) is **{_ad['r2']:.3f}× with rack1** "
         f"(rack2 1.494×, fails narrowly: comparison variant only); §1b lists each option tried." if _ad else ""))
    w("- **(a′) with one rack cannot keep its servo fixed.** A fixed pinion and one straight rack of stroke S sweep 2·S + mesh "
      "(≈ 226 mm for 110 mm): the hand would be ≈ 230 mm long or the rack would stick out. rack1 therefore carries the STS3215 on the "
      "finger carriage, its pinion rolling on a fixed rack. And a single-turn single rack needs Ø ≥ 35: the lead's Ø18 pinion gives "
      "56.5 mm per turn, so 110 mm is single-turn only with two racks (rack2). rack1 uses a **36T module-1 pinion (Ø36, 350° for 110 mm)**, "
      "the same 55.6 N per N·m as rack2's Ø18 on two racks.")
    if dep:
        w(f"- **Wrist and arm checks with the real numbers** (dependent analyses below): {dep.get('summary', '')}")
    w("- **CAD checks pass on rack1, and on rack2 but for its open stops** (details below): the jaw closes to 0 gap with the tips touching first (0.5° toe-in, "
      f"root gap {r1['sweep'][-1]['root_gap']} mm), no clash and no nip against the servo or the body over the stroke, "
      "tooth stress at the 1 N·m firmware cap 18–23 MPa (PETG-CF in-layer, ESTIMATE ≈ 45 MPa), the 2 mm tips and the hook lip "
      "far inside their strength, every fastener reachable (R14 (c) probe), every print ≤ 256 mm, 0 failing pinch rows on rack1 (rack2: its two open stops are unguarded crush points, not drawn shrouded).")
    w("- **The wrist camera has to ride the roll.** From the palm (W24c's proposal) the 190 mm gripper plate hides the jaw from every "
      "point tried, so the camera sits on the static side of the gripper as hand_study §5 asked, and its lead becomes a 4-core USB "
      "lead through a 10 mm roll cassette (BOM line, the electrical owner's call).")
    w("")
    w("## 1. Layouts and the hand-length truth")
    w("")
    w("| | today (pivot) | rack1 (a′, default) | rack2 (a) |")
    w("|---|---|---|---|")
    w(f"| l_hand (wrist-pitch axis → pad centre) | {ep['l_hand_mm']:.0f} mm | {e1['l_hand_mm']:.0f} mm | {e2['l_hand_mm']:.0f} mm |")
    w(f"| fingertip z (hand frame) | {ep['tip_z']:.0f} | {e1['tip_z']:.0f} | {e2['tip_z']:.0f} |")
    w(f"| lowest part above the grasp zone | servo sleeve z {ep['grasp_roof_z']:.1f} | rods z {e1['grasp_roof_z']:.1f} | finger bridges z {e2['grasp_roof_z']:.1f} |")
    w(f"| clear finger depth | {ep['clear_depth_mm']:.0f} mm | **{e1['clear_depth_mm']:.0f} mm** | {e2['clear_depth_mm']:.0f} mm |")
    w(f"| length along the jaw axis | {ep['length_mm']:.0f} mm | {e1['length_mm']:.0f} mm (x {e1['x_open'][0]:.0f} … {e1['x_open'][1]:.0f}) | {e2['length_mm']:.0f} mm (x {e2['x_open'][0]:.0f} … {e2['x_open'][1]:.0f}) |")
    w(f"| width across the jaw (y) | {ep['y'][1] - ep['y'][0]:.0f} mm | {e1['y'][1] - e1['y'][0]:.0f} mm; camera cheeks to y −66 | {e2['y'][1] - e2['y'][0]:.0f} mm + camera |")
    w(f"| swept radius about the wrist-roll axis | 61 mm | {e1['roll_swept_r_mm']:.0f} mm | {e2['roll_swept_r_mm']:.0f} mm |")
    w(f"| gripper mass below the roll (same roll-up) | {pv['mass_kg'] * 1000:.0f} g | {r1['mass_kg'] * 1000:.0f} g | {r2['mass_kg'] * 1000:.0f} g |")
    w(f"| pinion | horn | 36T m1 Ø36 on the moving servo, fixed rack | 18T m1 Ø18 on the fixed servo, two racks |")
    w(f"| turns for 110 mm | – | {r1['mesh']['turns']} ({r1['mesh']['deg']}°) | {r2['mesh']['turns']} ({r2['mesh']['deg']}°) |")
    w(f"| hold torque for 30 N | – | {r1['mesh']['tau_hold_Nm']} N·m | {r2['mesh']['tau_hold_Nm']} N·m |")
    w(f"| flexing leads | none (jaw on the horn) | the servo lead (rolling loop, ±55 mm) | the tactile pad lead (pad on a moving finger) |")
    w("")
    w("Where loop 16's 40 mm came from: a parallel jaw whose servo and racks sit *over* the grasp zone (Robonine, rack2 here) needs the "
      "fingers to hang below them. rack2 shows the real figure: with today's tips its free finger depth is "
      f"{e2['clear_depth_mm']:.0f} mm (today {ep['clear_depth_mm']:.0f}); +14 mm of l_hand would give 40 mm. rack1 moves the servo out of the grasp zone "
      "onto the outboard side of the moving finger, so nothing is over the jaw but the two rods. A shorter rack1 is possible: at today's "
      f"30 mm depth its tips could rise ≈ 18 mm (l_hand ≈ 0.138), not taken here (W23b's floor and table reach would need a re-run).")
    w("")
    w("Masses (kg, FROM CAD volumes; printed PETG-CF at 70 % effective density as hand.masses):")
    w("")
    w("| Item | rack1 | rack2 |")
    w("|---|---|---|")
    for k in r1["masses"]:
        w(f"| {k} | {r1['masses'][k]:.3f} | {r2['masses'].get(k, 0.0):.3f} |")
    w(f"| **total** | **{r1['mass_kg']:.3f}** | **{r2['mass_kg']:.3f}** |")
    w(f"| today's pivot, same roll-up ({', '.join(pv['masses'])}) | {pv['mass_kg']:.3f} | |")
    w("")
    w(f"params.GRIPPERS: gripper_dm = the difference (+{(r1['mass_kg'] - pv['mass_kg']):.3f} / +{(r2['mass_kg'] - pv['mass_kg']):.3f} kg) on top of "
      "gripper_mech_mass; the camera module stays in wrist_cam_mass. Basket and tip ran on the lightened rack1; dexterity and stow on rack1 v1 "
      "(same jaw geometry and l_hand; their outputs do not depend on the mass). The hand's own weight puts 0.11 N·m on the roll servo with "
      "the jaw plane horizontal (rack1 fully open; 0.04 today), dependent analyses below.")
    _mo = _mass_options()
    if _mo:
        w("")
        w("### 1b. R2 mass options (W25b follow-up: R2's whole-workspace rated margin back to ≥ 1.5×, cheapest first)")
        w("")
        w("FROM CAD masses (rack1) and `rnd.spring.score` with gripper_mech_mass at each option's delta (docs/rnd/gripper_rack_mass.json). "
          "(b) is the 100 mm opening (rack and plate 10 mm shorter); it was not needed once (a) + (c) passed, so the 110 mm opening and "
          "its sim matrix stand.")
        w("")
        w("| Option | Gripper mass | Δ vs pivot | Length along the jaw | R2 margin (≥ 1.5×) |")
        w("|---|---|---|---|---|")
        for o in _mo:
            ok = "✅" if o["r2"] >= 1.5 else "❌"
            w(f"| {o['option']} | {o['mass_g']} g | +{o['dm_g']} g | {o['length_mm']:.1f} mm | {o['r2']:.3f}× {ok} |")
        w("")
        _sf = lambda k: min((c["SF"] for c in res["calcs"] if c["case"].startswith(k)), default=float("nan"))
        w(f"Strength after the cut and the W29a lip (§3): fingers SF {_sf('rack1 finger'):.0f}, tips at 30 N SF {_sf('2 mm tip'):.0f}, hook lip at 100 N "
          f"SF {_sf('hook lip'):.0f}, the 4 mm plate at the hub edge under the 100 N hook SF {_sf('rack1 plate at the hub'):.1f}, plate + rack at x −18 SF "
          f"{_sf('rack1 plate + rack'):.0f} (all ≥ 3). Tip-over (A10) worst 32 mm with the lightened rack1 (31 before the cut, 36 today; gate 30).")
    if dep:
        w("")
        w("## 2. Dependent analyses re-run with the real l_hand and mass (`PIP_GRIPPER=<v> python -m <module>`)")
        w("")
        w("| Check | pivot | rack1 | rack2 | Gate |")
        w("|---|---|---|---|---|")
        for row in dep["rows"]:
            w("| " + " | ".join(str(x) for x in row) + " |")
        for n in dep.get("notes", []):
            w(f"- {n}")
    w("")
    w("### Wrist roll on a two-hand pole hold (W25c: ≈ 2 N·m p90 in some of its simulated cells, against the STS3215's 0.98 N·m rated)")
    w("")
    w("Static, per hand, the pole across the jaw (along hand Y): roll = axial × x_g (the grasp centre's offset from the roll axis: rack1 "
      "x_g = 30 − r, the fixed face being 30 mm off the axis; rack2 0, self-centring; today's pivot 21 − r) + across × y_c (the across "
      "force's component along the closing axis, contact up to 11 mm off-centre along the finger width) + the hand's own weight off the "
      "axis. 'Side' = W25c's side posture (across force along the closing axis); 'under' = fingers in the pole's vertical plane "
      "(across force along the hand axis: no roll lever). Forces per hand from pole_adapter.md §5 (ESTIMATE).")
    w("")
    w("| Tool, stroke | pole Ø | pivot side / under (N·m) | **rack1 side / under** | rack2 side / under |")
    w("|---|---|---|---|---|")
    for r in pole_roll():
        f = lambda t: f"{t[0]:.2f} / {t[1]:.2f}"
        w(f"| {r['tool']}, {r['stroke']} | {r['d']:.0f} | {f(r['pivot'])} | **{f(r['rack1'])}** | {f(r['rack2'])} |")
    w("")
    _pr = pole_roll()
    _under = max(r["rack1"][1] for r in _pr)
    _pulls = [r["rack1"][0] for r in _pr if r["stroke"] == "pull" and r["rack1"][0] > 0.98]
    w(f"Reading: in the 'under' posture every case stays ≤ {_under:.2f} N·m on rack1 (≤ 0.98 rated), and so does every push stroke in either "
      f"posture; the side posture with a pull couple reaches up to {max(_pulls) if _pulls else 0:.2f} N·m, over the rating on the mop pulls "
      "(vacuum pull 0.8–1.1, mop pull 1.2–1.5). rack1's own share is "
      "its 10–19 mm lever (the fixed face 30 mm off the roll axis: +0.3–0.6 N·m at 30 N axial) and its own weight off the axis (0.11 N·m); "
      "rack2 has neither. The rule that follows ($0, planner): **pole tools are held across the jaw in the 'under' posture, pull strokes "
      "only 'under' (or push-only), never with the pole along the hand axis** (then a tool's twist, ≈ 1.4 N·m per hand on a mop side "
      "stroke, goes straight into the roll; across the jaw it goes into the wrist pitch, 3 N·m rated). W25c's ≈ 2 N·m p90 cells include "
      "slip and the weld grip's transmitted moments in the side posture; the drawn rack1 in hand_sim's vacuum push (hand across the wand) "
      "measures the roll moment in the sim matrix below.")
    w("")
    w("## 3. CAD checks")
    w("")
    for v, r in (("rack1", r1), ("rack2", r2)):
        w(f"### {v}: jaw sweep over the full stroke (moving parts vs everything else, build123d booleans)")
        w("")
        w("| Opening (mm) | Clashes | Nearest static part outside the jaw (mm) | Tip gap (mm) | Root gap (mm) |")
        w("|---|---|---|---|---|")
        for s in r["sweep"]:
            ms = s["min_static"]
            w(f"| {s['opening']:g} | {'none' if not s['clash'] else s['clash']} | {ms[0]} ({ms[1]} ↔ {ms[2]}) | {s['tip_gap']} | {s['root_gap']} |")
        w("")
    w("Reading: the fingers close to 0 at the tip line and the hard tip edges meet within 0.0 mm in z (both tips are drawn at z −168, "
      "the tolerance budget is the print: ± 0.1–0.2 mm). With 0.5° of toe-in the roots stay 0.4 mm apart, so the tips touch first; "
      "under a 30 N grip each finger bends ≈ 0.2 mm (calcs), which closes most of that. Nothing else touches: the nearest moving ↔ static "
      "pair is ≥ 2 mm (R15 moving target) except rack1's servo body against a rod inside the carriage (1.35 mm, above the 1 mm hard limit: "
      "the carriage's own wall sits between them) and nothing at the open stops (2 mm).")
    w("")
    w("**Mesh and teeth (Lewis, one tooth carrying the tip load; PETG-CF printed with the profile in-layer):**")
    w("")
    w("| | pitch Ø | centre distance (mm, = r) | root clearance | force per N·m | σ pinion at the 1 N·m cap | σ rack | σ at the 30 N hold | at stall 2.94 N·m |")
    w("|---|---|---|---|---|---|---|---|---|")
    for v, r in (("rack1", r1), ("rack2", r2)):
        m = r["mesh"]
        w(f"| {v} ({m['n']}T) | {m['pitch_d']:.0f} | {m['centre_dist']} ({m['expected']}) | {m['clearance']} mm | {m['F_cap_N']} N | {m['sigma_pinion_MPa']} MPa | "
          f"{m['sigma_rack_MPa']} MPa | {m['sigma_hold_MPa']} MPa | {m['F_stall_N']:.0f} N, {m['sigma_stall_MPa']} MPa |")
    w("")
    w("At the ≈ 1 N·m firmware cap (Max_Torque_Limit, hand_study §5) the teeth run at 18–23 MPa, ≈ 2–2.5× under the ESTIMATE 45 MPa in-layer "
      "strength (static); at the 30 N hold 10–12 MPa. Stall (2.94 N·m, a firmware fault) reaches 54–66 MPa: above the static strength, so the "
      "torque cap is a safety-relevant setting (B3 confirms the register). Fatigue of printed teeth is not modelled: the gears are cheap "
      "prints (spares), and B8 cycles them.")
    w("")
    w("**Hand calcs (tips at 30 N, hook lip at 100 N static; E 4 GPa, σ 45 MPa in-layer, ESTIMATE):**")
    w("")
    w("| Case | M (N·mm) | σ (MPa) | SF | Deflection (mm) | Note |")
    w("|---|---|---|---|---|---|")
    for c in res["calcs"]:
        w(f"| {c['case']} | {c['M_Nmm'] if c['M_Nmm'] is not None else '–'} | {c['sigma_MPa']} | {c['SF']} | {c['deflection_mm'] if c['deflection_mm'] is not None else '–'} | {c.get('note', '')} |")
    w("")
    w("A full FEA is not needed at these margins (cost rule 6: the gate passes). B7 (100 N for 60 s, 200 cycles at 67 N) is the bench proof.")
    w("")
    for v, r in (("rack1", r1), ("rack2", r2)):
        bad = [p for p in r["pinch"] if p["verdict"].startswith("FAIL")]
        lis = [p for p in r["pinch"] if not p["verdict"].startswith("ok")]
        w(f"### {v}: pinch rows over the jaw's own stroke (R17 rule of rnd/pinch.py; rnd.pinch itself does not sweep the jaw)")
        w("")
        w(f"{len(r['pinch'])} moving ↔ static pairs; **{len(bad)} fail**; listed (not ok-by-distance):")
        w("")
        w("| Moving | Static | Gap over the stroke (mm) | Verdict |")
        w("|---|---|---|---|")
        for p in lis:
            w(f"| {p['moving']} | {p['static']} | {min(p['gaps'])} … {max(p['gaps'])} | {p['verdict']} |")
        w("")
    w("**Open-end stops** (checked separately: the pair-minimum method above can hide them behind a constant small gap elsewhere on "
      "the same pair):")
    w("")
    w("| Variant | Carriage end ↔ end wall at full open | Enclosure | R17 |")
    w("|---|---|---|---|")
    for row in open_stops():
        w("| " + " | ".join(row) + " |")
    w("")
    w("The jaw itself (finger faces, pads, rack1's full-width root block against the end block) is exempt as in rnd.pinch and is "
      "handled by the force rule: close at ≤ 15 N and ≤ 50 mm/s over the last 25 mm until an object is confirmed (hand_study §5).")
    w("")
    for v, r in (("rack1", r1), ("rack2", r2)):
        ok = sum(t["ok"] for t in r["tools"])
        w(f"### {v}: fasteners and tool access (R14 (c) probe: Ø12 × 50 straight, else 15/25° ball-end; parts taken off first as listed)")
        w("")
        w(f"**{ok}/{len(r['tools'])} reachable.**")
        w("")
        w("| Fastener | Kind | Head (hand frame, mm) | Driver axis | Reached | Taken off first |")
        w("|---|---|---|---|---|---|")
        for f, t in zip(r["fasteners"], r["tools"]):
            rem = ", ".join(f["removed"]) or "–"
            w(f"| {f['label']} | {f['kind']} M{f['d']:g} × {f['L']:g} | {tuple(f['head'])} | {tuple(f['axis'])} | {'✅ ' + t['how'] if t['ok'] else '❌ ' + ', '.join(t['blocked_by'])} | {rem} |")
        w("")
    w("Format: `gripper_rack.fasteners()` / `hand.gripper_fasteners()` give label, kind, d, L, head point, axis, src and the service order "
      "in the hand frame, as rnd/video/web_export_cad.py's entries; that exporter (another track) needs one loop over them with its `hand` "
      "frame to put them in fasteners.json.")
    w("")
    w("### Printability (P2S, ≤ 256 mm) and orientation")
    w("")
    w("| Part | Size (mm) | Fits | Print orientation |")
    w("|---|---|---|---|")
    for v, r in (("rack1", r1), ("rack2", r2)):
        for p in r["printability"]:
            w(f"| {v} {p['part']} | {' × '.join(f'{d:g}' for d in p['dims'])} | {'✅' if p['fits'] else '❌'} | {p['orientation']} |")
    w("")
    w("The thin tips: every finger is printed on its side (Y face on the bed), so the 2 mm tip, its chamfer and the V-groove are a "
      "profile in the layer plane, and the 30 N grip bends the tip in-layer (no layer peel); 0.2 mm layers, ≥ 4 perimeters through the tip.")
    w("")
    hk = res.get("hook")
    if hk:
        hg, hp, ho = hk["geom"], hk["params"], hk["old"]
        w("### rack1 hook lip (W29a: the basket bar on the lip, task_sim.md W28b R2)")
        w("")
        w(f"W28b's whole-robot sim found only 5 mm of the 9 mm lip under the basket's 12 mm end bar (the 4 mm hook plate took the rest) "
          f"and nothing to stop the bar walking off its end; the jaw cannot clamp the bar (it is behind the fixed finger), so the carry is "
          f"hook-only. W29a ($0 print, the same part): a **{hp['seat']} mm clear seat past the plate** (the 12 mm bar sits on it whole, "
          f"1.5 mm to spare) and a **{hp['stand_h']:.0f} mm up-stand, {hp['stand_t']} mm thick, at its end**; {hp['proud']:.0f} mm proud of the finger "
          f"back in all (W25b {ho['proud']:.0f}), so {hp['seat'] + hp['stand_t']:.0f} mm past the plate. A 9 mm seat with the up-stand at its end "
          f"would put the up-stand under the 12 mm bar (the bar would sit on its top, not be captured), so the seat is the bar plus clearance.")
        w("")
        w(f"- **Height:** seat z {_mz(hg['seat_z'])}, {hg['seat_below_grasp']:.0f} mm under the grasp point (W25b's lip top z −158, 2 mm). Tried in the "
          "task sim with the lip patched in at runtime (read-only), seat z −154 … −164: the elbows' clearance to the basket at the raise to "
          "bed height does not change with it (the upper arm meets the basket's near face side-on, not its rim from above), so raising the "
          "lip toward the grasp point does not help the elbows, and lowering it does not either. The height is then set by the 2 mm tips "
          f"(the underside stays {hp['above_tip']:.0f} mm over the tip line at the plate, as W25b), the lip's depth for the Ø3 pin "
          f"({hp['h']:.0f} mm at the root) and the bar's top ({BAR_H:.0f} mm up, z {_mz(hg['seat_z'] + BAR_H)}) staying well under the camera cheeks and "
          "the end block (z −118).")
        w(f"- **Table / floor:** the underside rises {hp['rise']:.0f} mm from the plate to the lip end (z {_mz(hg['underside_z'][0])} → {_mz(hg['underside_z'][1])}), "
          f"so the lip end clears a flat surface until the hand leans ≈ {math.degrees(math.atan((hg['underside_z'][1] - Z_TIP) / (hg['end_x'] - R1['F'] - FINGER['tip']))):.1f}° "
          f"toward the lip side about the jaw normal (W25b's lip end: {math.degrees(math.atan((Z_TIP + ho['above_tip'] - Z_TIP) / (R1['F'] + FINGER['t'] + ho['proud'] - R1['F'] - FINGER['tip']))):.1f}°); "
          "tilted about the jaw axis (the cloth pinch) the lip stays 2 mm over the finger corners as before.")
        mass_old = 0.0056
        w(f"- **Mass:** hook {r1['masses']['hook (PETG-CF 80 %) + Ø3 pin'] * 1000:.1f} g with its pin (W25b {mass_old * 1000:.1f} g): the longer lip (+1.2 g) is paid "
          f"for by two lightening windows in the plate between the M3s (|y| {hp['win'][0][0]} … {hp['win'][0][1]}, z {_mz(hp['win'][1][0])} … {_mz(hp['win'][1][1])}), "
          f"and the tapered underside; the plate's top is at z {_mz(hp['top'])}, 0.6 mm under the end block (W29a: it closed W29b's ToF groove "
          f"from below; W33a: the ToF lead has its own hole, so nothing runs under the hook any more but the tactile lead in its back channel); "
          f"gripper {r1['mass_kg'] * 1000:.1f} g, params.GRIPPERS dm unchanged (0.051).")
        cap = [c for c in hk["capture"] if c["lip"] == "new"]
        cap0 = [c for c in hk["capture"] if c["lip"] == "old"]
        w(f"- **Capture under a 20 % side load** (`lip_capture()`, MuJoCo: one hand's 67 N on the bar, the bar free to translate as the rigid "
          f"basket lets it, {cap[0]['side_N']} N ramped in and held; μ 0.15 / 0.3 PP on PETG-CF, ESTIMATE; the 12 × 30 bar and a fully round Ø12 "
          f"bar, the worst corner): new lip {sum(c['captured'] for c in cap)}/{len(cap)} captured, W25b's lip {sum(c['captured'] for c in cap0)}/{len(cap0)}.")
        w("")
        w("| Bar | μ | Side load | W29a lip: Δx / Δz (mm) | | W25b lip: Δx / Δz (mm) | |")
        w("|---|---|---|---|---|---|---|")
        for c in cap:
            o = next(x for x in cap0 if (x["bar"], x["mu"], x["load"]) == (c["bar"], c["mu"], c["load"]))
            fm = lambda x: (f"{x['dx_mm']:.1f} / {x['dz_mm']:.1f}" if abs(x["dz_mm"]) < 50 else "fell off") + (f", slides {x['dy_mm']:.0f} along" if x.get("slides") and abs(x["dz_mm"]) < 50 else "")
            ok = lambda x: "✅" if x["captured"] else "❌"
            w(f"| {c['bar']} | {c['mu']} | {c['load']} | {fm(c)} | {ok(c)} | {fm(o)} | {ok(o)} |")
        w("")
        w("Outward (toward the lip end) the up-stand stops the bar 1.5 mm out (a round bar 3 mm, on its corner) whatever the friction; "
          "W25b's lip held only while μ·V > the side load (μ ≥ 0.2) and lost a round bar at any μ. Along the bar the lip holds by friction "
          "only (μ ≥ 0.2 at 20 %): at μ 0.15 the bar slides along the seat, still seated (the bar is continuous; the hand slot's end stops it), "
          "not a release. Inward the plate face carries it.")
        seat = [c for c in r1.get("camera_seat", []) if not c["blocked_by"]]
        w(f"- **Camera:** {len(seat)}/{len(r1.get('camera_seat', []))} lip points in the wrist camera's view (seat by the plate, mid-seat, at the up-stand, "
          "the up-stand's top" + (f"; blocked: {', '.join(c['target'] + ' by ' + '/'.join(c['blocked_by']) for c in r1['camera_seat'] if c['blocked_by'])}" if len(seat) < len(r1.get('camera_seat', [])) else "") + "); the jaw rows below are unchanged.")
        w("- **Sims on this lip (W29b):** the planner's approach and release offsets behind the lip (`inward` 0.012 / 0.014 m in "
          f"Basket.script / unhook) were sized for a lip 5 mm past the plate; with {hp['seat'] + hp['stand_t']:.0f} mm they grow by "
          f"{(hp['proud'] - ho['proud']) / 1000:.3f} m (tasks_sim Basket.lip_extra()) so the up-stand clears the bar going down and coming up. "
          f"tasks_sim/robot.R1 carries the lip (hook_proud {hp['proud']:.0f}, hook_h {hp['h']:.0f}, seat, up-stand, rise, plate top; check_r1 "
          "compares them with this CAD) and hand_sim's cad_rack1 has the same boxes (§4 re-run on them).")
        w("- **ToF lead (W29b → W33a):** W29b moved its groove under the end block off rod 0's end; W33a replaces it with the lead's own "
          "Ø3.2 hole straight up from the board pocket (x 33, y −19), clear of both rod seats.")
        w("")
    w("### Camera, harness and pads")
    w("")
    for v in VARIANTS:
        t, off = camera_tilt(v)
        bl = [r for r in res[v].get("camera", []) if r["blocked_by"]]
        w(f"- **{v} camera** on the static side, {off:.0f} mm out of the jaw plane (−Y), tilted {t:.0f}° from the hand axis toward the jaw: "
          f"{len(res[v].get('camera', [])) - len(bl)}/{len(res[v].get('camera', []))} jaw points in view (fixed face +3 / +15 / +40 mm at the tip line, open, half-open, closed)"
          + (f"; blocked: {', '.join(str(r['target'][0]) + ' at ' + str(r['opening']) + ' mm by ' + '/'.join(r['blocked_by']) for r in bl)}" if bl else "") + ".")
    w("- Palm mount tried first (hand frame, (52, −40, −79), 35°): every jaw point blocked by the gripper base plate, at every opening.")
    w("- Harness features cut (docs/rnd/harness.md *Harness as built*, hand side):")
    for part, what, at, routes in HARNESS_FEATURES["rack1"]:
        w(f"  - {part}: {what} at {at} ({routes})")
    w("  - palm: the wrist-roll clock-spring cassette r 12 … 24.5 × 10 under the servo round the dog (hand.WR_CASS; 8 → 10 mm for the USB "
      "camera lead), its hub ring on the dog, the dog's Ø8 wire bore and side window; the spindle's Ø8 bore continues it.")
    w("  - wrist-pitch cassette r 31 … 46 × 24: the rotating face (hand.wp_cassette_face) is drawn, bonded round the palm boss at y 29.5 … 31. "
      "The static cup (hand.wp_cassette_cup, y 31 … 55) is not placed: it overlaps the can flange (r 31 … 40, y 39 … 43) and the forearm's "
      "wrist rim (arm.py, another track), and it sits over the six can-flange screws at r 36, so the wrist can comes off only after the "
      "ribbon is unwound. Between the palm and the can flange there are only 18.5 mm of axial room (y 20.5 … 39) for a 22.8 mm ribbon. "
      "For the arm track: make room in the rim, or two narrower ribbons.")
    w("- **Harness as built (W33a, guide v5's harness sweep: the hand's 167 interferences → 0).** W25b's routes ran through uncut "
      "plate, shared one lane from the wire pass (ToF, tactile, camera), crossed the hook screws and plugged inside closed parts. Now each "
      "lead has its own lane and every plug is where a Ø20 finger reaches it (HARNESS_R1, harness_cad.py's rack1 routes):")
    w("  - the hand ribbon goes down the spindle bore, turns (R 12) into a groove under the spindle face and the static cap (≥ 2 mm "
      "under it over the roll), through a slot into the **breakout bay**: the lightening pocket behind the palm, open to the sky;")
    w("  - the servo, ToF and tactile leads are plugged (or soldered) at their part on the bench, laid in their lanes once the gripper "
      "is built, and plugged DOWN into the bay's three sockets (STS, 2 × Qwiic) through a service loop above the plate's back;")
    w("  - servo: rolling loop in the 6 mm layer as before (fixed run y −26, moving run y 0, R 13, bend x −120 … −65 over the stroke; "
      "its fixed end now rises through a slot at x −50); ToF: its own hole up through the end block, a plate-top groove to the +Y "
      "edge lane; tactile: up the finger's back channel beside the hook screws, a hole through the end block, the plate's +Y edge "
      "outboard of the ToF groove; camera: the ribbon's USB tail along the open −Y edge lane, over the camera into its back;")
    w("  - the leads on the plate top run outside r 28 (the cap's lugs reach r 25.5) and under nothing: the palm body is 32 mm above "
      "the plate there, so they are laid from the side after the gripper is built; nothing new hangs in the jaw or below the rods.")
    w("- **v2 (this CAD) vs v1:** v1 had a static pinion guard (+Y) and a flex-loop channel (−Y) hanging beside the jaw to z −153 / −147; "
      "a pole or handle lying across the jaw (the vacuum wand in hand_sim) rested on them and on the rods, and the drawn rack1 lost the "
      "vacuum (0 %) with ≈ 10 N·m median roll moments. v2 moves the loop into the layer above the carriage and the guard onto the carriage "
      "(a shroud that travels with the pinion), so nothing static hangs beside the jaw below the rods (z −120.4).")
    w("")
    if sim_cad:
        w("## 4. Simulation matrix with the drawn geometry (rnd/hand_sim CAD models `cad_rack1`, `cad_rack2`)")
        w("")
        w(f"Same script, objects and noise as hand_study §4 (± 8 mm / ± 4 mm / ± 8°): {sim_cad.get('trials')} noisy trials per rigid cell + the nominal, "
          f"{sim_cad.get('trials_cloth')} per cloth cell, {sim_cad.get('trials_vacuum')} per vacuum case, the arched fork included. The models carry "
          "the drawn fingers (10 mm, 2 mm tips, V-groove where drawn), the rods, guard, channel, carriage, pinion, hook lip and camera as hard "
          "geometry, so the drawn obstructions (rack1's rods at z −120.4, rack2's bridges at z −141.7) are in the trials. Against the study's "
          "idealised (a′) and (a) (70 mm fingers, nothing above z −112):")
        w("")
        w("| Object | study (a′) | **rack1 as drawn** | study (a) | **rack2 as drawn** |")
        w("|---|---|---|---|---|")
        for o in SIM_OBJ:
            a, _ = _rate(sim_study, "parallel_fixed1", o)
            b, nb = _rate(sim_cad, "cad_rack1", o)
            c, _ = _rate(sim_study, "parallel_rack", o)
            d, nd = _rate(sim_cad, "cad_rack2", o)
            f = lambda x: "–" if x is None else f"{x * 100:.0f} %"
            w(f"| {o} | {f(a)} | **{f(b)}** | {f(c)} | **{f(d)}** |")
        cnt = lambda s, g: sum(1 for o in SIM_OBJ if (_rate(s, g, o)[0] or 0) >= 0.8)
        w(f"| **≥ 80 %** | {cnt(sim_study, 'parallel_fixed1')} / 14 | **{cnt(sim_cad, 'cad_rack1')} / 14** | {cnt(sim_study, 'parallel_rack')} / 14 | **{cnt(sim_cad, 'cad_rack2')} / 14** |")
        w("")
        for n in sim_notes_cad(sim_cad, sim_study):
            w(f"- {n}")
        w("")
    w("## 5. BOM lines (report only; nothing is bought until B1–B3 and the $3 (c) print say so)")
    w("")
    w("Cost rule (RND_PLAN §1): each line states the need, the cost and the cheaper alternatives. All are **after bench**.")
    w("")
    w("| Item | Need it closes | Qty | $ each (ESTIMATE) | Line $ | Alternatives considered | When |")
    w("|---|---|---|---|---|---|---|")
    tot = 0.0
    for it, need, q, c, alt, when in BOM:
        tot += q * c
        w(f"| {it} | {need} | {q} | {c:.2f} | {q * c:.2f} | {alt} | {when} |")
    w(f"| **per gripper** | | | | **≈ ${tot:.0f}** (+ the camera swap, electrical) | | |")
    w("")
    w("Printed parts (base, carriage + fingers, rack, pinion, hook) ≈ 0.2 kg of PETG-CF ≈ $5 of filament. The STS3215 is today's. "
      "The study's ≈ $20–25 assumed bushings and a second rod set; rack1 needs neither.")
    w("")
    w("## 6. Interface dimensions (for W25c's pole-adapter evaluation and anyone fixturing to the jaw)")
    w("")
    for ln in interface_lines():
        w(f"- {ln}")
    w("")
    w("## 7. Open, for the lead")
    w("")
    w(f"- **Choose between rack1 and rack2 on width vs depth**: rack1 is {e1['length_mm']:.0f} mm along the jaw (open or closed; the carriage needs the room; W29a: the hook lip to x 60) "
      f"with {e1['clear_depth_mm']:.0f} mm of clear finger depth and no flexing sensor lead; rack2 is 160 mm with 26 mm of depth, two moving fingers and a moving "
      f"pad lead. The wider rack1 sweeps a Ø{2 * e1['roll_swept_r_mm']:.0f} circle on the wrist roll (today Ø123): dishwasher racks and shelves (W23b) need a re-run "
      "of rnd/tasks_sim with the drawn hand (another track's file).")
    w("- **R2 gate closed with (a) + (c)** (§1b): rack1 +51 g, 1.505× (≤ +57 g allowed; 6 g of headroom, so any later gripper addition "
      "needs the same check). CF rods are a BOM line (after bench). rack2 is at 1.494× (fails narrowly; comparison only).")
    w("- **Camera**: USB UVC on the static side of the gripper, as drawn (coordinator: leave it); the electrical owner's BOM line; the roll cassette is drawn 10 mm wide for it.")
    w("- **harness_cad's l.yaw −150° / l.pitch +40° rows**: the rack1 hand mesh penetrates the base there (deck1 and the ballast lid at "
      "yaw −150°, skirt0 and the rim at pitch +40°); the planner's convex-hull model holds the same hand and base points, so these are "
      "robot self-collision poses it already forbids. harness_cad's `_links_collide` now tests penetration both ways and drops them, as W24c did "
      "for its forbidden poses. The base deck lead is the base engineer's (reported, not re-routed).")
    w("- **Guide engineer (rnd/video/*), exporter loop**: rnd/video/web_export_cad.py should loop over `hand.gripper_fasteners()` (dicts with "
      "label, kind, d, L, head, axis, src, removed, at, in the hand frame) and place them with its `fr[\"hand\"]` frame and "
      "`_placement(side, \"pivot\")`, exactly as for the palm screws; the list follows `PIP_GRIPPER`.")
    w("- **Arm engineer (rnd/parts/arm.py), wrist-pitch cassette cup**: add `hand.wp_cassette_cup()` (static cup, r 31–46, y 31–55, at the "
      "wrist-pitch axis) to arm.assembly; make room for it in the forearm's wrist rim (y 43–55, r 40–46) and the can flange "
      "(r 31–40, y 39–43). The flange screws at r 36 sit under the ribbon's path: re-clock them or use low heads.")
    w("- rack2's open-end crush point (no shroud drawn).")
    return "\n".join(L) + "\n"


def open_stops():
    g1, g2 = r1_geom(), r2_geom()
    return [["rack1", f"{g1['stop_gap']:.0f} mm (x {g1['x0'] + g1['wall']:.1f})",
             "garage (34 mm deep): floor 2 mm under the carriage and its shroud, −Y and +Y walls 2 mm off, plate above; openings ≤ 2 mm", "✅ enclosed"],
            ["rack2", f"{g2['stop_gap']:.0f} mm at both ends (x ±{g2['x1'] - g2['wall']:.0f})", "none drawn (the carriages' ends and ±Y faces are open)",
             "❌ crush point: needs rack1's garage (or the ≤ 15 N rule on opening too)"]]


POLE_LOADS = [  # W25c (docs/rnd/pole_adapter.md §5, ESTIMATE forces per hand): (tool, stroke, axial along the pole N, across N)
    ("stick vacuum", "push", 30.0, 0.0), ("stick vacuum", "pull", 30.0, 34.0),
    ("mop", "push", 30.0, 0.0), ("mop", "pull", 30.0, 71.0), ("broom", "pull", 15.0, 28.0)]


def pole_roll():
    """Wrist-roll moment of a two-hand pole hold, static, per hand. The pole lies across the jaw (along hand Y). About the
    roll axis (hand Z) only two terms survive: the axial force times the grasp centre's offset x_g from the roll axis, and
    the across force's component along the closing axis times the contact's offset along the finger width (≤ 11 mm: the
    jaw does not centre the pole along Y). In the 'under' posture (W25c) the across force lies along the hand axis, so
    the second term vanishes. + the hand's own weight off the roll axis (CAD COM, jaw plane horizontal)."""
    import json
    from pathlib import Path
    wc = {}
    f = Path(__file__).resolve().parents[2] / "docs" / "rnd" / "gripper_rack_dep.json"
    own = {"pivot": 0.041, "rack1": 0.113, "rack2": 0.033}        # FROM CAD (gripper_rack_dep.json, wrist roll row; after the R2 mass cut)
    xg = {"pivot": lambda r: max(0.0, 21.0 - r), "rack1": lambda r: R1["F"] - r, "rack2": lambda r: 0.0}
    yc = FINGER["w"] / 2
    rows = []
    for tool, stroke, fa, fx in POLE_LOADS:
        for d in (22.0, 32.0, 40.0):
            r = d / 2
            row = dict(tool=tool, stroke=stroke, d=d)
            for v in ("pivot", "rack1", "rack2"):
                ax = xg[v](r) / 1000 * fa
                side = ax + yc / 1000 * fx + own[v]
                under = ax + own[v]
                row[v] = (round(side, 2), round(under, 2))
            rows.append(row)
    return rows


def _mz(v, f=".0f"):
    """A number with a typographic minus (the report's style)."""
    return format(v, f).replace("-", "\u2212")


def interface_lines():
    f, h, hg = FINGER, HOOK, hook_geom()
    g = r1_geom()
    return [f"Jaw plane: the fingers close along the hand's X axis in the plane y = 0, which contains the wrist-pitch axis (Y) "
            f"origin; the tip line is z {Z_TIP:.0f} mm below the wrist-pitch axis, the grasp point (pad centre) z {Z_TIP + GRASP_ABOVE_TIP:.0f}.",
            f"rack1: fixed pad face at x = +{R1['F']:.0f} mm from the wrist-roll axis; the moving pad face travels x {R1['F'] - STROKE:.0f} … {R1['F']:.0f} (opening 0 … {STROKE:.0f} mm).",
            f"Fingers: {f['w']:.0f} mm wide (y ±{f['w'] / 2:.0f}), {f['t']:.0f} mm thick, the last {f['chamfer']:.0f} mm chamfered on the outer face to a {f['tip']:.0f} mm tip "
            f"(38.7°); pads {f['pad_t']} mm silicone/EPDM flush, 20 mm wide, from {f['pad_gap']:.0f} mm above the tip edge.",
            f"Root V-groove (both fingers, inner face): {f['v_depth']:.0f} mm deep at its apex over {f['v_len']:.0f} mm, rack1 from z −122 to −150 "
            f"(apex z −136; included angle ≈ 148°; rack2's is cut short to 7 mm by its 31 mm fingers).",
            f"Pull lip: {f['pull_lip']:.0f} mm proud, 4 mm tall, on the outer face of the moving finger, its top {f['chamfer'] + 6:.0f} mm above the tip (z −152 … −156).",
            f"Hook lip (D21, W29a): on the outer face of the fixed finger, {f['w']:.0f} mm wide, on a {h['plate_t']:.0f} mm plate (x {hg['back_x']:.0f} → {hg['plate_face_x']:.0f}, "
            f"z {_mz(hg['underside_z'][0])} … {_mz(h['top'])}); the bar's inner face bears on the plate face. Seat z {_mz(hg['seat_z'])} ({hg['seat_below_grasp']:.0f} mm under the grasp point), "
            f"clear from x {hg['seat_x'][0]:.0f} to {hg['seat_x'][1]:.1f} ({h['seat']} mm for a ≤ 13 mm bar); up-stand x {hg['seat_x'][1]:.1f} → {hg['end_x']:.0f}, "
            f"top z {_mz(hg['stand_top_z'])}; underside z {_mz(hg['underside_z'][0])} at the plate rising to {_mz(hg['underside_z'][1])} at the end; Ø{h['pin_d']:.0f} steel pin along "
            f"the lip at x {hg['plate_face_x'] + 2.5:.1f}.",
            f"Opening ≥ {STROKE:.0f} mm at the tips; grip 25–30 N hold, ≤ 15 N while closing, ≈ 55 N at the 1 N·m firmware cap."]


def sim_notes_cad(sim_cad, sim_study):
    out = []
    try:
        s = sim_cad["summary"]
        for g in ("cad_rack1", "cad_rack2"):
            v = s[g].get("vacuum", {})
            if v:
                import statistics as _st
                md = {k: _st.median([x[k] for x in v["detail"] if k in x]) for k in ("m_pitch", "m_roll", "m_tilt", "slip", "rot")}
                out.append(f"{g}: vacuum push held {v['rate'] * 100:.0f} % (median slip {md['slip'] * 1000:.0f} mm / {md['rot']:.0f}° in the hand; "
                           f"median per-trial peak moments: wrist pitch {md['m_pitch']:.1f} N·m, roll {md['m_roll']:.1f}, bearing tilt {md['m_tilt']:.1f}; "
                           f"max over the trials {v.get('m_pitch', 0):.1f} / {v.get('m_roll', 0):.1f} / {v.get('m_tilt', 0):.1f} N·m).")
    except (KeyError, TypeError):
        pass
    out.append("Drawer by friction stays ≈ 0 % for every parallel jaw, drawn or not: the pull needs the 3 mm lip (not scripted in the trials, as in the study).")
    try:
        gl = sim_cad["summary"]["cad_rack1"]["glass_rack"]
        bad = [x for x in gl["detail"] if not x["ok"] and x["seed"] >= 0]
        if bad:
            out.append(f"rack1 on the wet glass: {gl['rate'] * 100:.0f} %. The failures lift the glass "
                       f"{min(x['up'] for x in bad) * 1000:.0f}–{max(x['up'] for x in bad) * 1000:.0f} mm against the 60 mm threshold with "
                       f"≤ {max(x['slip'] for x in bad) * 1000:.1f} mm of slip: held but lifted short (the heavier carriage on the compliant arm "
                       "stand-in), not dropped.")
    except (KeyError, TypeError):
        pass
    out.append("The vacuum push (hand across the wand, hand_sim's posture) is not held to the strict < 5° criterion by any parallel jaw, "
               "drawn or idealised (study (a′) 28 %); W25c shows the 'under' posture holds it securely (pole_adapter.md). rack1 v1, with a "
               "static guard and flex channel beside the jaw, lost the wand onto them (0 %, ≈ 80 mm slip, ≈ 10 N·m median roll moment): v2 "
               "is the CAD here.")
    out.append("Limits as hand_study §4: scripted top-down grasps, soft-contact pads, a compliant floating hand; the cloth model cannot settle the cloth question (bench B4).")
    return out

if __name__ == "__main__":
    import sys
    if "--report" in sys.argv:
        write_report()
        sys.exit(0)
    r = run(quick="--quick" in sys.argv)
    for v in VARIANTS:
        e = r[v]["envelope"]
        print(v, "mass", r[v]["mass_kg"], e, r[v]["mesh"])
        for s in r[v]["sweep"]:
            print("  ", s)
        print("  pinch", [(p["moving"], p["static"], p["verdict"]) for p in r[v]["pinch"] if p["verdict"] != "ok (always ≤ 8 or ≥ 25)"])
        print("  tools", [(t["label"], t["blocked_by"]) for t in r[v]["tools"] if not t["ok"]])
    print("pivot", r["pivot"])
