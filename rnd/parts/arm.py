"""Arm bones v0: upper arm and forearm shells built around the KX sockets and belt stages.

Layout (upper-arm frame: origin at the yaw interface, arm hanging along -Z, elbow axis along Y at z = -ELBOW_Z):
- Upper bone: flange (bolts to the yaw hub) → Ø72 neck tube → elbow housing that holds the elbow cartridge M
  (axis Y, 70 mm above the elbow axis), its pulley hub (2 × 61804), the belt, and the 44T elbow pulley on 2 × 61808 (W32a: was 40T).
- Forearm: a **side link** bolted to the elbow pulley hub on the +Y side. Its distal housing holds the wrist-pitch
  cartridge with the output facing **back toward the arm's centre plane** (-Y). The hand therefore sits close to the
  centre plane (net lateral offset ≈ 0), and it swings *beside* the forearm link instead of folding into it.
Walls are 1.6 mm (4 perimeters at 0.4 mm), printed solid. Every part fits in 256 mm when split as noted in `PRINT`.
"""
from __future__ import annotations

import math

from build123d import Align, Axis, Box, Cylinder, Part, Pos, Rot, fillet

from . import cartridge_m as cm
from .soft import soft_shell
EAR_SITE = "elbow"          # D24 v2 flange-ear pattern (cartridge_m.EAR_SITES), read by rnd/assembly_seq.py
DRIVE = "direct"            # D26 (2026-11-27): direct stage v4 (belt_stage.small_stage_v4, no Oldham); fixed centre, no tensioner
                            # (rnd/belts.py FIXED_CENTRE: params elbow_belt_c = the stock belt's exact centre + 0.25 mm); read by rnd/assembly_seq.py
from .kx import KX56, KX74, hub as kx_hub, collar as kx_collar   # (masses: what D24 removed)

MIN = (Align.CENTER, Align.CENTER, Align.MIN)
WALL = 1.2                  # 3 perimeters at 0.4 mm. Loop 9 (rnd/bones.py): strength is never binding; stiffness comes from the CF tubes
from ..params import BASELINE as _D
ELBOW_Z = (_D.arm.l_upper - _D.arm.yaw_drop) * 1000   # yaw interface → elbow axis (loop 10: 230 → 200 mm)
FORE_L = 280.0              # elbow axis → wrist axis (params: l_fore)
# D20 switch (params.ARM_MOTORS; the default since W35a, PIP_ARM_MOTORS=gim6010 for the old set): GIM8108-8 elbow cartridge
# (Ø96 ESTIMATE, can r 51.3) at 3.1:1 (20T:62T on 385-5M, W35a; was 3:1, 20T:60T on 380-5M).
D20 = _D.arm.arm_motors == "d20"
MOT = cm.MOTORS[_D.arm.joints["elbow"][0]]              # elbow motor (cartridge_m.MOTORS entry)
E_TEETH = _D.arm.elbow_teeth                           # elbow big pulley: 44T (2.2:1, W32a; was 40T) or D20 62T (3.1:1, W35a; was 60T)
BELT_C = _D.arm.elbow_belt_c * 1000                    # elbow belt centre distance (rnd/belts.py): 70; D20 83.67 (W35a 385-5M; was 84.32 on 380-5M): the r 51.3 can clears the −Y 61808 boss (r 35, cut to 31.5 by the bay)
E_GROW = (E_TEETH - 60) * 5.0 / math.pi / 2 if E_TEETH >= 60 else 0.0   # W35a: big-pulley radius over the D20 60T the housing was drawn for (62T: +1.59 mm)
# D20 housing: 109 wide (can Ø102.6 + ≥ 1.0 mm + skin; the soft skin sits 0.6 mm inside its nominal face), 16 mm deeper below the axis (60T flange r 49.2, belt ≥ 3 mm), top
# 54 mm above the motor axis (the inner stiffener layer is cut over the can; the CF neck keeps a 40 mm = 1 × OD bond)
# W37a (R2b 6.5 mm ❌, the D20 housing term 1.83 → 2.39 mm with no side layer): 109 → 113 wide for a SIDE_T 2.0 inner layer on
# the ±X faces; every inside clearance (can, ears, belt, cassette) is as at 109, the skin moves 2 mm out each side.
HOUSING = (dict(x=113.0, y=108.0, z0=-ELBOW_Z - 58.0 - E_GROW, z1=-ELBOW_Z + BELT_C + 54.0, rv=28.0, rv_minus=14.0) if D20 else
           dict(x=98.0, y=108.0, z0=-ELBOW_Z - 42.0, z1=-ELBOW_Z + 70.0 + 56.0, rv=28.0, rv_minus=14.0))   # D24 (2026-11-27): 110 → 98 wide, the KX collar (r 52.5 lugs, loop 23) is gone; the can (r 43.3) has 4.5 mm inside the skin. Corner r 14 on the −Y half, 28 on the +Y (forearm) half (was 34: at 98 wide that skin hit the cassette posts)
SLOT_Z = -ELBOW_Z + BELT_C + 22.0     # cassette anti-rotation pin slot (−92 with the GIM6010)
SLOT_X = 17.0                         # W26a: slot block and plate B's pin tab moved off the centre plane (x 0 → 17), clear of the
                                      # arm ribbon's channel down the +Y wall (HX "bone_ribbon", x ±6); still radial-ish (10° off
                                      # radial at r 93: it constrains the cassette's rotation, the belt adjustment moves along z)
J4310 = dict(od=57.0, h=46.0)   # DM-J4310 (actuators.yaml)
# R17 (2026-11-28, rnd/pinch.py elbow rows: forearm / CF tube / forearm fairing × upper bone 3.1 … 15.7 mm, forearm × +Y seat
# cap 7.0 … 8.5): the forearm's inner face (link y 61, socket 57, tube 60, fairing 59) ran 3–7 mm off the housing's +Y face
# (y 54) and swept across its outline (r 28 corners, bottom edge, cap lugs) as the elbow turned, so every forearm cell
# within 25 mm of it saw the gap open and close (the elbow scissor). The housing is not round about the elbow axis beyond
# r ≈ 40 (it holds the motor 71 mm above the axis), so no static shield can keep that gap ≤ 8 mm over the 150° fold.
# The forearm now stands ELBOW_GAP off the housing instead: its whole inner side is one plane (TUBE_DY puts the sockets'
# inner faces flush with the link's), ELBOW_GAP from the +Y face at every elbow angle (≥ 25 mm, ISO 13854 finger). The
# hand stays on the arm's centre plane (the wrist housing is unchanged); the elbow shaft and its core run ELBOW_GAP − 7 mm
# further out to the hub (covers.arm_frame puts a static round sleeve over that span). Was HOUSING["y"] / 2 + 18
# (loop 23: + 6 so the CF socket / tube cleared the housing).
ELBOW_GAP = 25.5
FORE_Y = HOUSING["y"] / 2 + ELBOW_GAP + 11.0  # forearm link centre plane (+Y side link, 22 thick): inner face ELBOW_GAP off the housing
# elbow belt cassette (housing frame, y spans of the two plates): set by the D13 small stage bearings (loop 38). D24: the
# bolted cartridge's flange plane is plate A's −Y face, Y_E = 3.7 (stage frame of belt_stage.small_stage_v3: y = Y_E − z);
# the plates, bearings and belt stay where loop 38 put them (the KX face was at y = −20).
from .belt_stage import V3 as _V2
Y_E = 3.7
_y = lambda z: Y_E - z
BELT_Y = _y(_V2["belt_c"])                                         # 20.2
CAS_A = (_y(_V2["jA"][1]) - 1.0, _y(_V2["jA"][0]))                  # 6 mm plate, bearing A flush on the pulley side (3.7 … 9.7; 0.5 mm to the pulley)
CAS_B = (_y(_V2["jB"][1]), _y(_V2["jB"][0]) + 0.2)                  # bearing B flush on the pulley side; loop 40: 6 → 5.2 mm (the D15 hub moved it 0.8 mm toward the +Y corner skin)
CAS_POST_X, CAS_POST_Z = 35.0, -ELBOW_Z + BELT_C - 10.0     # loop 38: 32 → 35, boss r 7 (R15: belt ≥ 3 mm); D24: plate B's bosses r 5.3 to clear the 98 mm housing's +Y corners
# W37a (guide 10.3, D20): the elbow shaft's integral 62T (r 50.8) goes in from below past the split, where the skin's
# bottom-edge fillet leaves an opening of only ±50.6 at z0 + 11.5 (0.3 mm interference, the 62T's whole flange). D20 splits
# 1.5 mm higher (±51.6 there, 0.8 mm clear); the seat-cap screw heads stay where they were (CAP_DZ off their head_z).
CAP_DZ = 1.5 if D20 else 0.0
CAP_Z = HOUSING["z0"] + 11.5 + CAP_DZ  # housing / bottom-cap split (W24a: + 1.5, see CAS_NOTCH)
# W24a (build guide finding: the elbow cassette caught the upper bone's bottom opening, ≈ 1.4–2 mm, 85–95 mm below its
# seat). The opening is the cap split, CAP_Z, which sat inside the housing's r 26 bottom-edge fillet: there the skin's
# inner face was at x ±41.96 while the cassette's Ø14 M5 spacers and plate A's r 7 post bosses reach x ±42.0 (no
# clearance anywhere along y), and near the +Y corner, where the r 28 vertical corner fillet comes in as well, at only
# x ±33.3 (y 43) while plate B's post bosses (r 5.3 at x ±35, y 37.7…42.9) reach ±40.3. No translation clears it (the
# cassette is symmetric in x and the elbow shaft through both U-slots pins it in y). Two $0 geometry changes:
# (1) the split moves up 1.5 mm, where the inner face is at ±43.0 (spacers and plate A 1.0 mm clear; the seat caps keep
#     ≥ 6 mm under their screw heads, SEAT_SCREW);
# (2) at each +Y bottom corner the bone is notched (CAS_NOTCH: |x| ≥ x0, y0…y1, from the split up to z_top, where the
#     inner face is at ≥ ±41.6 at y 43) and the bone cap carries the same piece of skin as a tab, 0.3 mm split gaps
#     round it: the shell is closed as before once the cap is on. The notches are below the +Y seat lugs (y ≥ 47) and the
#     +Y face slab (y ≥ 48); they take the side stiffener's bottom 14 mm in front of the lugs (rnd/stiffness.py).
CAS_NOTCH = dict(x0=30.0, y=(29.0, 46.5), dz=15.2, gap=0.3)
STAGE = Pos(0, Y_E, -ELBOW_Z + BELT_C) * Rot(90, 0, 0) * Rot(0, 0, -90)   # elbow stage frame → housing frame (+Z → −Y, +X → −Z)
WRIST_Y0, WRIST_Y1 = 43.0, 96.0   # wrist can span (holds the DM-J4310 cartridge; its KX56 face at y ≈ 33.6, hand centre at y = 0)


def _rbox(x, y, z, r, align=(Align.CENTER, Align.CENTER, Align.CENTER)):
    b = Box(x, y, z, align=align)
    return fillet(b.edges().filter_by(Axis.Z), min(r, x / 2 - 0.1, y / 2 - 0.1))


def _housing_solid(inset=0.0):
    """Loop 23: housing envelope with big soft corners on the +Y half (the forearm's CF tube and socket swing within
    3 mm of it) and tighter corners on the −Y half (room for the KX collar Ø98 and the cartridge can)."""
    from .soft import soft_box
    h = HOUSING
    hz = h["z1"] - h["z0"]
    c = Pos(0, 0, (h["z0"] + h["z1"]) / 2)
    i = inset
    plus = c * soft_box(h["x"] - 2 * i, h["y"] - 2 * i, hz - 2 * i, max(h["rv"] - i, 1), max(26 - i, 0.6))
    minus = c * soft_box(h["x"] - 2 * i, h["y"] - 2 * i, hz - 2 * i, max(h["rv_minus"] - i, 1), max(26 - i, 0.6))
    return (plus & Pos(0, 100, 0) * Box(400, 200, 600)) + (minus & Pos(0, -100, 0) * Box(400, 200, 600))


def housing_shell():
    return _housing_solid(0.0) - _housing_solid(WALL)


STIFF_T = 5.3                # W32a: 5.0 → 5.3 (R2b 6.04 → ≤ 6 once the arm covers carry mass; +6.3 cm³, +8 g). loop 40 (A8): inner layer on the +Y face and the top (1.2 + 2.8 = 4 mm); R2b last mile (2026-11-27): 5.5 mm
# W24a: 4.3 → 5.0 (6.2 mm walls). The cassette notches (CAS_NOTCH) take the side liner's bottom 14 mm in front of the +Y
# lugs and the split moved up 1.5 mm: P2 FEA hand term 1.90 → 2.23 mm (total 5.7 → 6.0, on the ≤ 6 limit). With the +Y
# face and the top 0.7 mm thicker it is 1.85 mm (total ≈ 5.65). Tried: the +Y slab alone at 5.4 (2.01 mm); a thicker
# side liner (SIDE_T 3.3) did not mesh. The +Y slab's inner face moves to y 47.8 (plate B 42.9, its 6001 bushing 45.7).
SIDE_T = 2.0 if D20 else 2.8  # W37a D20: 2.0 in the 113 housing (inner face where the 109 skin's was). Was 0: no room beside the Ø102.6 can in 109. R2b last mile (2026-11-27): 2.8 mm inner layer on the ±X side faces (4 mm walls; the can r 43.3 keeps 1.7 mm). P2 FEA (housing case): hand term 3.37 → 2.12 (sides) → 1.42 mm (+ the 5.5 mm +Y face). D20: no room beside the Ø102.6 can


# W37a (guide 10.3): the elbow cassette goes in from below with its belt (62T, outer r ≈ 52.4); the D20 side layer's own
# bottom-edge fillet narrowed the opening at the cap split 0.5 mm a side and the belt met it (0.3 mm). Over the belt's band
# (15 mm + 3 a side about BELT_Y) the layer stops at z −236.7 (where its bottom-edge fillet starts; the cap split is at −249), so the
# opening there is the skin's (stopping the whole layer there cost 0.11 mm at the hand, FEA).
SIDE_Z0 = -ELBOW_Z - 36.0


def housing_stiffener() -> Part:
    """Loop 40 (A8, rnd/stiffness.py): with P2 elements the 1.2 mm housing tilted the elbow bosses ≈ 39 mrad under 1 kg
    straight out (≈ 20 mm at the hand; P1 had shown 5 mrad). The forearm load enters the +Y boss and has to reach the
    neck socket on top: the +Y half and the top become 4 mm (an inner 2.8 mm layer), and four 3 mm gussets tie the neck
    socket to the top plate. The −Y half (cartridge bay, KX collar room) keeps its 1.2 mm skin."""
    h = HOUSING
    inner = _housing_solid(WALL - 0.4) - _housing_solid(WALL + STIFF_T)          # 0.4 mm overlap into the skin: coincident faces crash the fuse
    yw = h["y"] / 2 - WALL - STIFF_T - 0.5                                               # +Y face slab only (cassette plate B ends at y 43.7)
    st = (inner & Pos(0, yw + 100, 0) * Box(400, 200, 600)) + (inner & Pos(0, 0, h["z1"] - 10) * Box(400, 400, 20))
    if D20:                                                                            # over the whole can sleeve (y −75 … −18), skin left on top
        st -= Pos(0, -47, -ELBOW_Z + BELT_C) * Rot(90, 0, 0) * Cylinder(cm.can_r_out(MOT) + 1.7, 60)
    else:
        st -= Pos(0, -20, -ELBOW_Z + BELT_C) * Rot(90, 0, 0) * Cylinder(45.0, 40)      # D24: clear of the bolted can (r 43.3; loop 40 kept r 61 for the KX collar)
    if SIDE_T > 0:                                                                     # W37a: after the can cut (D20: the layer's inner face is the 109 skin's, 1.4 mm off the can)
        side = _housing_solid(WALL - 0.4) - _housing_solid(WALL + SIDE_T)
        xs = h["x"] / 2 - WALL - SIDE_T - 0.5
        if D20:                                                                        # W37a: not over the belt's way in under SIDE_Z0
            side -= Pos(0, BELT_Y, SIDE_Z0 - 100) * Box(400, 15.0 + 2 * 3.0, 200)
        st += (side & Pos(xs + 100, 0, 0) * Box(200, 400, 600)) + (side & Pos(-xs - 100, 0, 0) * Box(200, 400, 600))
    for k in range(4):
        a = 45 + 90 * k
        st += Rot(0, 0, a) * Pos(23 + 14, 0, h["z1"]) * Box(28, 3, 14, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return st


def _hollow_rbox(x, y, z, r, wall=WALL):
    return _rbox(x, y, z, r) - _rbox(x - 2 * wall, y - 2 * wall, z - 2 * wall, max(r - wall, 0.5))


def _ring(od, idd, t):
    return Cylinder(od / 2, t) - Cylinder(idd / 2, t)


# W37a (rnd.spacing R15, static target 1.0): the D20 cuts round the can's swap envelope and plate A's ear lobes were 0.6 mm
# (upper_bone × e_can 0.6); 1.2 for D20 (the GIM6010 can has room to spare, 0.6 kept).
ENV_CLR = 1.2 if D20 else 0.6


def upper_bone() -> Part:
    h = HOUSING
    p = Pos(0, 0, -6) * Cylinder(45, 6, align=MIN)                                    # yaw-hub flange
    # neck (loop 9): carbon tube Ø40×1 (see cf_neck()) bonded into two printed sockets, one on the flange and one on the housing
    # Astra #2b finding 2 (2026-11-27): the tube started where its sockets ended (zero bond). The neck is only ≈ 55 mm, so
    # one continuous printed sleeve runs flange → housing and the tube is bonded over its whole length (≈ 57 mm ≥ 1 × OD)
    zn = h["z1"] - (WALL if D20 else 2)                                               # D20: the can top is 1.5 mm under the skin
    p += Pos(0, 0, zn) * (Cylinder(23, -4 - zn, align=MIN) - Cylinder(20.1, -4 - zn, align=MIN))
    p += bone_tie_column()                                                              # Fable #2 major 5: the bone ↔ yaw flange tie (roll.BONE_TIE)
    p += neck_cup()                                                                     # W22a (R17): round cup under the flange over the tie column
    hz = h["z1"] - h["z0"]
    p += housing_shell()                                                                 # looks pass: soft on every edge (loop 23: two corner radii)
    p += housing_stiffener()                                                             # loop 40 (A8): P2 FEA found the 1.2 mm shell far too soft
    # bearing bosses through the ±Y walls: elbow axis (61808, OD 52). The small-pulley hub runs in the elbow belt
    # cassette (confidence campaign: FEA showed the shell can't carry belt tension; the journals never reached the walls)
    for side in ("-", "+"):                                                              # D19: 61808 bosses with lugs for the seat caps
        p += _seat_boss(side)
    # (D24: loop 23's elbow torque arm and the KX collar-tab window are gone; the bolted flange reacts the torque in plate A)
    # anti-rotation slot block for the cassette pin (slot radial to the elbow axis, so belt tension never reaches the shell)
    p += Pos(SLOT_X, (CAS_B[1] + 2 + h["y"] / 2 - WALL) / 2, SLOT_Z) * (Box(16, h["y"] / 2 - WALL - CAS_B[1] - 2, 16)
                                                                - Box(5.4, 40, 12))
    # D26: the 6001 and its bonded bushing (r 18.7) stand 2.8 mm proud of plate B toward +Y: a 1 mm clearance scallop in
    # the slot block's foot (stage z −43 … −39.2)
    from .belt_stage import BUSH_B
    p -= STAGE * Pos(0, 0, -43.0) * Cylinder(BUSH_B["od"] / 2 + 1.0, 43.0 - 39.2 + 0.01, align=MIN)
    # openings: cartridge bay on -Y (the cartridge drops in from the side), elbow hub exit on +Y
    if D20:                                                                              # the rounded top edge dips over the can: bay runs to y −40
        p -= Pos(0, -52, -ELBOW_Z + BELT_C) * Rot(90, 0, 0) * Cylinder(MOT["od"] / 2 + 4.5, 24)
    else:
        p -= Pos(0, -h["y"] / 2, -ELBOW_Z + BELT_C) * Rot(90, 0, 0) * Cylinder(MOT["od"] / 2 + 4.5, 20)   # loop 36 (R15): 1.2 mm around the can
    # D24 v2 (Fable C3): the cartridge's flange ears (r 48; D20 r 56) pass the −Y wall on the way in and out, and the same
    # notches are the driver paths to the 4 ear screws (straight Ø6 along −Y past the sleeve; rnd/assembly_seq.py R14 c/d)
    # (D20: the upper ±140° ears (r 56) reach the housing stiffener in front of plate A, so the cut starts at the flange plane)
    p -= STAGE * cm.can_envelope(MOT, EAR_SITE, ENV_CLR, -0.6 if D20 else Y_E + 30.0, 140.0)
    if D20:                                                                              # … and plate A's lobes under those ears (r 7.5) sat in it too
        for a_ in cm.EAR_SITES[EAR_SITE]:
            p -= STAGE * cm._lobe(cm.ear_r(MOT), a_, 7.5 + ENV_CLR, (CAS_A[1] - CAS_A[0]) + 2 * ENV_CLR, -(CAS_A[1] - CAS_A[0]) - ENV_CLR)
    p -= Pos(0, h["y"] / 2, -ELBOW_Z) * Rot(90, 0, 0) * Cylinder(26, 20)
    p -= Pos(0, -h["y"] / 2 + 3, -ELBOW_Z) * Rot(90, 0, 0) * Cylinder(26, 20, align=MIN)   # loop 40: −Y wall opened for the elbow shaft (was blind; the shaft now goes in from −Y)
    # D19: U-slots under both elbow seats: the whole cassette (shaft + 40T + plates + belt + small stage, 61808s on the tube
    # ends) goes in from below; bolted seat caps (elbow_seat_cap) close them and restore the boss ring
    for side in ("-", "+"):
        p -= _seat_cap_envelope(side, 0.2)
        sc = SEAT_SCREW[side]
        for x in (-sc["x"], sc["x"]):
            p -= Pos(x, sc["y"], -ELBOW_Z - SEAT_LUG_H) * Cylinder(sc["insert_d"] / 2, sc["depth"], align=MIN)
    from .encoder import elbow_insert_cuts                                             # M3 (Fable): AS5048A bracket inserts in the −Y boss
    p -= elbow_insert_cuts()
    p += elbow_sleeve("top")                                                             # R17 (ELBOW_GAP)
    p -= bone_tie_holes()
    # bottom cap is a separate print (bone_cap()): the cassette goes in from below
    p -= Pos(0, 0, CAP_Z) * Box(200, 200, 100, align=(Align.CENTER, Align.CENTER, Align.MAX))
    p += harness_adds("upper_bone")                                                     # W33c: the elbow-node pod's fence (NODE_FENCE)
    p -= harness_cuts("upper_bone")                                                     # W26a: axis bore, ribbon channel, elbow lead grooves, cassette inserts
    return p - _cas_notch(0.0) if not D20 else p                                        # W24a: the cassette's way past the +Y bottom corners


def _cas_notch(g: float) -> Part:
    """W24a: the two +Y bottom-corner notches (|x| ≥ x0), from below the split up to CAS_NOTCH z top; g shrinks the y and top
    faces (the bone cap's tab = the shell inside the notch shrunk by the split gap)."""
    k = CAS_NOTCH
    y0, y1 = k["y"][0] + g, k["y"][1] - g
    z0, z1 = CAP_Z - 1.0, CAP_Z + k["dz"] - g
    n = None
    for s in (1, -1):
        b = Pos(s * (k["x0"] + 30.0), (y0 + y1) / 2, (z0 + z1) / 2) * Box(60.0, y1 - y0, z1 - z0)
        n = b if n is None else n + b
    return n


# W22a (R17, rnd/pinch.py yaw row arm_upper_bone × roll_yaw_stop_pin 7.9 … 9.2 mm, reopened after W21a/W21b merged): the
# bone flange's underside (z −6, open to the probe from below) faced the plate's yaw skirt bottom edge (roll.YAW_SKIRT, round,
# ≈ 9.0 mm, the same at every yaw) and, through the 6 mm flange, the stop pin above it (7.8 mm when it passes over): a
# 20 mm cell there saw 7.9 … 9.2 with the yaw angle. Not the tie bosses: the row stays with the column taken out (pinch
# yaw-only runs). Now a round 1.2 mm cup continues the flange rim (r 45) down to z −16 and closes inward on a 45° cone to
# r NECK_CUP["r_in"] at z −29.5: the underside, the column's top and the neck behind it are out of the Ø12 probe's reach
# (the 8.4 mm annulus left between the cone and the neck sleeve is too narrow for it), and the cup's own outer face is a
# surface of revolution about the yaw axis, so its gaps to the round skirt are the same at every yaw angle. The bosses'
# lower 6 mm, the C45 ring and the nuts stay below the cup (z −29.5 … −41.6): the 5.5 mm spanner still reaches them from
# the side (rnd/assembly_seq.py bone_tie_spanner). Inside the yaw skirt's bore (r 47.3) on assembly, 2.3 mm radial.
# W24a (rnd/pinch.py yaw row arm_upper_bone × roll_yaw_stop_pin, back at 7.8 … 8.9 mm once the bone's mesh and the arm's
# sampling seeds changed): the 8.4 mm annulus the cup left round the neck sleeve was only just too narrow for the Ø12
# probe on the 4 mm lattice, so whether the flange's underside read as reachable depended on where the surface samples
# fell. A 1.2 mm floor now closes the annulus at the cone's foot (floor_r_in: onto the neck sleeve, r 23; the six tie
# bosses run through it, their sleeve holes cut through): the underside is enclosed, whatever the sampling. The C45 ring,
# the nuts and the bosses' lower 6 mm stay below it, so the 5.5 mm spanner reaches the nuts from the side as before.
NECK_CUP = dict(R=45.0, t=1.2, r_in=31.5, z_top=-6.0, z_cone=-16.0, z_bot=-29.5, floor_r_in=22.5)


def neck_cup() -> Part:
    """W22a: round cup under the bone flange (NECK_CUP above), one print with the upper bone; W24a: closed at its foot."""
    from build123d import Cone
    k = NECK_CUP
    R, t, r_in = k["R"], k["t"], k["r_in"]
    h_cyl, h_cone = k["z_top"] - k["z_cone"] + 0.5, k["z_cone"] - k["z_bot"]
    outer = Pos(0, 0, k["z_cone"]) * Cylinder(R, h_cyl, align=MIN) + Pos(0, 0, k["z_bot"]) * Cone(r_in + t, R, h_cone, align=MIN)
    inner = Pos(0, 0, k["z_cone"]) * Cylinder(R - t, h_cyl + 0.1, align=MIN) + Pos(0, 0, k["z_bot"] - 0.01) * Cone(r_in, R - t, h_cone + 0.02, align=MIN)
    floor = Pos(0, 0, k["z_bot"]) * (Cylinder(r_in + t, t, align=MIN) - Cylinder(k["floor_r_in"], t, align=MIN))
    return outer - inner + floor


def bone_tie_column() -> Part:
    """Fable #2 major 5 (2026-11-28): the upper bone ↔ yaw flange joint (rnd/parts/roll.py BONE_TIE). Six Ø8.6 bosses round
    the neck socket (r 23) from the bone flange down to the ring seat, one per stud: with the 6 mm flange they are the
    printed stack the crush sleeves span (35.5 mm), so the studs are long enough (40 mm grip) that the metal stack keeps its
    preload after embedding. The clamp ring and the nuts sit under the bosses, round the neck."""
    from .roll import BONE_TIE, bone_tie_levels, _bone_tie_angles
    t, lv = BONE_TIE, bone_tie_levels()
    c = Part()
    for a in _bone_tie_angles():
        c += Pos(t["r"] * math.cos(a), t["r"] * math.sin(a), lv["seat"]) * Cylinder(t["boss_r"], -6.0 - lv["seat"] + 0.5, align=MIN)
    return c


def bone_tie_holes() -> Part:
    """The crush-sleeve holes (Ø4.7) through the bosses and the bone flange."""
    from .roll import BONE_TIE, bone_tie_levels, _bone_tie_angles
    t, lv = BONE_TIE, bone_tie_levels()
    h = Part()
    for a in _bone_tie_angles():
        h += Pos(t["r"] * math.cos(a), t["r"] * math.sin(a), lv["seat"] - 0.5) * Cylinder(t["sleeve_hole"] / 2, -lv["seat"] + 1.0, align=MIN)
    return h


SEAT_Y = {"-": (-HOUSING["y"] / 2 - 4.0, 8.0), "+": (HOUSING["y"] / 2 - 7.0, 7.0)}   # (y0, thickness) of the ±Y 61808 bosses
SEAT_LUG_R, SEAT_LUG_H = 35.0, 20.0
# cap screws: −Y 2 × M4 (the boss stands 4 mm proud of the −Y face); +Y 2 × M3 placed inside the housing's rounded +Y
# corners (the forearm socket sweeps 3 mm outside them)
SEAT_SCREW = {"-": dict(x=30.5, y=-HOUSING["y"] / 2, insert_d=5.6, clr_d=4.5, head_d=7.5, depth=8.0, head_z=0.0 - CAP_DZ),
              "+": dict(x=29.5, y=HOUSING["y"] / 2 - 4.5, insert_d=4.0, clr_d=3.4, head_d=6.0, depth=6.0, head_z=4.5 - CAP_DZ)}   # W24a: 6 → 4.5 with CAP_Z + 1.5 (the head stays where it was, 1.5 mm under the lug)


# R17 (ELBOW_GAP): a static round sleeve over the elbow shaft across the 25.5 mm gap to the forearm hub, from the +Y face
# (on the 61808's outer race, r ≥ 24.3, and the seat boss) to ELBOW_SLEEVE["end_gap"] short of the hub. Static and round
# about the elbow axis, so the shaft (4.5 mm inside) and the hub's inboard face keep the same gap to it at every elbow
# angle (a spigot on the forearm instead read 17.0 … 19.2 mm: the housing's +Y face curls away into its bottom fillet
# under it). Split at the axis plane like the seat: the top half is printed on the bone's boss, the bottom half on the +Y
# seat cap, so the cassette still drops out downward with the cap.
# W22a/W24a (rnd/pinch.py elbow row cover_forearm_r × e_seat_cap_p, 18.1 … 19.1 mm, a 1.0 mm spread on SHEAR_TOL): the
# fairing's nearest static feature over the whole fold is this sleeve's outer rim, a circle about the elbow axis, so the gap
# is constant (15.03 mm, BRepExtrema, at every 15°); but a sharp rim is an edge, which the probe's surface samples only
# straddle (nearest sample up to ≈ 0.5 mm off the edge, a different one at each step). A round of rim_r on the outer rim
# makes the facing surface a smooth surface of revolution, which the samples resolve to ≈ 0.1 mm: the row reads as the
# constant gap (a shear point) it is. The end face keeps 0.5 mm flat for the forearm hub's 2.0 mm gap.
ELBOW_SLEEVE = dict(r_in=24.5, r_out=27.0, end_gap=2.0, split=0.2, rim_r=2.0)


def elbow_sleeve(half: str) -> Part:
    from build123d import GeomType, ShapeList
    c = ELBOW_SLEEVE
    y0, y1 = HOUSING["y"] / 2, FORE_Y - 11.0 - c["end_gap"]
    ring = Cylinder(c["r_out"], y1 - y0, align=MIN) - Cylinder(c["r_in"], y1 - y0, align=MIN)
    rim = ShapeList([e for e in ring.edges().filter_by(GeomType.CIRCLE) if abs(e.radius - c["r_out"]) < 1e-3 and abs(e.center().Z - (y1 - y0)) < 1e-3])
    ring = fillet(rim, c["rim_r"])                                                    # W24a: round outer rim (see above)
    t = Pos(0, y0, -ELBOW_Z) * Rot(-90, 0, 0) * ring
    keep = Pos(0, 0, -ELBOW_Z + (c["split"] / 2 if half == "top" else -c["split"] / 2)) * Box(200, 400, 200, align=(Align.CENTER, Align.CENTER, Align.MIN if half == "top" else Align.MAX))
    return t & keep


def _seat_boss(side: str) -> Part:
    y0, t = SEAT_Y[side]
    b = Pos(0, y0 + t / 2, -ELBOW_Z) * Rot(90, 0, 0) * _ring(2 * SEAT_LUG_R, 52.0, t)
    b += Pos(0, y0 + t / 2, -ELBOW_Z - SEAT_LUG_H / 2) * Box(2 * SEAT_LUG_R, t, SEAT_LUG_H)
    return b & _housing_solid(0.0) if side == "+" else b


def _seat_cap_envelope(side: str, pad: float = 0.0) -> Part:
    """T-shaped space under an elbow seat: 52 wide from the axis down to the lugs, 70 wide from the lugs to the cap split."""
    y0, t = SEAT_Y[side]
    zE = -ELBOW_Z
    e = Pos(0, y0 + t / 2, zE - SEAT_LUG_H / 2) * Box(52.0 + 2 * pad, t + 2 * pad, SEAT_LUG_H + 0.01)
    zl = zE - SEAT_LUG_H
    e += Pos(0, y0 + t / 2, (zl + CAP_Z - 1) / 2) * Box(2 * SEAT_LUG_R + 2 * pad, t + 2 * pad, zl - CAP_Z + 1 + pad)
    return e


def elbow_seat_cap(side: str) -> Part:
    """D19: bolted lower half of an elbow 61808 seat (printed), 2 screws from below into heat-set inserts in the boss lugs
    (heads counterbored), so the boss ring is closed again. The belt pull (≈ 0.7 kN peak, toward the cartridge) presses
    the bearing into the housing half, not the cap."""
    y0, t = SEAT_Y[side]
    sc = SEAT_SCREW[side]
    c = _seat_cap_envelope(side, 0.0) & Pos(0, 0, CAP_Z + 0.2) * Box(200, 200, 400, align=MIN)
    if side == "+":
        c &= _housing_solid(0.0)
    c -= Pos(0, y0 + t / 2, -ELBOW_Z) * Rot(90, 0, 0) * Cylinder(26.0, t + 2)
    for x in (-sc["x"], sc["x"]):
        c -= Pos(x, sc["y"], CAP_Z - 5) * Cylinder(sc["clr_d"] / 2, 60, align=MIN)
        c -= Pos(x, sc["y"], CAP_Z - 5) * Cylinder(sc["head_d"] / 2, 5 + 4.5 + sc["head_z"], align=MIN)
    if side == "+":
        c += elbow_sleeve("bot")                                                         # R17 (ELBOW_GAP)
    return c


def upper_bone_with_caps() -> Part:
    """Upper bone + both bolted seat caps as one solid (bolted joints taken as bonded, as shoulder.bracket()) for the FEA."""
    p = upper_bone()
    for side in ("-", "+"):                       # the caps fill their slots exactly (screw holes ignored)
        y0, t = SEAT_Y[side]
        c = _seat_cap_envelope(side, 0.25) & Pos(0, 0, CAP_Z) * Box(200, 200, 400, align=MIN)
        c = c & _housing_solid(0.0) if side == "+" else c
        p += c - Pos(0, y0 + t / 2, -ELBOW_Z) * Rot(90, 0, 0) * Cylinder(26.0, t + 2)
    return p


def bone_cap() -> Part:
    """Screw-on bottom cap of the elbow housing (4 × M3 into heat-set inserts in the corners, ESTIMATE) with a 5 mm
    locating spigot. It closes the opening the elbow belt cassette is inserted through."""
    h = HOUSING
    hz = h["z1"] - h["z0"]
    full = housing_shell()
    cap = full & Pos(0, 0, CAP_Z) * Box(200, 200, 100, align=(Align.CENTER, Align.CENTER, Align.MAX))
    lx, ly = h["x"] - 2 * WALL - 12.6, h["y"] - 2 * WALL - 12.6                           # clears the soft bottom edge (r 26)
    lip = _rbox(lx, ly, 5, 26.5) - _rbox(lx - 3.2, ly - 3.2, 5, 24.9)                     # open 1.6 mm ring
    cap += Pos(0, 0, CAP_Z + 2.5) * lip
    if not D20:                                                                          # W24a: the tabs that close the bone's corner notches
        cap += full & _cas_notch(CAS_NOTCH["gap"]) & Pos(0, 0, CAP_Z - 0.01) * Box(200, 200, 100, align=MIN)
    return cap


def cassette_plate(side: str = "B") -> Part:
    """Elbow belt cassette (confidence campaign): one of two 7 mm plates that carry the small-pulley hub (61804 in an
    eccentric bushing, Ø38.2 seat) and ride on the elbow pulley hub on their own thin 6708 (40×50×6, Ø50 seat;
    ~11 g vs 26 g for a 61808, which keeps the shoulder-roll workspace margin ≥ 1.5×; C0 ≈ 2.4 kN vs 0.7 kN belt peak). The belt loop closes
    inside the cassette. Plate B has the anti-rotation pin tab. Housing frame. D24 v2 (Fable C3): the elbow cartridge bolts
    to plate A with 4 × M4 from the cartridge side through its flange ears into nuts in hex pockets on plate A's pulley
    face (ears at ±40°/±140°, clear of the M5 posts), so its torque closes through the M5 posts and plate B's pin."""
    from build123d import Sketch, Circle, Rectangle, make_hull, extrude, Plane, Locations
    y0, y1 = CAS_A if side == "A" else CAS_B
    zE, zS = -ELBOW_Z, -ELBOW_Z + BELT_C
    t = y1 - y0
    disc = lambda x, z, r: Pos(x, y0, z) * Rot(-90, 0, 0) * Cylinder(r, t, align=MIN)
    p = disc(0, zE, 31) + disc(0, zS, ((MOT["flange"][0] / 2 + 2) if side == "A" else 27))   # D24: plate A carries the cartridge flange (Ø68 → r 36; D20 Ø84 → r 44)
    if side == "A":                                                       # D24 v2: a lobe under each flange ear (nut pocket + ≥ 3 mm)
        for a in cm.EAR_SITES[EAR_SITE]:
            p += STAGE * cm._lobe(cm.ear_r(MOT), a, 7.5, t, -t)
    # web between the seats (hull approximated by a tapered box)
    p += Pos(0, y0 + t / 2, (zE + zS) / 2) * Box(54, t, BELT_C)
    for x in (-CAS_POST_X, CAS_POST_X):
        rb = 7.0 if side == "A" else 5.3
        p += disc(x, CAS_POST_Z, rb) + Pos(x / 2, y0 + t / 2, CAS_POST_Z) * Box(abs(x), t, 2 * rb)
        p -= disc(x, CAS_POST_Z, 2.75)                                    # M5 through-bolt
    if side == "B":
        p += Pos(SLOT_X, y0 + t / 2, (zS + 27 - 12 + SLOT_Z) / 2) * Box(16, t, SLOT_Z - (zS + 27 - 12) + 6)
    p -= disc(0, zE, 25)                                                  # 6708 (40×50×6) seat
    if side == "A":
        from .belt_stage import wall_a_cuts_v4
        p -= STAGE * wall_a_cuts_v4(MOT, EAR_SITE)                        # D26: Ø40.6 pulley hole, spigot counterbore, ear bolts + nut pockets
    else:
        p -= disc(0, zS, 19.1)                                            # Ø38.2 seat: the bonded 6001 bushing (D26)
    return p


def cassette_spacer() -> Part:
    """Spacer tube between the cassette plates (2 per cassette), Ø14 over an M5 bolt."""
    return Pos(0, CAS_A[1], CAS_POST_Z) * Rot(-90, 0, 0) * (Cylinder(7, CAS_B[0] - CAS_A[1], align=MIN)
                                                            - Cylinder(2.75, CAS_B[0] - CAS_A[1], align=MIN))


def cassette() -> Part:
    return cassette_plate("A") + cassette_plate("B") + sum((Pos(x, 0, 0) * cassette_spacer() for x in (-CAS_POST_X, CAS_POST_X)), Part())


def forearm() -> Part:
    """Forearm frame: origin on the elbow axis at the upper arm's centre plane; arm hangs along -Z."""
    y = FORE_Y
    link_t = 22.0
    p = Pos(0, y, 0) * Rot(90, 0, 0) * Cylinder(40, link_t)                            # hub disc on the elbow pulley hub
    # Astra #2b finding 2 (2026-11-27): the disc now clamps the elbow tube's double-D end (36 AF, y 59 … 83): a double-D
    # bore (positive drive) split by a 1.5 mm slot toward +Z and pinched by 2 × M5 across it (≈ 2 × 18 N·m friction,
    # ESTIMATE, on top of the flats; elbow ≤ 13 N·m in the basket carry, 22 N·m GIM peak)
    from .belt_stage import dd_prism, DD_AF
    p -= Pos(0, y - link_t / 2, 0) * Rot(-90, 0, 0) * dd_prism(link_t, DD_AF + 0.3, 20.15)
    p -= Pos(0, y, 30) * Box(1.5, link_t + 1, 21)
    for yy in (y - 5.5, y + 5.5):
        p -= Pos(0, yy, 29) * Rot(0, 90, 0) * Cylinder(2.75, 60)
    body_len = FORE_L - 40 - 38
    # link (loop 9): carbon tube Ø30×1 (see cf_fore()) bonded into a socket on the hub disc and one on the wrist can
    for z0, ov in ((-40 - FORE_SOCKET, 6.0), (-FORE_L + 38, 0.0)):                     # sockets ≥ 1 × OD (Astra #2b finding 2)
        # (R17, 2026-11-28: the hub-end socket runs ov mm on into the hub disc; its top face only touched the disc's rim on a
        # line, which left it a separate solid (and, with TUBE_DY 7, an invalid union))
        p += Pos(0, y + TUBE_DY, z0) * (Cylinder(18, FORE_SOCKET + ov, align=MIN) - Cylinder(15.1, FORE_SOCKET + ov, align=MIN))
    # wrist housing: holds the wrist cartridge (axis Y, output toward -Y)
    # (loop 10) sized to the real DM-J4310 cartridge (rnd/parts/hand.py): KX56 face at y = WRIST_Y0, open toward -Y
    can_d = J4310["od"] + 2 * 2.4 + 0.6 + 0.6               # D24: the can OD is the spigot in this bore (0.3 a side; loop 36 had 1 mm float)
    wy = WRIST_Y1 - WRIST_Y0
    p += Pos(0, WRIST_Y0, -FORE_L) * Rot(-90, 0, 0) * (Cylinder(can_d / 2 + WALL, wy, align=MIN) - Cylinder(can_d / 2, wy - WALL, align=MIN))
    p += Pos(0, y, -FORE_L + 38) * Box(56, link_t, 12)                                  # web joining link and wrist can
    p -= Pos(0, y + TUBE_DY, -FORE_L + 38) * Cylinder(15.1, 2 * FORE_SOCKET, align=MIN)  # the CF tube runs 30 mm into the wrist socket
    # D24 (2026-11-27): the wrist cartridge bolts to a 5 mm rim (Ø80) at r 36; loop 24's torque pad and slot are gone (no
    # torque pin). D24 v2 (Fable C3, 2026-11-27): the 6 × M3 went into heat-set inserts pressed in from the mating face, so
    # each screw pulled its insert out of the rim. Now ISO 4762 M3 × 12 from the hand side through the can flange (4) and
    # the rim (5) into ISO 4032 M3 nuts (s 5.5, m 2.4) in hex pockets on the rim's +Y face (2.6 deep → 2.4 mm floor): a
    # through-bolt, rim and flange in compression. A flat faces the axis: 0.5 mm to the housing tube (r 32.7).
    from build123d import RegularPolygon, extrude
    rim = Pos(0, WRIST_Y0, -FORE_L) * Rot(-90, 0, 0) * (Cylinder(40.0, 5.0, align=MIN) - Cylinder(can_d / 2, 5.0, align=MIN))
    hexp = extrude(RegularPolygon(WRIST_NUT["af"] / math.sqrt(3), 6), WRIST_NUT["pocket"] + 0.01)
    for k in range(6):
        a = math.pi / 3 * k + math.pi / 6
        at = Pos(36.0 * math.cos(a), WRIST_Y0, -FORE_L + 36.0 * math.sin(a))
        rim -= at * Rot(-90, 0, 0) * Cylinder(WRIST_NUT["clr_d"] / 2, 5.0, align=MIN)
        rim -= at * Pos(0, 5.0 - WRIST_NUT["pocket"], 0) * Rot(-90, 0, 0) * Rot(0, 0, 30.0 - math.degrees(a)) * hexp   # a flat toward the axis
    p += harness_adds("forearm")                                                        # W26a: CSI bridge locating pins on the wrist housing's rear face
    p += wrist_cassette_static()                                                        # W26a (W25b): the wrist-pitch clock spring's static side
    return p + rim - harness_cuts("forearm")                                            # W26a: ribbon channels at both ends, DM-J4310 lead hole, cassette dog pockets


WRIST_NUT = dict(af=5.6, pocket=2.6, clr_d=3.4, screw="ISO 4762 M3 × 10 + ISO 4032 M3 nut in a hex pocket")   # D24 v2 wrist flange (pocket af = 5.5 + 0.1); W26a: × 12 → × 10 (the tip stays 0.5 mm short of the wrist cassette's cavity)


# W26a (W25b hand: "wrist-pitch cassette r 31 … 46 × 24 … static cup y 31 … 55 not placed"). hand.wp_cassette_cup() cannot go
# where it is drawn: its inner wall (r 29.5 … 31) is inside the can (r 31.2), and the cup's y 31 … 55 holds the cartridge's
# only joint (the can flange r 31 … 40 at y 39 … 43 on the forearm rim r 31.5 … 40 at y 43 … 48, 6 × M3) and the wrist boot
# (r 42 … 44.2). So the cassette moves behind the rim, round the forearm's wrist housing, and turns inside out: the static
# side is the forearm (its housing tube r 32.7 is the inner wall over y 49.5 … 73.5, a front ring r 40.5 … 49 on the
# rim's back face and a back flange r 32.2 … 49 at y 73.5 … 74.7, 1.2 mm, printed with it: no fastener), the rotating side a drum on
# the hand: a Ø102 tube r 50 … 51 (1.0 mm; R2 mass) from the hand's rotating face (hand.wp_cassette_face, y 29.5 … 31, bonded to it by its
# front ring r 46 … 51.5) back to y 76.5, 1 mm off the static rings (it slides on over them from the hand side with the hand;
# drawn in the palm's entry). Cavity r 32.7 … 50 × 24 (y 49.5 … 73.5): the 22.8 × 1.3 ribbon, 1.3 m, packs ≈ 1.1 turns
# theoretical (≈ 320° at the harness's packing factor) against 264° needed (rnd/harness.py; it was r 31 … 46: 316°). The
# flange screws stay at r 36 in front of the cavity (heads at y 39, behind the hand), M3 × 10 so their tips end at y 49.
# The wrist boot grows round the drum (covers._wrist_boot). The inner end is clamped on the sleeve, the outer on the drum;
# the ribbon reaches the bridge through a slot in the back flange and the hand through the face's window.
WRIST_CASS = dict(r_in=32.7, r_out=50.0, y=(49.5, 73.5), front=(48.0, 40.5), back_t=1.2, drum_t=1.0, gap=1.0, drum_y=(29.5, 75.7), face=(46.0, 31.0),
                  slot=(14.0, 4.0))   # W26a R2 mass trim: the housing tube itself is the inner wall (r 32.7), 1.2 mm flanges, 1.0 mm drum


def _wax(y0, r0, r1, L):
    """Annulus r0 … r1 about the wrist axis (forearm frame: (0, ·, −FORE_L) along +Y) from y0, length L."""
    return Pos(0, y0, -FORE_L) * Rot(-90, 0, 0) * (Cylinder(r1, L, align=MIN) - Cylinder(r0, L, align=MIN))


def wrist_cassette_static() -> Part:
    k = WRIST_CASS
    (y0, y1), r_t = k["y"], (J4310["od"] + 2 * 2.4 + 0.6 + 0.6) / 2      # the housing tube's bore (forearm: can_d / 2)
    s = _wax(k["front"][0], k["front"][1], k["r_out"] - k["gap"], y0 - k["front"][0])                          # front ring on the rim's back face (the tube is the inner wall)
    s += _wax(y1, k["r_in"] - 0.5, k["r_out"] - k["gap"], k["back_t"])                                           # back flange
    w, h = k["slot"]
    s -= Pos(0, y1 + k["back_t"] / 2, -FORE_L + (k["r_in"] + k["r_out"]) / 2) * Box(w, k["back_t"] + 2, h)       # ribbon slot toward the bridge
    return s


def wrist_cassette_drum() -> Part:
    """The rotating drum (hand frame at wrist pitch 0: the wrist axis is the y axis through the origin)."""
    k = WRIST_CASS
    ax = lambda y0, r0, r1, L: Pos(0, y0, 0) * Rot(-90, 0, 0) * (Cylinder(r1, L, align=MIN) - Cylinder(r0, L, align=MIN))
    (d0, d1), (fr, fy) = k["drum_y"], k["face"]
    return ax(d0, k["r_out"], k["r_out"] + k["drum_t"], d1 - d0) + ax(d0, fr, k["r_out"] + 0.01, fy - d0)


def cf_neck() -> Part:
    """Carbon tube Ø40×1 in the neck sleeve, bonded over its full length (flange → housing)."""
    z_top, z_bot = -6.0, HOUSING["z1"]                       # bonded z1 … −6 (≈ 55 mm ≥ 1 × OD); the housing top plate is below z1
    t = Pos(0, 0, z_bot) * (Cylinder(20, z_top - z_bot, align=MIN) - Cylinder(19, z_top - z_bot, align=MIN))
    return t - harness_cuts("cf_neck")                       # W26a: 12 × 6 notch at its bottom end (+Y) for the arm ribbon


FORE_SOCKET = 30.0
# 2026-11-27 (elbow sweep): the Ø36 socket's inner face sat exactly on the housing's +Y face plane (y 54), so it touched the
# housing at elbow −150° (0.29 mm at −140°; only the rounded corners kept it clear elsewhere). The CF tube and both sockets
# move 3 mm outboard of the link plane (still inside the hub disc and the wrist web): ≥ 3 mm over the whole elbow range.
TUBE_DY = 18.0 - 11.0   # R17 (ELBOW_GAP): socket (r 18) inner face flush with the link's (22 thick); was 3.0


def cf_fore() -> Part:
    """Carbon tube Ø30×1 along the forearm side link, 30 mm (1 × OD) into each socket (it used to stop at the sockets)."""
    z_top, z_bot = -40.0, -FORE_L + 38
    return Pos(0, FORE_Y + TUBE_DY, z_bot) * (Cylinder(15, z_top - z_bot, align=MIN) - Cylinder(14, z_top - z_bot, align=MIN))


def elbow_pulley_hub() -> Part:
    """Elbow shaft, D19 (2026-11-27): Ø40 tube with the flanged big pulley (E_TEETH: 44T since W32a, was 40T) printed on it in one piece (no keyed joint; Astra
    review #2b finding 1: loop 40's split 40T could not pass the tube). The 61808s and 6708s slide on from the two ends;
    the whole cassette (shaft + plates + belt + small stage) goes up into the housing's U-seats, closed by
    elbow_seat_cap()."""
    from .belt_stage import pulley, dd_flats, PITCH, PLD, DEPTH
    y0, y1 = -(HOUSING["y"] / 2 + 12), FORE_Y + 11.0          # −66 … FORE_Y + 11: the +Y end runs through the forearm disc (was ±66)
    L = y1 - y0
    t = Cylinder(20, L, align=MIN) - Cylinder(15, L, align=MIN)
    big = pulley(E_TEETH, 16, flange=True)
    if E_TEETH >= 60:                                         # D20 62T (W35a; was 60T): 5 mm web between a Ø56 hub and a 5 mm rim (as the pitch 60T)
        r_rim = E_TEETH * PITCH / math.pi / 2 - PLD - DEPTH - 5.0
        for z in (0.0, 10.5):
            big -= Pos(0, 0, z) * (Cylinder(r_rim, 5.5, align=MIN) - Cylinder(28, 5.5, align=MIN))
    t += Pos(0, 0, y1 - BELT_Y - 8) * (big - Pos(0, 0, -5) * Cylinder(15, 30, align=MIN))   # local z = y1 − y
    t -= dd_flats(0, y1 - (FORE_Y - 13.0))                    # double-D under the forearm clamp (FORE_Y − 13 … + 11)
    return Pos(0, y1, 0) * Rot(90, 0, 0) * t


# Neon review #2 finding 7 (2026-11-27): the D19 elbow shaft (Ø40/Ø30 tube + integral 40T) is printed axis-vertical (the
# HTD teeth and the Ø40 journals have to be round), so its bending (belt pull between the 6708s) and its torsion (40T →
# forearm clamp) both load the layer interfaces. elbow_shaft_stress() (hand calc): at the GIM6010-8 peak the printed tube
# sees ≈ 5 MPa von Mises across the layers, at the D20 stall ≈ 14 MPa, vs 12 MPa isotropic PETG (rnd/fea.py) and 5–7 MPa
# Z-layer fatigue (review figure, ESTIMATE). Fix: a 6061-T6 drawn tube Ø30 × 1.5 bonded into the Ø30 bore (ELBOW_CORE),
# from 1 mm past the AS5048A magnet plug (y −58) to the +Y end under the forearm clamp. By stiffness it takes ≈ 85 % of the
# bending and torsion (E·I, G·J ratio); alone it runs at ≤ 36 MPa shear / 12 MPa bending at the D20 stall (6061-T6 τ_y
# ≈ 160 MPa, ASM). Load transfer: epoxy bond under the 40T and the clamp (≈ 30 / 24 mm) ≤ 2 MPa at the D20 stall (PETG
# lap shear ≈ 3–5 MPa, ESTIMATE: coupon), and at the +Y end the forearm's 2 × M5 pinch squeezes the printed double-D onto
# the metal (≈ 24 N·m friction, ESTIMATE). +51 g.
ELBOW_CORE = dict(od=30.0, t=1.5, y=(-57.0, FORE_Y + 10.5), E=69e3, G=26e3, material=f"6061-T6 drawn round tube Ø30 × 1.5, cut to {FORE_Y + 10.5 + 57.0:.1f} mm",
                  bond="structural 2-part epoxy, PETG bore abraded (coupon: lap shear on PETG-CF)")


def elbow_core_tube() -> Part:
    """Finding 7: the aluminium core tube in the elbow shaft's Ø30 bore (elbow frame, as elbow_pulley_hub: axis Y at z 0)."""
    c = ELBOW_CORE
    y0, y1 = c["y"]
    return Pos(0, y0, 0) * Rot(-90, 0, 0) * (Cylinder(c["od"] / 2, y1 - y0, align=MIN) - Cylinder(c["od"] / 2 - c["t"], y1 - y0, align=MIN))


def elbow_shaft_stress(motor_peak: float | None = None) -> dict:
    """Hand calc of the elbow shaft at the motor peak (finding 7). Belt: hub load = the 20T's tight-side pull + 15 % for the
    slack-side preload (ESTIMATE) at the belt plane, simply supported on the cassette 6708s (CAS_A / CAS_B centres); Kt 1.5
    at the 40T flange root. Torsion: the joint torque (motor peak × ratio) between the 40T and the forearm clamp."""
    from . import cartridge_m as cm_
    T_m = motor_peak if motor_peak is not None else (22.0 if MOT is cm_.MOTOR_8108 else 11.0)
    ratio = E_TEETH / 20
    F = 1.15 * T_m * 1000 / (20 * 5.0 / math.pi / 2)
    ya, yb = sum(CAS_A) / 2, sum(CAS_B) / 2
    a, b = BELT_Y - ya, yb - BELT_Y
    M = F * a * b / (a + b)                                                       # N·mm
    I_p, J_p = math.pi * (40 ** 4 - 30 ** 4) / 64, math.pi * (40 ** 4 - 30 ** 4) / 32
    sig, tau = 1.5 * M * 20 / I_p, T_m * ratio * 1000 * 20 / J_p
    c = ELBOW_CORE
    di = c["od"] - 2 * c["t"]
    I_a, J_a = math.pi * (c["od"] ** 4 - di ** 4) / 64, math.pi * (c["od"] ** 4 - di ** 4) / 32
    E_p, G_p = 2.0e3, 0.7e3                                                        # PETG-class print (ESTIMATE)
    share_b, share_t = c["E"] * I_a / (c["E"] * I_a + E_p * I_p), c["G"] * J_a / (c["G"] * J_a + G_p * J_p)
    T_j = T_m * ratio * 1000
    return dict(T_motor=T_m, T_joint=T_m * ratio, F_hub=F, M_belt=M / 1000, sigma_print=sig, tau_print=tau,
                vm_print=math.sqrt(sig ** 2 + 3 * tau ** 2), share_bend=share_b, share_tors=share_t,
                vm_print_cored=math.sqrt((sig * (1 - share_b)) ** 2 + 3 * (tau * (1 - share_t)) ** 2),
                sigma_al=M * (c["od"] / 2) / I_a, tau_al=T_j * (c["od"] / 2) / J_a,
                bond_pulley=T_j / (2 * math.pi * (c["od"] / 2) ** 2 * 30.0), bond_clamp=T_j / (2 * math.pi * (c["od"] / 2) ** 2 * 24.0))


# ---------------------------------------------------------------------------------------------------------------------
# W26a harness mounting features (docs/rnd/harness.md "Mounting features", W24c routes L-TRK-Y/-A/-F, L-ELB, L-EEN, L-WRP in
# rnd/parts/harness_cad.py). Paths: the routes' filleted centrelines in the arm frame (upper bone, neck tube) or the
# forearm frame (forearm), every ≈ 4 mm where they pass within 4 mm of a part; cut with shoulder.wire_channel (ribbon 12 ×
# 4.4 slot, round leads Ø(2 r + 1.6)). Strength: the +Y slab channel (12 × 4.4, 4.4 of its 6.2 mm, z −95 … −146) is
# checked with rnd.stiffness (elbow housing case, ≤ 6 mm total); the slot block moved to SLOT_X to keep the pin's seat whole.
HX = {
    # arm ribbon: neck tube → through the housing top → down the +Y slab's inner face → window into the elbow cassette
    "bone_ribbon": [(0.0, 8.0, -67.5), (0.0, 10.3, -69.3), (0.0, 14.5, -72.8), (0.0, 19.6, -75.3), (0.0, 24.9, -77.7), (0.0, 29.9, -80.1), (0.0, 34.5, -83.3),
                    (0.0, 39.2, -86.8), (0.0, 43.8, -90.3), (0.0, 47.2, -94.9), (0.0, 48.9, -100.4), (0.0, 49.0, -106.3), (0.0, 49.0, -118.2),
                    (0.0, 49.0, -130.1), (0.0, 49.0, -142.0), (0.0, 49.0, -149.0)],
    # elbow cartridge pigtail under the housing top into the neck (L-ELB, 2 × 18 AWG + CAN pair, flat: 9 × 4)
    "elb_lead": [(0.0, -60.0, -80.4), (0.0, -57.5, -80.4), (0.0, -52.2, -80.4), (0.0, -46.9, -80.4), (0.0, -41.3, -80.3), (0.0, -36.0, -80.2), (0.0, -30.7, -80.0),
                 (0.0, -25.4, -79.2), (0.0, -19.5, -78.1), (0.0, -13.6, -77.1), (0.0, -7.7, -76.1), (0.0, -1.9, -75.0), (0.0, 4.0, -74.0), (0.0, 7.0, -73.5)],
    # elbow AS5048A lead beside it (L-EEN, Ø2.6)
    "een_lead": [(12.0, -60.0, -81.8), (12.0, -57.0, -81.5), (12.0, -51.4, -80.7), (11.2, -46.8, -80.3), (9.7, -41.3, -80.1), (8.2, -35.8, -79.8), (6.8, -30.3, -79.5),
                 (5.3, -24.8, -79.2), (4.0, -20.0, -79.0), (3.6, -15.0, -78.0), (3.1, -9.3, -76.8), (2.6, -3.6, -75.6), (2.2, 2.1, -74.4), (2.0, 6.0, -73.6)],
    # forearm, elbow end: from the cassette's rotating side through the hub disc into the CF tube's socket (L-TRK-F)
    "fore_in": [(3.0, 77.5, -27.5), (2.0, 81.0, -30.1), (0.5, 84.7, -34.1), (0.0, 88.8, -38.0), (0.0, 92.5, -42.2), (0.0, 94.4, -45.3), (0.0, 95.5, -48.5)],
    # forearm, wrist end: out of the CF tube through the web to the wrist housing's rear face (L-TRK-F) …
    "fore_out": [(0.0, 97.4, -235.0), (0.0, 97.3, -237.8), (0.0, 96.7, -243.6), (0.0, 96.1, -249.2), (0.0, 96.2, -254.4), (0.0, 96.4, -260.1), (0.0, 96.5, -265.0)],
    # … and the DM-J4310's pigtail out through that rear wall (L-WRP, Ø5.4)
    "wrp_lead": [(0.0, 93.0, -279.0), (0.0, 94.3, -276.1), (0.0, 95.4, -270.4), (0.0, 96.0, -265.8), (0.0, 96.5, -262.0), (0.0, 96.8, -258.0)],
}
# W33c (guide v5: the DM-J4310's XT30 sat on the forearm ribbon's end behind the can, 5 mm into the motor/can, and the wrist
# covers slid over it): the plug moves beside the can's +X side (WRP_PLUG: front face, axis −Z, forearm frame), its lead from
# the motor's rear over the can's rear face (WRP_WAY) and the ribbon's DM-J4310 drop round the can's +X side under its socket
# (WRP_DROP_WAY; harness_cad L-WRP / L-TRK-D use these points). Both pass through the forearm's wrist-end web in channels cut
# along their filleted centrelines (_route_path), Ø5.3, outside the CSI bridge's 3 mm cover relief.
# W37a (D20; rnd.parts.harness_cad: L-TRK-A through cassette plate A 0.7 mm, L-TRK-E through the can / motor 12.8 mm): the
# paths above were drawn for the GIM6010 housing (top z −74.7, the channel under it at z −80). In the D20 housing the top is
# at z −63 and the can's top 1.5 mm under the skin, so nothing passes under the top over the can:
# - bone_ribbon: out of the neck tube's bottom end, under the top layer over plate A (top z −73 at x 0; 2.3 mm under the
#   ribbon) and plate B (top z −90; corner y 42.9), then down the +Y slab's channel as before (harness_cad L-TRK-A);
# - elb_lead: the node lead (L-TRK-E) leaves the pod through a 9 × 4 slot in the node fence (z −58), runs over the housing's
#   top on the centre plane (2 mm over the skin, between the neck gussets at ±45°) and into the neck tube through a slot in
#   the socket and the tube's bottom end (z −61), where it meets the arm ribbon (cut in upper_bone and cf_neck).
# (D20 waypoints: harness_cad TRK_A_D20 / TRK_E_D20; below, their filleted centrelines every ≈ 4 mm, as above.)
if D20:
    HX["bone_ribbon"] = [(0.0, 2.7, -42.9), (0.0, 3.3, -47.1), (0.0, 4.1, -53.0), (0.0, 5.1, -58.8), (0.0, 7.3, -63.8), (0.0, 11.2, -67.8),
                         (0.0, 16.1, -70.5), (0.0, 21.5, -72.9), (0.0, 26.3, -75.3), (0.0, 31.0, -77.9), (0.0, 35.8, -80.6), (0.0, 40.6, -83.3),
                         (0.0, 45.0, -87.0), (0.0, 48.0, -92.0), (0.0, 49.0, -97.7), (0.0, 49.0, -103.5), (0.0, 49.0, -120.9),
                         (0.0, 49.0, -138.3), (0.0, 49.0, -149.0)]
    HX["elb_lead"] = [(-1.0, -60.0, -63.0), (-0.6, -54.8, -61.5), (-0.3, -49.5, -60.0), (0.0, -44.1, -59.2), (0.0, -39.7, -59.5),
                      (0.0, -34.3, -60.4), (0.0, -29.3, -61.0), (0.0, -24.3, -61.1), (0.0, -20.0, -60.9), (0.0, -14.6, -60.6),
                      (0.0, -9.4, -60.0), (0.0, -3.7, -58.8), (0.0, 0.0, -58.0)]
WRP_PLUG = (45.0, 88.0, -291.0)
WRP_WAY = [(0.0, 93.5, -280.0), (0.0, 95.3, -270.0), (14.0, 95.3, -262.0), (43.0, 95.3, -256.0), (45.0, 88.0, -268.0), WRP_PLUG]
# the drop runs 4.1 mm behind the pigtail (y 99.4, in the wrist covers' second relief, covers.WRIST_RELIEF_D) where they cross
WRP_DROP_WAY = [(0.0, 99.4, -262.0), (12.0, 99.4, -274.0), (30.0, 99.4, -296.0), (43.5, 97.0, -301.0), (45.0, 88.0, -297.0)]


def _route_path(way, every=2):
    import numpy as np
    from .harness_cad import fillet_path
    C, _ = fillet_path(np.array(way, float), 10.0)
    return [tuple(round(float(v), 2) for v in q) for q in C[::every]]


# Elbow clock-spring cassette (harness.md: annulus r 35 … 52 × 17.5 on the +Y side of the elbow, between the housing's +Y face
# and the forearm; harness.py's r 22 … 50 overlapped the Ø66 shaft). Static ring: located on the static elbow sleeve's OD
# (r 27, 0.3 mm), bonded to the housing's +Y face (VHB ring, 0 fasteners: it carries only the spiral's reaction, ≈ 0.05 N·m),
# outer wall r 52 … 53.6, back face 1.6 mm. Rotating hub: tube r 33.4 … 35 (the spiral's inner wall) + lid r 33.4 … 51.7
# closing the cavity, driven by two dogs into pockets in the forearm's hub face and captured axially between the ring's back
# face (1.0 mm) and the forearm (0.3 mm): no fastener. Cavity y 55.6 … 73.9 (18.3 mm for the 16 mm ribbon). The ribbon comes
# in through a 12 × 6 window at the top of the back face (from the +Y slab channel) and leaves through a 6 × 12 window in
# the hub tube facing the forearm's CF tube. 2.4 mm static ↔ forearm gap, constant (planes normal to the elbow axis; ≤ 8 mm).
# The ring stands 2.5 mm off the housing face on a collar round the sleeve (r 27.3 … 33), so the +Y seat caps' M3 keep their
# straight Ø12 driver path (y ≤ 55.5; rnd/assembly_seq.py R14 c); the cavity is 16.8 mm (0.4 a side of the 16 mm ribbon).
ESPRING = dict(r_in=35.0, r_out=52.0, wall=1.2, y_face=54.0, stand=2.5, collar_r=33.0, back_t=1.2, cav=(58.1, 74.9), sleeve_r=27.3, hub_t=1.2,
               lid_t=1.0, gap=0.3, run=1.0, dog=dict(w=5.6, r=(33.4, 39.7), depth=3.7, ang=(90.0, 270.0)), win_ring=(12.0, 6.0), win_hub=(6.0, 12.0))


def _ax_ring(y0, r0, r1, L, z=-ELBOW_Z):
    """Annulus r0 … r1 about the elbow axis (arm frame: through (0, ·, z) along +Y) from y0, length L."""
    return Pos(0, y0, z) * Rot(-90, 0, 0) * (Cylinder(r1, L, align=MIN) - Cylinder(r0, L, align=MIN))


def elbow_spring_ring() -> Part:
    """W26a: static outer wall + back face of the elbow clock spring (arm frame)."""
    k = ESPRING
    y0, (c0, c1) = k["y_face"] + k["stand"], k["cav"]
    r_o = k["r_out"] + k["wall"]
    ring = _ax_ring(y0, k["r_out"], r_o, c1 + k["lid_t"] + 1.0 - y0) + _ax_ring(y0, k["sleeve_r"], r_o, k["back_t"])
    ring += _ax_ring(k["y_face"], k["sleeve_r"], k["collar_r"], k["stand"] + 0.01)      # stand-off collar on the housing face (bonded)
    w, h = k["win_ring"]
    ring -= Pos(0, y0 + k["back_t"] / 2, -ELBOW_Z + k["r_out"] - h / 2 - 0.5) * Box(w, k["back_t"] + 1, h)    # ribbon in from the +Y slab
    return ring


def elbow_spring_hub() -> Part:
    """W26a: rotating inner wall + lid of the elbow clock spring, in the forearm frame (elbow axis = the y axis)."""
    k = ESPRING
    c0, c1 = k["cav"]
    ri, ro = k["r_in"] - k["hub_t"], k["r_in"]
    fy = FORE_Y - 11.0                                                       # forearm's inner face (79.5)
    yb = k["y_face"] + k["stand"] + k["back_t"] + k["run"]
    hub = _ax_ring(yb, ri, ro, fy - k["gap"] - yb, z=0.0)
    hub += _ax_ring(c1, ri, k["r_out"] - k["run"], k["lid_t"], z=0.0)                    # 1.0 mm running gaps to the ring (rnd.spacing running ≥ 0.3)
    d = k["dog"]
    for a in d["ang"]:
        t = math.radians(a)
        rc = (d["r"][0] + d["r"][1]) / 2
        hub += Pos(rc * math.sin(t), (c1 + fy + d["depth"] - k["gap"]) / 2, rc * math.cos(t)) * Rot(0, a, 0) * Box(d["w"], fy + d["depth"] - k["gap"] - c1, d["r"][1] - d["r"][0])
    w, h = k["win_hub"]
    hub -= Pos(0, (c0 + c1) / 2, -(ri + ro) / 2) * Box(w, h, k["hub_t"] + 2)                                      # ribbon out toward the CF tube
    return hub


def harness_cuts(part: str):
    """W26a: the harness features cut into an arm part."""
    from .shoulder import wire_channel as ch
    if part == "upper_bone":
        k = ESPRING
        # TRK-Y through the bone flange: a 13 × 6 slot for the 12 × 4.4 ribbon (it does not turn against the bone here; ≤ 8 mm
        # one way, so no Ø12 probe path down the yaw flange's Ø16 bore), not a Ø16 bore.
        c = Pos(0, 0, -3.0) * Box(13.0, 6.0, 22.0)
        c += ch(HX["bone_ribbon"], 12.0, 4.4, wdir=(1, 0, 0))
        w, h = k["win_ring"]
        c += Pos(0, (46.8 + k["y_face"] + 0.5) / 2, -ELBOW_Z + k["r_out"] - h / 2 - 0.5) * Box(w, k["y_face"] + 0.5 - 46.8, h + 3.0)   # window into the cassette
        c += ch(HX["elb_lead"], 9.0, 4.0, wdir=(1, 0, 0))          # W33c: now the elbow-node lead's (L-TRK-E); the W26a een_lead groove is retired
        return c
    if part == "cf_neck":
        if D20:                                                                          # W37a: the node lead's slot at the tube's bottom end
            return ch(HX["elb_lead"][6:], 9.0, 4.0, wdir=(1, 0, 0))
        return ch(HX["bone_ribbon"][:5], 12.0, 4.4, wdir=(1, 0, 0))
    if part == "forearm":
        k, d = ESPRING, ESPRING["dog"]
        c = ch(HX["fore_in"], 12.0, 4.4, wdir=(1, 0, 0)) + ch(HX["fore_out"], 12.0, 4.4, wdir=(1, 0, 0))
        c += ch(_route_path(WRP_WAY), 5.4) + ch(_route_path(WRP_DROP_WAY), 5.4)        # W33c (the W26a wrp_lead path is retired)
        fy = FORE_Y - 11.0
        for a in d["ang"]:                                                                       # cassette dog pockets (0.3 mm round the dogs)
            t = math.radians(a)
            rc = (d["r"][0] + d["r"][1]) / 2
            c += Pos(rc * math.sin(t), fy + (d["depth"] + 0.3) / 2 - 0.01, rc * math.cos(t)) * Rot(0, a, 0) * Box(d["w"] + 0.6, d["depth"] + 0.3, d["r"][1] - d["r"][0] + 0.6)
        return c
    return None


# W33c: the elbow node sits on the housing's top edge on the −Y side under the bay cover's pod (covers.ELBOW_POD); the pod slides
# on from −Y with the cover, so its +Y side is this fence on the bone (one print with it): the pod's top and ±X walls close on it.
# W37a (D20, rnd.integration: upper_bone × e_can 338 / × e_motor 374 mm³; rnd.assembly_seq: the elbow cartridge stuck at 0 mm
# and the ±140° ear screws blocked by the bone): the fence was drawn for the GIM6010 housing (top z −74.7), so its bottom edge
# at z −75 hung 9 mm into the D20 can (top z −65.7). The fence is cut by the cartridge's own swap envelope (can sleeve and
# ear lobes + `clr`, the same cut the bone's −Y wall gets): an arch 1.2 mm over the Ø102.6 can, Ø16 notches over the ±140°
# ear lobes (the Ø12 driver paths and the ears' way out along −Y). The pod (covers.ELBOW_POD) still closes on its top and
# ±X ends; under the arch the can itself closes the pod's +Y side (1.2 mm).
NODE_FENCE = dict(x=(-50.0, 50.0), y=(-44.0, -42.0), z=(-75.0, -48.5), clr=ENV_CLR)


def harness_adds(part: str):
    """W26a: the CSI bridge's locating pins (Ø2 × 1.5, the board on a VHB pad; D12) on the wrist housing's rear face; W33c: the
    elbow-node pod's fence on the upper bone."""
    if part == "upper_bone":
        k = NODE_FENCE
        (x0, x1), (y0, y1), (z0, z1) = k["x"], k["y"], k["z"]
        f = Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)
        return f - STAGE * cm.can_envelope(MOT, EAR_SITE, k["clr"], -0.6, 140.0) if D20 else f   # W37a: round the D20 can and its ears
    if part == "forearm":
        return sum((Pos(x, WRIST_Y1, -FORE_L - 12.0) * Rot(-90, 0, 0) * Cylinder(1.0, 1.5, align=MIN) for x in (-10.0, 10.0)), Part())
    return Part()


PRINT = {
    "upper_bone": "split at z = -100 (neck/housing) and along the Y centre plane → 3 pieces ≤ 256 mm, bolted + doweled",
    "forearm": "one piece, printed on its side (link plane on the bed), 280 mm diagonal fits the 256 mm bed corner-to-corner",
}


def masses(density=1.27):
    """Printed mass (kg): shells are solid walls; hubs/collars ~70 % effective density (4 perimeters + 25 % infill).
    D24/D19 (2026-11-27): the elbow and wrist KX sockets are gone (bolted flanges, Oldham drive at the elbow), the 40T is
    integral with the elbow shaft, the D13 v3 metal parts are counted by material, the elbow seat caps are added. The yaw
    KX74 socket stays here until roll.py moves the yaw stage to D24."""
    from . import cartridge_m as cm, hand as hd
    from .belt_stage import small_stage_v4, stub_metal_mass
    from .kx import retainer
    st = dict((n, p) for n, p, _ in small_stage_v4(20, MOT))
    shells = {"upper bone shell + D19 bolted seat caps": upper_bone().volume + elbow_seat_cap("-").volume + elbow_seat_cap("+").volume,
              "forearm shell": forearm().volume}
    cf = {"CF tubes (neck Ø40 + forearm Ø30)": (cf_neck().volume + cf_fore().volume) / 1e6 * 1.55}
    # (2026-11-27: the yaw KX74 socket is no longer counted here: the roll track put the yaw stage on a bolted cartridge,
    # counted in params.yaw_stage_mass; −88 g)
    sockets = {f"elbow shaft + integral {E_TEETH}T": elbow_pulley_hub().volume,
               "wrist D24 output flange + can flange ring": hd.adapter_d().volume + hd.can_d().volume - hd.can_d_loop10_volume()}
    out = {k: v / 1e6 * density for k, v in shells.items()}
    out.update({k: v / 1e6 * density * 0.7 for k, v in sockets.items()})
    out["elbow D26 direct stage (C45+QT integral pinion shaft on the motor, Astra #3 m7; 6001 + bonded bushing; no Oldham)"] = (
        stub_metal_mass(st) + st["brg_B_6001"].volume * 7.85e-3 * 0.6
        + st["brg_B_bushing"].volume * density * 0.8e-3) / 1e3
    out["elbow shaft 6061 core tube Ø30 × 1.5 (Neon #2 finding 7)"] = elbow_core_tube().volume * 2.7e-6
    out["elbow can nose/flange/rear cap over the loop-10 can"] = (cm.can_bolted(MOT).volume + cm.can_cap_bolted(MOT).volume - cm.can().volume) * density * 0.8e-6
    out.update(cf)
    from .roll import bone_tie_hardware_mass
    out["bone ↔ yaw flange tie: 6 × M3 × 45 10.9 studs + 6 E355 crush sleeves + 6 nuts + C45+QT ring (roll.BONE_TIE, Fable #2 M5)"] = bone_tie_hardware_mass()
    out["bearings: 2×61808 + 2×61804 + 4×61805 (ESTIMATE)"] = 0.020 * 2 + 0.008 * 2 + 0.012 * 4
    out["belt, screws, inserts (ESTIMATE)"] = 0.05
    return out


def assembly(elbow_deg: float = -55.0, wrist_deg: float = -35.0):
    """(name, part, colour) for renders. Upper-arm frame; elbow bends about Y (negative = forward, as in the twin)."""
    from .belt_stage import small_hub, belt_loop, pulley
    from .cartridge_s import sleeve, servo_dummy
    from .kx import collar, balls_mated
    out = [("upper_bone", upper_bone(), "white"), ("bone_cap", bone_cap(), "white"), ("e_cassette", cassette(), "dark")]
    # elbow stage, built in the stage frame (cartridge +Z, big pulley at +X), then mapped: +Z→-Y, +X→-Z (STAGE)
    from .belt_stage import bolted_stage_v4, V3
    out += bolted_stage_v4(STAGE, 20, "e_", MOT, EAR_SITE)                               # D26: bolted cartridge + direct stage (no Oldham, fixed centre)
    bc = V3["belt_c"]
    out += [("e_belt", STAGE * Pos(0, 0, bc - 7.5) * belt_loop(31.8, E_TEETH * 5.0 / math.pi, BELT_C, width=15.0, exact=True), "dark"),
            ("e_seat_cap_m", elbow_seat_cap("-"), "white"), ("e_seat_cap_p", elbow_seat_cap("+"), "white")]
    # (the yaw stage above the flange lives in rnd/parts/roll.py)
    fe = Pos(0, 0, -ELBOW_Z) * Rot(0, elbow_deg, 0)
    out.append(("e_shaft40", fe * elbow_pulley_hub(), "steel"))                           # D19: integral 44T (W32a; was 40T), turns with the forearm (its clamp, double-D)
    out.append(("e_hub_core", fe * elbow_core_tube(), "steel"))                           # Neon #2 finding 7: bonded 6061 core ("hub"/"shaft": a mate in rnd.spacing)
    from .encoder import elbow_parts                                                     # M3 (Fable): AS5048A joint encoder on the tube's −Y end
    st, rot = elbow_parts()
    out += st + rot                                                                      # the magnet parts are axisymmetric about the elbow axis
    from .roll import bone_tie_ring                                                       # Fable #2 M5: the bone tie's steel ring round the neck
    out += [("forearm", fe * (forearm() + elbow_spring_hub()), "white"), ("cf_fore", fe * cf_fore(), "dark"), ("cf_neck", cf_neck() + bone_tie_ring(), "dark")]   # (one entry: a "cf_neck" mate of the bone in rnd.spacing)
    # wrist cartridge (DM-J4310 + KX56) + hand (rnd/parts/hand.py), hand centre plane on the arm's centre plane (y = 0)
    from . import hand as hd
    from .kx import KX56
    wr = fe * Pos(0, 0, -FORE_L)
    cart = wr * Pos(0, hd.WRIST_HUB_Y + KX56.gap + hd.cartridge_d_stack(), 0) * Rot(90, 0, 0)
    out += [("wrist_can", cart * hd.can_d(), "white"),
            ("wrist_motor", cart * Pos(0, 0, hd.FLOOR) * Cylinder(J4310["od"] / 2, J4310["h"], align=MIN), "dark"),
            ("wrist_adapter", cart * Pos(0, 0, hd.FLOOR + J4310["h"]) * hd.adapter_d(), "dark")]
    hand = wr * Rot(0, wrist_deg, 0)
    # W26a: the wrist cassette's drum turns with the hand: drawn in the palm's entry (a separate print bonded to the face)
    # (its front ring stops at the face: bonded on the face's rim, not drawn through it; rnd/integration.py module clash)
    ha = hd.assembly()
    face = [p for n, p, _ in ha if n == "wp_cassette_face"]
    drum = wrist_cassette_drum() - face[0] if face else wrist_cassette_drum()
    out += [(f"hand_{n}", hand * (p + drum if n == "palm" else p), c) for n, p, c in ha]
    # W26a: the elbow clock-spring cassette (ESPRING), last in the list so the other parts keep their rnd/pinch.py seeds
    # (the rotating hub is drawn in the forearm's entry: it turns with it, keyed by its dogs; rnd/parts/harness_cad.py maps
    # parts to frames by name, and "forearm" is on the forearm side)
    out += [("e_spring_ring", elbow_spring_ring(), "dark")]
    return out


def cs_shift():
    from .cartridge_s import SERVO
    return SERVO["l"] / 2 - SERVO["shaft_off"]


# W26a fastener audit (rnd/fastener_audit.py; format in shoulder.JOINTS). Per arm.
def _joints():
    from .shoulder import cartridge_joints
    return [
        ("arm_cf_neck", "arm_upper_bone", "bond", "Ø40 CF tube bonded over its 55 mm in the neck sleeve (epoxy)"),
        ("arm_bone_cap", "arm_upper_bone", "clip", "W26a (D33): 2 snap latches on the cap's ±X lips into windows in the skin; the spigot locates it "
         "(was 4 × M3 into corner inserts, ESTIMATE, not drawn); latches not drawn"),
        ("arm_e_seat_cap_m", "arm_upper_bone", "screw", "2 × M4 × 10 from below into the −Y boss lugs' inserts (SEAT_SCREW)"),
        ("arm_e_seat_cap_p", "arm_upper_bone", "screw", "2 × M3 × 10 from below into the +Y boss lugs' inserts (SEAT_SCREW)"),
        ("arm_bone_cap", "arm_e_seat_cap_*", "clear", "0.2 mm split gap"),
        ("arm_enc_bracket", "arm_upper_bone", "screw", "2 × M2 into the −Y boss inserts (encoder.elbow_insert_cuts)"),
        ("arm_enc_pcb", "arm_enc_bracket", "screw", "2 × M2 into the bracket's pilots"),
        ("arm_enc_magnet", "arm_enc_magnet_holder", "bond", "magnet bonded in its holder"),
        ("arm_enc_magnet_holder", "arm_e_shaft40", "press", "holder pressed into the shaft's −Y end"),
        ("arm_e_hub_core", "arm_e_shaft40", "bond", "6061 core tube bonded in the shaft (Neon #2 finding 7)"),
        ("arm_e_shaft40", "arm_forearm", "screw", "2 × M5 × 25 pinch across the hub disc's slot on the double-D (forearm pinch)"),
        ("arm_e_shaft40", "arm_upper_bone", "bearing", "2 × 61808 in the bosses (not drawn), closed by the seat caps"),
        ("arm_e_shaft40", "arm_e_cassette", "bearing", "2 × 6708 in the cassette plates (not drawn)"),
        ("arm_e_shaft40", "arm_cover_elbow_cap", "press", "the hub cap's Ø41 ring pushes into the shaft end (light interference)"),
        ("arm_e_belt", "arm_e_*", "mesh", "the elbow belt on the 20T and the integral 44T (W32a; 305-5M)"),
        *cartridge_joints("arm_e_", "elbow", "arm_e_cassette", "arm_e_cassette"),
        ("arm_e_cassette", "arm_upper_bone", "captured", "the cassette hangs on the elbow shaft; plate B's pin tab in the bone's slot block (SLOT_X)"),
        ("arm_e_cassette", "arm_e_cassette", "screw", "2 × M5 through-bolts on the spacer posts (plates A + B; inside the entry)"),
        ("arm_cf_fore", "arm_forearm", "bond", "Ø30 CF tube bonded 30 mm into both sockets"),
        ("arm_forearm", "arm_wrist_can", "screw", "6 × M3 × 12 from the hand side through the can flange and the rim into hex-pocket nuts (WRIST_NUT)"),
        ("arm_e_spring_ring", "arm_upper_bone", "bond", "W26a: VHB ring on the housing's +Y face, located on the elbow sleeve's OD (0.3 mm)"),
        ("arm_e_spring_ring", "arm_forearm", "clear", "the cassette's rotating hub (drawn with the forearm: dogs in its pockets, trapped between the ring's "
         "back face and the forearm) runs 0.3 mm off the ring"),
        ("arm_e_spring_ring", "arm_e_*", "clear", "elbow sleeve inside the ring's locating bore (0.3 mm)"),
        ("arm_cover_elbow_bay", "arm_upper_bone", "screw", "2 × M3 × 8 through two of the dome's bosses into inserts in the −Y wall + 2 hook tabs "
         "(W26a, D33: was 4 × M3; inserts and hooks not drawn)"),
        ("arm_cover_collar_door", "arm_upper_bone", "clip", "2 snap lugs at its ends (drawn)"),
        ("arm_cover_forearm_*", "arm_forearm", "clip", "C-section halves snap over the link: snap lugs at both ends (drawn; W26a D33: the 2 × M3 'at both "
         "ends' dropped)"),
        ("arm_cover_forearm_f", "arm_cover_forearm_r", "clip", "halves meet on the split (0.3 mm), held by their lugs"),
        ("arm_cover_forearm_*", "arm_cf_fore", "clear", "the fairing's bore runs 0.6 mm round the CF tube"),
        ("arm_cover_forearm_*", "arm_cover_elbow_cap", "clear", "fairing end beside the hub cap"),
        ("arm_cover_elbow_cap", "arm_forearm", "captured", "on the hub's outer face, held by its ring in the shaft end"),
        ("arm_cover_wrist_*", "arm_forearm", "screw", "2 × M3 × 16 across the split under the wrist axis (drawn) + 2 snap hooks over it "
         "(W26a, D33: was 4 × M3; hooks not drawn); the halves close round the forearm's wrist housing"),
        ("arm_cover_wrist_f", "arm_cover_wrist_r", "captured", "the two halves (screwed together, above)"),
        ("arm_cover_wrist_*", "arm_wrist_can", "clear", "front face 0.8 mm in front of the can flange's screw heads"),
        ("arm_hand_palm", "arm_forearm", "clear", "W26a: the wrist cassette's drum (drawn in the palm's entry, bonded to the hand's face) runs 1 mm "
         "off the forearm's static rings"),
        ("arm_cover_wrist_*", "arm_hand_*", "clear", "the boot runs 2 mm round the wrist cassette's drum"),
    ]


JOINTS = _joints()
