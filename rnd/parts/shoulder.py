"""Shoulder-pitch module v0 (torso side of the arm-detach plane). Left arm; outboard = +Y. Pitch axis = Y at the origin.

- Pitch cartridge M (GIM6010-8) behind the axis (x = -BELT_C), its output facing outboard, bolted to the inner wall
  (D24 v2: 3 × M4 flange ears from the cartridge side into nuts on the wall, side-exit slot; Oldham drive into the D13 small stage).
- HTD 5M 20T → 60T belt (3:1, loop 10; D20 default since W35a: 20T → 63T, 3.15:1, 365-5M) in the belt plane; the big pulley is integral with the pitch shaft (D19; Ø40, 2 × 61808
  in the bracket walls, the outer wall a separate bolted print).
- Balancer plane **inboard of the shaft's inboard end** (2026-11-27): an aluminium crank disc bolted to the tube's inboard
  end face carries anchor pin B (b = 24 mm since W33c, along the hanging arm); pulley A rides in a vertical slot 43–60 mm above the
  axis between a post on the inner wall and an outer cheek (double shear); the cable runs back over A into a horizontal
  cage with an ISO 10243 Ø25 die spring, 18.7 N/mm (rnd/balancer.py). Nothing coaxial sits in the cable plane, so the
  straight A–B cable never meets the shaft. (Outboard of the tube end the hub → ferrule load path and the harness both
  have to cross the plane on the axis, which the cable sweeps at pitch 0° and 180°: no room for a crank there.)
- Harness: no longer through the pitch-tube bore (the crank closes it). The pitch clock spring sits outboard of the outer
  wall around the pitch hub (static ring on the wall, cavity r 25.5–45 × 12.8 mm); its inner end enters the hub bore
  through a side window and runs to the detach plug on the ferrule.
- Outboard end of the shaft (the bolted pitch hub): the **KX-V ferrule** (3" sanitary profile, 3 dowels): the arm clamps on here with a V-band.
- **C1 (Fable review 2026-11-27): the arm no longer hangs from heat-set inserts.** Four M4 10.9 studs (HUB_TIE) run the
  whole stack, from the aluminium crank (tapped through, the "nut") through the pitch tube's wall and the pitch hub to
  nuts on an aluminium clamp ring recessed in the detach face; since the Neon review each stud runs in steel crush
  sleeves, so the clamp is metal to metal and the creeping print is only sandwiched. Hub and tube are printed parts in compression only; the hub's
  double-D still carries the pitch torque. Capacity vs the basket, hug, 140 N bump and stall wrenches: rnd/joints.py.
"""
from __future__ import annotations

import math

from build123d import Align, Axis, Box, Cylinder, Part, Pos, Rot, fillet

from . import cartridge_m as cm
from .belt_stage import pulley
from ..params import BASELINE as _D

MIN = (Align.CENTER, Align.CENTER, Align.MIN)
EAR_SITE = "pitch4"         # D24 v2 flange-ear pattern + side exit (cartridge_m.EAR_SITES / WALL_EXIT), read by rnd/assembly_seq.py
DRIVE = "direct"            # D26 (2026-11-27): direct stage v4 (belt_stage.small_stage_v4, no Oldham) + back-side slotted idler; read by rnd/assembly_seq.py
MOT = cm.MOTORS[_D.arm.joints["shoulder_pitch"][0]]   # D20 switch (params.ARM_MOTORS): GIM6010-8, or the GIM8108-8 (Ø96 ESTIMATE, Ø50 Oldham, Ø84 flange)
WALL = 1.6
BELT_C = 70.0
P_TEETH = round(20 * _D.arm.joints["shoulder_pitch"][1])   # W35a: big pitch pulley, 60T (3:1) or D20 63T (3.15:1, 365-5M at the same 70 mm centre)
# D24 (2026-11-27): the pitch cartridge is bolted (cartridge_m.can_bolted, belt_stage.small_stage_v3). Y_F is now the
# cartridge flange plane = the inboard face of the inner wall. The walls, belt plane and everything outboard stay where
# loop 39 put them; the can rear moves 11 mm outboard (−134.7 → −123.4), away from the lift carriage.
from .belt_stage import V3 as _V3
Y_F = -54.3                # cartridge flange plane (stage z = 0); loop 39's KX74 hub face was at −78
WALL_T = 6.0
W_IN = Y_F - (_V3["jA"][1] + _V3["jA"][0]) / 2 - 0.5               # 6 mm wall, bearing A flush on the pulley side (−54.3 … −48.3)
W_OUT = Y_F - (_V3["jB"][1] + _V3["jB"][0]) / 2 + 0.5              # 6 mm wall, bearing B flush on the pulley side (−20.3 … −14.3)
Y_BELT = Y_F - _V3["belt_c"]                                       # belt plane
Y_DISC = -3.0              # pitch hub shoulder plane (the loop-39 balancer disc; the balancer moved inboard 2026-11-27)
from ..params import DETACH_FITS as _DF, DETACH_FIT as _DFIT
DETACH_DY = _DF[_DFIT]["plane_dy"] * 1000   # W22a PIP_DETACH_FIT=outboard: the pitch hub's spigot 6 mm longer, the detach plane 6 mm further out
Y_FER = 2.0 + DETACH_DY    # ferrule spigot start; the detach plane (flat face) is at Y_FER + 18 = 20 (outboard: 26)
FERRULE = dict(od=91.0, t=8.0, taper_deg=20.0, dowel_r=30.0)
# D19 (2026-11-27): the 60T is printed in one piece with the pitch tube again. The tube's outboard end (double-D) carries
# the separate pitch hub (balancer disc + lever + pin B + female ferrule), and
# the outer wall is its own print bolted to the web, so: bearing A on the tube's inboard end → tube into the inner wall's
# 61808 → belt → outer wall over bearing B → pitch hub on the double-D.
Y_TUBE_END = Y_DISC - 2.5  # tube end face (−5.5)
# Balancer (2026-11-27): the cable plane sits inboard of the tube's inboard end (y −55.3), past an aluminium crank disc
# (Ø44 × 4, 7075-T6, tapped for the HUB_TIE studs since C1) that carries a Ø6 steel pin B. The cage axis is in the
# cable plane, its tube trimmed to y −75.4 … −48.3 so it stays 3 mm off the belt and ≥ 1 mm off the can sleeve (both motors).
Y_TUBE_IN = W_IN - 4.0     # tube inboard end face (−55.3)
CRANK_T = 4.0
# M3 (Fable, 2026-11-27): the pitch AS5048A board (rnd/parts/encoder.py) sits between the crank's inboard face and the
# cable: 0.5 gap + 0.8 FR4 + 1.2 IC + 0.5 to the cable zone, so the cable plane moved 2.2 → 4.2 mm past the crank face.
# Pin B stands 4.2 mm out: ≤ 374 N cable (M8: 748 N spring / 2:1 tackle; balancer.study Fmax 313 N) × 4.2 mm ≈ 1.6 N·m on the Ø6 pin ≈ 73 MPa (hand
# calc; a hardened ISO 8734 dowel). The cage tube follows the plane inside the same y trim, which opened a 10 mm window
# on its −Y side over the spring. Wave 5: a closing strip (CAGE z_close) shuts it again: the tube's full wall beyond the
# trim, but only above z_close, so the D20 can body (top z ≈ 50.3 under it, from y −76.4) stays ≥ 1 mm away; the full
# tube would come within 0.65 mm of it. The bore is whole again (360°; the wall thins to ≈ 0.7 mm at the window's lower corner).
Y_BAL = Y_TUBE_IN - CRANK_T - 4.2   # cable plane (−63.5): 4.2 mm past the crank face (Ø2 cable: 3.2 mm clear)
PIN_B = (0.0, Y_BAL, -24.0)         # b = 24 mm along the hanging arm (−Z at pitch 0). W33c: 20 → 24 (K 5.4 → 6.0 N·m at a 53.5 of
                                    # the slot, rnd/balancer.py; the Ø44 crank grows an ear for it, CRANK_EAR)
# W33c: the crank disc (r 22) cannot hold a Ø6 pin at r 24, so it grows an ear: a 4.5 mm round boss on the pin (1.5 mm of
# 7075 round the press fit), joined to the disc, same 4 mm. Over the pitch range (twin.JR −200…60°) pin B never visits
# azimuths 110…210° (encoder.py); at the −200° stop the ear passes the pitch-encoder post (r 3 at (−14.9, 27.0)) by 0.5 mm,
# 1.5 mm off its strip leg; at ±180° (pin straight up) it stays 5.5 mm under the fork cheeks (z 34) and pin B 2 mm under
# pulley A's tyre at the slot's new lowest a 43 (the old 38–62 cut let the Ø28 tyre sit on a pin at r 24 + 3).
CRANK_EAR = dict(r=4.5, t=CRANK_T)
FORK_SLOT = (39.0, 64.0)            # W33c: pulley A's axle slot z (Ø8 axle → a = 43–60 mm, = balancer.A_RANGE); the cheeks reach z 34 (5 mm floor)
CAGE = dict(z=58.0, x0=-15.0, L=135.0, r_out=14.6, r_in=13.0, y_lo=-75.4, y_hi=W_IN + WALL_T / 2, z_close=52.3)   # Ø26 bore for the Ø25 die spring
# M8 (Fable review 2026-11-27): pulley A was a U604ZZ (C0 ≈ 0.3 kN) under up to 748 N. Now a 608-2Z (C0 1.37 kN, SKF) in a
# POM U-groove tyre (PULLEY_A) on a Ø8 steel axle that bears in the post + inner wall (the slot runs through both) and in
# a 7 mm outer cheek; the fork gap is Y_BAL ± 4.5 and the bridge sits higher. Rating table: rnd/balancer.py.
PULLEY_A = dict(brg="608-2Z", d=8.0, D=22.0, B=7.0, od=28.0, w=8.0, r_cable=12.0)
POST_Y = (W_IN - WALL_T / 2, Y_BAL + 4.5)          # wall-side cheek (2.7 mm; the axle also bears in the 6 mm wall) …
CHEEK_Y = (Y_BAL - 11.5, Y_BAL - 4.5)              # … and the outer cheek (7 mm)
PITCH_SPR = (25.5, 45.0)   # pitch clock-spring cavity r_in, r_out (rnd/harness.py reads it)
SPR_Y = (W_OUT + WALL_T / 2, -1.5)                  # cavity y span (12.8 mm; ribbon 9.8 wide): outer wall face → the ring's lip
HUB_Y0 = W_OUT + WALL_T / 2 + 0.5   # pitch hub sleeve starts 0.5 mm outboard of the outer wall (on bearing B's inner race)
# C1 (Fable review 2026-11-27): the pitch hub was pulled onto the tube by 6 × M3 into heat-set inserts in pull-out. Now
# 4 × M4 class 10.9 studs (DIN 976-1, cut to hub_tie_length()) on r 15.5 at 45° (clear of the clock-spring window at 0°
# and of pin B at 270°) run from the crank (7075-T6, tapped M4 through its 4 mm, Loctite 270; stud end flush with its
# inboard face, 2.2 mm off the cable plane) through Ø4.5 holes in the tube wall (r 11–20 over the whole tube) and the hub
# to M4 nuts on a 6061 clamp ring (r 11–21 × 2) recessed in the detach face. Preload 1.5 kN each (≈ 1.3 N·m, Loctite
# 243, ESTIMATE). Capacity vs basket / hug / 140 N bump / stall: rnd/joints.py.
# Neon review 2026-11-27 (finding 3): the printed stack (tube 49.8 + hub 19.8) was the clamped member; with the stud
# stretch (≈ 64 µm) and the print's own squeeze (≈ 0.25 mm) as the springs, a creep coefficient of 2 (40–50 °C, life)
# leaves ≈ 30 % of the preload (rnd/joints.py life_preload). Disc springs in series keep more preload but soften the
# studs, and the studs' stiffness is what carried the bending (rnd/joints.py disc_alternative). Now each stud runs in
# two steel crush sleeves (Ø7 / Ø4.3, turned 42CrMo4+QT: one through the tube wall, one through the hub, meeting at
# the hub ↔ tube face) from the crank to the clamp ring: the 1.5 kN goes crank → sleeves → ring in metal, the print is
# sandwiched with a 0.05 mm squeeze (sleeves that much shorter) and is no longer the spring. The no-gap moment is then the
# metal stack's. Crank: the 4 mm thread with its chamfers and the flush stud end (≈ 2.95 mm effective) strips at
# ≈ 7.6 kN in 7075-T6 — the row in rnd/joints.py says whether that is ≥ 1.5× the fault stud force (crank_mat).
HUB_TIE = dict(n=4, r=15.5, ang0=45.0, d=4.0, pitch=0.7, As=8.78, hole=4.5, grade="10.9", proof=830.0, preload=1500.0,
               ring=(11.0, 21.0, 2.0), nut_h=3.2, face_gap=0.5, tube_r_in=11.0, crank_t=4.0, crank_mat="7075-T6", crank_density=2.81e-6,
               sleeve=(7.0, 4.3), sleeve_hole=7.1, squeeze=0.05, bell="M4", n_bell=0)


def _stack_h(size, n, F):
    """Loaded height (mm) of n DIN 6796 discs in series at F (h max − deflection; rnd/joints.py Disc)."""
    from ..joints import DIN6796, Disc
    return round(n * (DIN6796[size]["h"] - Disc(size).s(F)), 2)


HUB_TIE["stack_h"] = _stack_h(HUB_TIE["bell"], HUB_TIE["n_bell"], HUB_TIE["preload"])
HUB_TIE["recess"] = HUB_TIE["ring"][2] + HUB_TIE["stack_h"] + HUB_TIE["nut_h"] + HUB_TIE["face_gap"]        # 5.7 mm below the detach face
HUB_SCREW_R = HUB_TIE["r"]
WEB_X = -BELT_C / 2 - 10 - 190.0 / 2 + 4                           # back-web centre (x)


def wire_channel(pts, w, h=None, wdir=None, ext=None, tdir=None):
    """W26a harness features (docs/rnd/harness.md "Mounting features"): the solid to cut for a lead's path through a printed
    part, along the points `pts` (part frame, mm; taken from the harness route's filleted centreline, rnd/parts/harness_cad.py,
    so the channel follows the bends the lead really makes). A w × w square channel for a round lead when `h` is None (it
    contains the Ø w the lead needs), else a w × h slot whose w side
    lies along `wdir` (a flat ribbon's width), or whose h side lies along `tdir` (the ribbon's thickness direction). Each
    segment runs on `ext` (default half the section) past its ends so consecutive pieces overlap at the bends. Check the
    result's volume (≈ section × length) after changing a path: OCC can drop pieces of a bad fuse silently."""
    import numpy as np
    from build123d import Location, Plane
    out = None
    P = [np.asarray(p, float) for p in pts]
    e = (w / 2 if h is None else min(w, h) / 2) if ext is None else ext
    sq = h is None                                  # a round lead: a w × w square channel (swept circles and fused cylinders left
    if sq:                                          # degenerate faces that would not tessellate)
        h = w
    for k, (a, b) in enumerate(zip(P[:-1], P[1:])):
        L = float(np.linalg.norm(b - a))
        if L < 1e-6:
            continue
        u = (b - a) / L
        c = (a + b) / 2
        if sq:
            ref = np.array([0, 0, 1.0]) if abs(u[2]) < 0.9 else np.array([1.0, 0, 0])
            v = np.cross(u, ref)
        elif tdir is not None:
            t = np.asarray(tdir, float) - u * float(np.dot(tdir, u))
            v = np.cross(t / np.linalg.norm(t), u)
        else:
            v = np.asarray(wdir, float) - u * float(np.dot(wdir, u))
        v /= np.linalg.norm(v)
        pl = Plane(origin=tuple(c), x_dir=tuple(u), z_dir=tuple(np.cross(u, v)))
        s = Location(pl) * Box(L + 2 * e, w, h)
        out = s if out is None else out + s
    return out


def _rot_y(p):            # build along Z, then lay along +Y
    return Rot(-90, 0, 0) * p


def ferrule(male: bool = True) -> Part:
    """3"-style sanitary ferrule flange (printed). Profile ESTIMATE until checked against a real clamp."""
    f = FERRULE
    t_flat = 3.0
    p = Cylinder(f["od"] / 2, t_flat, align=MIN)
    # 20° taper on the back face (where the clamp wedges): approximated by a cone frustum
    from build123d import Cone
    p += Pos(0, 0, t_flat) * Cone(f["od"] / 2, f["od"] / 2 - (f["t"] - t_flat) * math.tan(math.radians(90 - f["taper_deg"])) * 0.35,
                                  f["t"] - t_flat, align=MIN)
    p += Pos(0, 0, f["t"]) * Cylinder(32, 10, align=MIN)                   # spigot toward the shaft / roll link
    for k in range(3):
        a = math.radians(90 + 120 * k)
        hole = Pos(f["dowel_r"] * math.cos(a), f["dowel_r"] * math.sin(a), 0) * Cylinder(3.0 - (0.05 if male else -0.05), 12, align=MIN)
        p -= hole
    return p - Cylinder(15, 40, align=MIN)


def _tie_angles():
    """HUB_TIE stud angles (rad) in the tube's build frame (module x = x, module z = −y); the pattern is symmetric."""
    return [math.radians(HUB_TIE["ang0"] + 360.0 * k / HUB_TIE["n"]) for k in range(HUB_TIE["n"])]


def pitch_shaft() -> Part:
    """D19 (2026-11-27, Astra review #2b finding 1): Ø40 tube with the 60T printed on it in one piece (no keyed joint). Its
    inboard end is plain (bearing A slides on from there); its outboard end is a double-D (36 AF, 8 mm). C1 (2026-11-27):
    the wall is r 11–20 over the whole length and carries the 4 HUB_TIE stud holes (no heat-set inserts at either end),
    so the tube is clamped in compression between the crank and the pitch hub. Loop 40's split 60T on a double-D could not
    be fitted (the Ø40 tube can't pass its 36.4 AF bore)."""
    from .belt_stage import dd_flats, PITCH, PLD, DEPTH
    y0, y1 = W_IN - 4, Y_TUBE_END
    L = y1 - y0
    ri = HUB_TIE["tube_r_in"]
    t = Cylinder(20, L, align=MIN) - Cylinder(ri, L, align=MIN)
    p60 = pulley(P_TEETH, 16, flange=False)                                # W35a: P_TEETH (D20 63T, Ø100.3 pitch; was 60T)
    r_rim = P_TEETH * PITCH / math.pi / 2 - PLD - DEPTH - 5.0              # 5 mm web between a Ø56 hub and a 5 mm rim
    for z in (0.0, 10.5):
        p60 -= Pos(0, 0, z) * (Cylinder(r_rim, 5.5, align=MIN) - Cylinder(28, 5.5, align=MIN))
    t += Pos(0, 0, Y_BELT - 8 - y0) * (p60 - Cylinder(ri, 16, align=MIN))
    for a in _tie_angles():
        t -= Pos(HUB_TIE["r"] * math.cos(a), HUB_TIE["r"] * math.sin(a), 0) * Cylinder(HUB_TIE["sleeve_hole"] / 2, L, align=MIN)   # Neon 3: crush sleeve
    t -= dd_flats(HUB_Y0 - y0, y1 - HUB_Y0 + 1)
    return Pos(0, y0, 0) * _rot_y(t)


def pitch_hub() -> Part:
    """D19: clock-spring hub sleeve + female KX-V ferrule in one print, on the tube's double-D (torque). C1 (2026-11-27):
    clamped onto the tube end by the 4 HUB_TIE studs, their nuts on a ring in a 5.7 mm recess (r 11–21; crush sleeves through the hub) in the
    detach face, so the hub is in compression between the ring and the tube end; no heat-set inserts. The sleeve's
    inboard end holds bearing B's inner race. Double-D bearing stress ≈ 8 MPa at the 21 N·m basket hold, ≈ 26 MPa at a 66 N·m fault
    peak (hand calc, ESTIMATE; coupon with the C-series)."""
    from .belt_stage import dd_prism, DD_AF
    h = Y_TUBE_END - HUB_Y0
    sl = Cylinder(25, h, align=MIN) - dd_prism(h, DD_AF + 0.4, 20.2)
    s = Pos(0, HUB_Y0, 0) * _rot_y(sl)
    # 2026-11-27: the balancer disc and pin B moved to the inboard crank; here an r 25 sleeve (the clock spring's rotating
    # hub) runs to the ferrule, with a 7 × 12 side window for the ribbon's inner end into the Ø24 bore
    s += Pos(0, Y_TUBE_END, 0) * _rot_y(Cylinder(25, Y_FER - Y_TUBE_END, align=MIN) - Cylinder(12, 20, align=MIN))
    s -= Pos(19, (Y_TUBE_END + Y_FER - 0.5) / 2, 0) * Box(16, Y_FER - 0.5 - Y_TUBE_END, 12)
    fer = ferrule(male=False) + (Cylinder(15.05, 18, align=MIN) - Cylinder(12, 18, align=MIN))     # Ø24 bore here
    s += Pos(0, Y_FER + 18, 0) * Rot(90, 0, 0) * fer                       # flat face outboard at the detach plane
    y_face = Y_FER + 18
    r0, r1, _t = HUB_TIE["ring"]
    s -= Pos(0, y_face - HUB_TIE["recess"], 0) * _rot_y(Cylinder(r1 + 0.2, HUB_TIE["recess"] + 1, align=MIN) - Cylinder(r0 - 0.2, HUB_TIE["recess"] + 1, align=MIN))
    for a in _tie_angles():
        x, z = HUB_TIE["r"] * math.cos(a), HUB_TIE["r"] * math.sin(a)
        s -= Pos(x, Y_TUBE_END, z) * _rot_y(Cylinder(HUB_TIE["sleeve_hole"] / 2, y_face - Y_TUBE_END, align=MIN))   # Neon 3: crush sleeve
    return s - plug_keys(y_face, -1)                                                     # W26a: keyed pocket for the plug's torso half


# W26a (docs/rnd/harness.md: "pitch hub: pocket for the torso half of the detach plug in the Ø24 bore + the ribbon from the
# side window"; "arm-side ferrule: pocket for the arm half (Ø24 bore, 16 mm deep)"). Each plug half (XT60 + 10-pin pogo in a
# printed Ø23.6 carrier, potted) sits in the Ø24 bore behind its detach face, 16 mm deep; two keyways at ±Z (4 × 1.5, r 12 …
# 13.5) clock the two halves to the ferrules' dowels (pogo pins line up when the V-band closes) and take the carrier's
# two snap fingers, which latch on the keyway's end step (clip, no fastener). The keyways sit at 90° from the hub-tie
# crush sleeves (45° + k·90°, r 15.5 ± 3.55): ≥ 1.2 mm of print between. The pitch clock-spring ring gets the 11 × 4 window
# at its top for the arm ribbon's torso run (it came down onto the ring's crown).
PLUG = dict(depth=16.0, key=(4.0, 1.5), r=12.0, ring_win=(11.0, 4.0))


def plug_keys(y_face, sign):
    """The two keyways of a plug pocket: from the detach face y_face, `depth` along sign·y (−1: into the pitch hub, inboard)."""
    k = PLUG
    w, d = k["key"]
    out = None
    for sz in (1, -1):
        b = Pos(0, y_face + sign * k["depth"] / 2, sz * (k["r"] + d / 2 - 0.25)) * Box(w, k["depth"], d + 0.5)
        out = b if out is None else out + b
    return out


def hub_clamp_ring() -> Part:
    """C1: clamp ring (6061-T6 plate, laser/waterjet cut, r 11–21 × 2, 4 × Ø4.5) under the HUB_TIE nuts, in the detach-face
    recess: spreads the 4 × 1.5 kN over ≈ 1.0e3 mm² of the printed hub (≈ 6 MPa). Astra #3 m9 (2026-11-28): C45+QT (laser cut
    from 2 mm QT strip), was 6061-T6: the M4 nut face reaches ≈ 380 MPa on it at the stall row (rnd/joints.py face_rows)."""
    r0, r1, t = HUB_TIE["ring"]
    y = Y_FER + 18 - HUB_TIE["recess"]
    p = Pos(0, y, 0) * _rot_y(Cylinder(r1, t, align=MIN) - Cylinder(r0, t, align=MIN))
    for a in _tie_angles():
        p -= Pos(HUB_TIE["r"] * math.cos(a), y, HUB_TIE["r"] * math.sin(a)) * _rot_y(Cylinder(HUB_TIE["hole"] / 2, t, align=MIN))
    return p


def hub_print_under_ring() -> float:
    """Printed length (mm) of the pitch hub between the tube end and the clamp ring's seat (part of the clamped stack)."""
    return round(Y_FER + 18 - HUB_TIE["recess"] - Y_TUBE_END, 2)


def hub_tie_length() -> float:
    """HUB_TIE stud length (mm): flush with the crank's inboard face → the top of the nut (face_gap under the detach face)."""
    return round((Y_FER + 18 - HUB_TIE["face_gap"]) - (Y_TUBE_IN - CRANK_T), 1)


_ST = Pos(-BELT_C, Y_F, 0) * Rot(90, 0, 0)          # stage frame → module frame (stage +Z → −Y, hub face at Y_F, axis at x = −BELT_C)


def idler():
    """D26: the pitch belt's back-side slotted idler (rnd/belts.py IDLERS["shoulder_pitch"]: on the stage +Y = upper strand,
    0.45 of the way to the 60T; the lower side is the cartridge's exit path through wall A's U-slot). Stage frame."""
    from .. import belts as _b
    from .belt_stage import PITCH as _P
    sp = dict(_b.IDLERS["shoulder_pitch"])
    if MOT is cm.MOTOR_8108:                               # D20: PU steel-cord belt (cartridge_m.parts_list), EA ≈ 150 kN (ESTIMATE)
        sp["EA"] = 150e3
    g = _b.idler_geom("shoulder_pitch", 20, P_TEETH, BELT_C, _b.STOCK_TEETH[_b.stock_key("shoulder_pitch", P_TEETH)], MOT_PEAK * 1000 / (20 * _P / math.pi / 2), sp)
    g["wall_b_out"], g["axle_top"] = -40.0, -2.0          # M5 × 40 cut to 38: tip 0.3 mm short of wall A's blind-slot bottom (z −1.7)
    return g


MOT_PEAK = 22.0 if MOT is cm.MOTOR_8108 else 11.0     # actuator peak (rnd/specs/actuators.yaml), for the idler's preload / loads
_XS, _ZS = 190.0, 150.0
_X0 = -BELT_C / 2 - 10
WEB_INSERTS_Z = (-50.0, 10.0, 70.0)                 # 3 × M4 (outer wall → web end face)
# wall lightening windows (x, z, lx, lz). Loop 8 diet had (-75, 62, 96, 22) and (-62, -52, 110, 18) as well; R2b last mile
# (2026-11-27, P2 FEA of the bracket case): closing them takes the hand term 1.54 → 0.84 mm for +40 g
LIGHTEN = ((-128, 0, 14, 60),)
LIGHTEN_OUT = LIGHTEN


def _wall(y: float, inner: bool) -> Part:
    w = Pos(_X0, y, 10) * Rot(-90, 0, 0) * fillet(Box(_XS, _ZS, WALL_T).edges().filter_by(Axis.Z), 20)
    w -= Pos(0, y, 0) * Rot(-90, 0, 0) * Cylinder(26, WALL_T + 1)                      # 61808 seat (OD 52)
    from .belt_stage import idler_cuts, idler_nut_pocket
    g = idler()
    if inner:
        from .belt_stage import wall_a_cuts_v4
        w -= _ST * wall_a_cuts_v4(MOT, EAR_SITE)   # D26: Ø40.6 pulley hole + U-slot exit downward, spigot counterbore, ear bolts + nut pockets
        w -= _ST * idler_cuts(g, -6.5, -1.7)   # D26: blind slot for the idler axle's tip (pulley side; the cartridge face stays whole)
    else:
        w -= Pos(-BELT_C, y, 0) * Rot(-90, 0, 0) * Cylinder(19.1, WALL_T + 1)       # Ø38.2 seat: the bonded 6001 bushing (D26)
        from .belt_stage import wall_b_cuts
        w -= _ST * wall_b_cuts(MOT, EAR_SITE)   # Neon #2 F2: the pitch4 rear ear pair is screwed from the pulley side through the outer wall (Ø10 driver holes)
        w -= _ST * (idler_cuts(g, -40.5, -33.5) + idler_nut_pocket(g))  # D26: idler axle slot (head + jack screw outboard) + captive nut pocket (pulley side)
    # lightening (loop 8 diet): keep ≥ 10 mm of material around both bearing seats and along the back web
    for cx, cz, lx, lz in (LIGHTEN if inner else LIGHTEN_OUT):
        w -= Pos(cx, y, cz) * Rot(-90, 0, 0) * fillet(Box(lx, lz, WALL_T + 1).edges().filter_by(Axis.Z), 5)
    return w


def bracket_body() -> Part:
    """D19: inner wall (pitch bearing A, the bolted pitch cartridge) + back web, one print. Loop 21's torque fork is gone:
    the D24 flange carries the cartridge torque into the inner wall."""
    p = _wall(W_IN, True)
    p += balancer_mount()
    from .encoder import pitch_post
    p += pitch_post()                                                                   # M3: post for the pitch AS5048A strip
    y1 = W_OUT - WALL_T / 2
    p += Pos(WEB_X, (W_IN + y1) / 2, 10) * Box(8, y1 - W_IN, _ZS)
    for z in WEB_INSERTS_Z:
        p -= Pos(WEB_X, y1, z) * Rot(90, 0, 0) * Cylinder(2.8, 8, align=MIN)           # M4 heat-set inserts in the web end
    return p + shoulder_tie() - Pos(CAGE["x0"] + 1, Y_BAL, CAGE["z"]) * Rot(0, -90, 0) * Cylinder(CAGE["r_in"], CAGE["L"] + 2, align=MIN)   # W26a: the tie (the cage bore stays open)


# W26a (rnd/fastener_audit.py; rnd/fea.py carriage_case: "the shoulder-module ↔ carriage interface is not drawn"). Nothing held
# the pitch module: the bracket touched only the torso's 2 mm half-shell. The shoulder tie, printed with the bracket body
# (PETG-CF), fills the space behind the pitch can (x ≤ −126, 4.4 mm behind the can, which drops out downward for a swap)
# from the inner wall's rear (under the balancer cage) to the carriage's side face (|y| 43), as the FEA's fixed region
# (x < −132) assumed. On the carriage it laps over the top end with a 6 mm flange (2 × M5 × 16 down into heat-set inserts in
# the carriage's 12 mm wall) and hooks a 2.5 mm lip under its foot, so the arm's wrench goes in as bearing on the side face,
# the lip and the flange, with the M5 in shear (moment ≈ 19 N·m ×1.5 over the 165 mm lip–flange lever: ≈ 115 N, ≈ 60 N per
# M5; vertical ≈ 75 N on the lip; ESTIMATE, the C-series insert coupons). A window (y 44 … 57 world, 46 tall) lets the lift
# umbilical / head lead / pawl lead pass it to the hub tray; the carriage's 625 bosses are notched round. Two bosses on its
# top take the torso half-shell's 2 × M4 (the shell had no fixing). Module frame: world = (shoulder x + x, ±(180 + y), lift + z).
SHOULDER_TIE = dict(x=(-150.0, -126.0), y_car=-137.0, z=(-70.0, 90.0), flange=(6.0, -149.0), lip=(2.5, -149.0), window=(-136.0, -123.0, -44.0, 2.0),
                    pocket=(-146.0, -130.0, -133.0, -58.5, -62.0, 82.0), m5=((-138.0, -143.0), (-130.0, -143.0)), boss=((-127.0, -105.0), (-127.0, -80.0)), boss_h=13.0, boss_r=4.5,
                    bosses_car=((-135.5, -104.5, -150.0, -135.5, -64.5, -39.5), (-135.5, -104.5, -150.0, -135.5, 59.5, 84.5)),
                    plate_win=((-118.0, -68.0, -52.0, -6.0), (-118.0, -68.0, 10.0, 56.0)))   # W26a R4 mass trim: 2 windows per side plate (y0, y1, z0, z1)


# W37a (D20, rnd.integration: bracket × can 85 mm³; rnd.assembly_seq: the pitch cartridge stuck at 0 mm by the bracket). The
# GIM8108-8 flange's 160° ear lobe (r 56 + boss 6.5) reaches x −129.1, 3.1 mm into the tie's +X side plate (x −130 … −126),
# and a swap moves that lobe 8.5 mm along the axis (−Y) and then down through wall A's exit slot, past the whole plate. The
# plate is relieved through its 4 mm in front of the end wall: x ≥ the lobe's reach − `clr`, from the flange plane + `clr` to
# the flange's far face + DIRECT_LIFT + `clr`, from the lobe's top + `clr` down to under the tie. Only the plate's front
# 15.7 mm below z 26 goes (the end wall and the plate above stay; the FEA's fixed region is x < −132). GIM6010: no cut.
TIE_RELIEF = dict(ang=160.0, clr=1.0)


def _ear_relief() -> Part:
    m = MOT
    if m is not cm.MOTOR_8108:
        return Part()
    k = TIE_RELIEF
    _, f = cm.nose_flange(m, EAR_SITE)
    a = math.radians(k["ang"])
    cx, cz = -BELT_C + f["bolt_r"] * math.cos(a), f["bolt_r"] * math.sin(a)
    rb = cm.ear_boss_r(EAR_SITE, k["ang"]) + k["clr"]
    x0, x1 = min(cx - rb, SHOULDER_TIE["pocket"][1] - 0.5), SHOULDER_TIE["x"][1] + 1.0   # through the plate (no 0.3 mm skin)
    y0, y1 = Y_F - f["t"] - cm.DIRECT_LIFT - k["clr"], Y_F + k["clr"]
    z0, z1 = SHOULDER_TIE["z"][0] - 10.0, cz + rb
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def shoulder_tie() -> Part:
    k = SHOULDER_TIE
    (x0, x1), (z0, z1) = k["x"], k["z"]
    y0, y1 = k["y_car"], W_IN - WALL_T / 2 + 0.01
    t = Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)
    ft, fy = k["flange"]
    t += Pos((x0 + x1) / 2, (fy + y0 + 0.01) / 2, z1 + ft / 2) * Box(x1 - x0, y0 + 0.01 - fy, ft)          # flange over the carriage's top end
    t += Pos((x0 + x1) / 2, (y0 + 0.01) / 2 + (fy + y0) / 2 - y0 / 2, z1 - 0.01 + ft / 2) * Box(x1 - x0, 0.01, ft)   # (fuse sliver)
    t += Pos((x0 + x1) / 2, (fy + y0 + 0.01) / 2, z0 - k["lip"][0] / 2) * Box(x1 - x0, y0 + 0.01 - fy, k["lip"][0])  # lip under its foot
    t += Pos((x0 + x1) / 2, y0 + 3.0, z0 - k["lip"][0] / 2) * Box(x1 - x0, 6.0, k["lip"][0])
    t += Pos((x0 + x1) / 2, y0 + 3.0, z1 + ft / 2) * Box(x1 - x0, 6.0, ft)
    px0, px1, py0, py1, pz0, pz1 = k["pocket"]                                            # lightening: two 4 mm side plates + ends
    t -= Pos((px0 + px1) / 2, (py0 + py1) / 2, (pz0 + pz1) / 2) * Box(px1 - px0, py1 - py0, pz1 - pz0)
    for wy0, wy1, wz0, wz1 in k["plate_win"]:                                           # side-plate windows (ribs ≥ 5 mm; 16 mm between)
        t -= Pos((x0 + x1) / 2, (wy0 + wy1) / 2, (wz0 + wz1) / 2) * Box(x1 - x0 + 2, wy1 - wy0, wz1 - wz0)
    wy0, wy1, wz0, wz1 = k["window"]
    t -= Pos((x0 + x1) / 2, (wy0 + wy1) / 2, (wz0 + wz1) / 2) * Box(x1 - x0 + 2, wy1 - wy0, wz1 - wz0)
    for bx0, bx1, by0, by1, bz0, bz1 in k["bosses_car"]:                                   # round the carriage's 625 bosses
        t -= Pos((bx0 + bx1) / 2, (by0 + by1) / 2, (bz0 + bz1) / 2) * Box(bx1 - bx0, by1 - by0, bz1 - bz0)
    for mx, my in k["m5"]:
        t -= Pos(mx, my, z1 - 1) * Cylinder(2.65, ft + 2, align=MIN)
    t &= _torso_inside(1.0)
    t -= _ear_relief()                                                                   # W37a: the D20 160° ear lobe's way out (TIE_RELIEF)
    for bx, by in k["boss"]:                                                            # half-shell M4 bosses up to the torso top (flat there)
        t += Pos(bx, by, z1 - 0.01) * (Cylinder(k["boss_r"], k["boss_h"], align=MIN) - Cylinder(2.8, k["boss_h"] + 1, align=MIN))
        t -= Pos(bx, by, z1 + k["boss_h"] - 8.0) * Cylinder(2.8, 8.1, align=MIN)                           # M4 heat-set insert
    return t


def _torso_inside(clear):
    """The torso shell's inside less `clear` (module frame of the left module; the shell is symmetric in y): the tie stays
    1 mm inside its rounded back-top and back-bottom edges (the guide checker, step 7.3: the half-shells slide over it)."""
    from .soft import soft_box
    from . import upper
    t, (z0, z1) = 2.0 + clear, upper.TORSO_Z
    inner = soft_box(230 - 2 * t, 390 - 2 * t, z1 - z0 - 2 * t, 70 - t, 30 - t)
    return Pos(15.0 - _D.arm.shoulder_x * 1000, -_D.arm.shoulder_y * 1000 + (Y_FER + 18), (z0 + z1) / 2) * inner


def bracket_wall_out() -> Part:
    """D19: the outer wall is its own print (pitch bearing B, stage bearing B, balancer post + spring cage), bolted to the
    web end with 3 × M4, so the one-piece pitch shaft can go in before it."""
    p = _wall(W_OUT, False)
    for z in WEB_INSERTS_Z:
        p -= Pos(WEB_X, W_OUT, z) * Rot(90, 0, 0) * Cylinder(2.25, 20)
    return p


def balancer_mount() -> Part:
    """2026-11-27: pulley A's fork (wall-side cheek + outer cheek + top bridge, vertical slot a = 38–62 mm) and the spring
    cage, on the inboard face of the inner wall (part of the bracket-body print). The wall's lightening hole is filled
    where the cage passes, and the cage bore is cut through everything."""
    c = CAGE
    p = Part()
    for y0, y1 in (POST_Y, CHEEK_Y):
        y0, y1 = min(y0, y1), max(y0, y1)
        ch = Pos(0, (y0 + y1) / 2, 58) * Box(16, y1 - y0, 48)                            # z 34 … 82 (W33c: was 38 … 82, slot open below)
        z0, z1 = FORK_SLOT
        ch -= Pos(0, (y0 + y1) / 2, (z0 + z1) / 2) * Box(PULLEY_A["d"] + 0.2, 40, z1 - z0)   # vertical slot: axle a = 43–60 mm (W33c; was a cut 38–62)
        p += ch
    yb0, yb1 = CHEEK_Y[0], POST_Y[0]
    p += Pos(0, (yb0 + yb1) / 2, 80.5) * Box(16, yb1 - yb0, 7)                          # bridge over pulley A (M8: Ø28 at a = 60 → top 74)
    tube = Pos(c["x0"], 0, c["z"]) * Rot(0, -90, 0) * Cylinder(c["r_out"], c["L"], align=MIN)
    tube = tube.translate((0, Y_BAL, 0))
    y_out = Y_BAL - c["r_out"] - 0.5
    p += tube & Pos(0, (c["y_lo"] + c["y_hi"]) / 2, 0) * Box(400, c["y_hi"] - c["y_lo"], 400)
    p += tube & Pos(0, (y_out + c["y_lo"]) / 2, c["z_close"]) * Box(400, c["y_lo"] - y_out, 100, align=(Align.CENTER, Align.CENTER, Align.MIN))   # wave 5: closing strip
    p += Pos(c["x0"] - c["L"] / 2, W_IN, c["z"]) * Box(c["L"], WALL_T, 2 * c["r_out"])  # fill the lightening hole under the cage
    p -= Pos(c["x0"] + 1, Y_BAL, c["z"]) * Rot(0, -90, 0) * Cylinder(c["r_in"], c["L"] + 2, align=MIN)
    return p


def crank() -> Part:
    """Balancer crank (HUB_TIE crank_mat, 7075-T6, ESTIMATE): Ø44 × 4 disc on the tube's inboard end face, tapped M4 through for the 4
    HUB_TIE studs (C1: it is the "nut" of the pitch-hub clamp; the studs end flush with its inboard face), Ø6 steel pin B
    pressed in at b = 24 mm (W33c, in the CRANK_EAR boss) along the hanging arm, standing 5.2 mm into the cable plane. It also holds bearing A's inner
    race. Pin moment ≈ 374 N × 4.2 mm ≈ 1.6 N·m (hand calc, M3 cable plane); the AS5048A magnet sits flush in a Ø6.1 × 2.5
    pocket at the centre of the inboard face (rnd/parts/encoder.py). The balancer torque (K 4.5 N·m) reaches the tube through
    the clamp friction and the studs in shear (≈ 73 N each)."""
    d = Pos(0, Y_TUBE_IN, 0) * Rot(90, 0, 0) * Cylinder(22, CRANK_T, align=MIN)          # y −55.3 … −59.3
    e = CRANK_EAR                                                                        # W33c: the ear round pin B at r 24
    zb = PIN_B[2]
    d += Pos(0, Y_TUBE_IN, zb) * Rot(90, 0, 0) * Cylinder(e["r"], e["t"], align=MIN)
    d += Pos(0, Y_TUBE_IN, (zb - 18.0) / 2) * Rot(90, 0, 0) * Box(2 * e["r"], abs(zb) - 18.0, e["t"], align=(Align.CENTER, Align.CENTER, Align.MIN))
    for a in _tie_angles():
        x, z = HUB_TIE["r"] * math.cos(a), HUB_TIE["r"] * math.sin(a)
        d -= Pos(x, Y_TUBE_IN, z) * Rot(90, 0, 0) * Cylinder(1.65, CRANK_T, align=MIN)  # M4 tapped through (Ø3.3 drill)
    d += Pos(PIN_B[0], Y_TUBE_IN - CRANK_T + 1.0, PIN_B[2]) * Rot(90, 0, 0) * Cylinder(3.0, Y_TUBE_IN - CRANK_T + 1.0 - (Y_BAL - 3.0), align=MIN)
    from .encoder import pitch_magnet_pocket
    return d - pitch_magnet_pocket()


# R17 port shroud (2026-11-28): the torso's shoulder port (upper.torso: a Ø100 cut through the side wall at world y
# 175…215, centred on the pitch axis) sits on the shell's rounded front corner (corner centre x = the pitch axis), and
# inside it only the ferrule's spigot (r 32, module y 2…12) and back taper (y 12…17) turn: an 18 mm annulus between
# the spigot and the port edge (r 50). The Ø12 probe went in there and reached everything in the torso: both pitch cans
# and motors, the 20T, the D26 idler roller and axle, pulley A (pinch.py: 14 of the 20 exposed drive parts). The spring
# ring now carries a static shroud about the pitch axis on its lip: a 2 mm tube r 43.1…45.1 from the lip to y 10 and a
# 2 mm end face r 34…45.1 (2 mm off the spigot, 2 mm short of the taper's inboard face at y 12). Port gap 4.9 mm
# (closed, R17 ≤ 8), and both sides are surfaces of revolution about the pitch axis, so pitching never changes a gap.
# Limits: r_out ≤ 45.1 keeps 1 mm to the shell's front corner (inner surface at x 46.1 just inboard of the cut), so the
# torso half-shell still slides off outboard over it; y ≤ 10 keeps it out of the V-band clamp's flank on the taper
# (the clamp is not drawn). Outboard-serviced fasteners: the 4 hub tie nuts (r 15.5) are inside r 34; the idler axle
# head (r 66.8), outer-wall M4 (r ≥ 136) and ear driver holes (r ≥ 103) are outside r 45.1. The pitch hub goes in
# through its bore before the arm (ferrule rim r 45.5 outboard of y 17). Pre-existing, not changed: the ring's own r 46.5
# reaches 0.4 mm into the shell's front corner just inboard of the port (0.5 mm³).
# W22a (2026-11-28): the drawn V-band's inboard lip (detach plane − 8.83 at r ≥ 41.7) turns with pitch 1.17 mm off the shroud's
# end face (R15 moving: target 2): y1 10 → 9 gives 2.17, the face now 3 mm short of the taper. With PIP_DETACH_FIT=outboard
# the shroud follows the ferrule out (y1 + DETACH_DY), so the port stays closed the same way.
PORT_SHROUD = dict(r_in=43.1, r_out=45.1, face_r_in=34.0, t=2.0, y1=9.0 + DETACH_DY)   # module frame (world y − 180 on the left arm)


def spring_ring() -> Part:
    """Pitch clock spring, static side (printed, screwed to the outer wall's outboard face): ring r 45–46.5 over the cavity
    SPR_Y, a lip r 30–46.5 on its outboard end, and on the lip the R17 port shroud (PORT_SHROUD: tube + end face round
    the ferrule spigot); the rotating hub is the pitch hub's r 25 sleeve."""
    r_in, r_out = PITCH_SPR
    y0, y1 = SPR_Y
    p = Pos(0, y0, 0) * _rot_y(Cylinder(r_out + 1.5, y1 - y0, align=MIN) - Cylinder(r_out, y1 - y0, align=MIN))
    p += Pos(0, y1, 0) * _rot_y(Cylinder(r_out + 1.5, 1.0, align=MIN) - Cylinder(30.0, 1.0, align=MIN))
    ps, ya = PORT_SHROUD, y1 + 1.0
    p += Pos(0, ya, 0) * _rot_y(Cylinder(ps["r_out"], ps["y1"] - ya, align=MIN) - Cylinder(ps["r_in"], ps["y1"] - ya, align=MIN))
    p += Pos(0, ps["y1"] - ps["t"], 0) * _rot_y(Cylinder(ps["r_out"], ps["t"], align=MIN) - Cylinder(ps["face_r_in"], ps["t"], align=MIN))
    w = PLUG["ring_win"]                                                                # W26a: ribbon window at the top (the torso run comes down into it)
    p -= Pos(0, (y0 + y1) / 2, r_out + 0.75) * Box(w[1], w[0], 4.0)
    return p


# D26: the inner wall's exit U-slot (belt_stage.wall_a_cuts_v4, cartridge_m.WALL_EXIT["pitch4"]: the pulley and stub drop
# out downward after 8.5 mm along the axis) cost the bracket half its stiffness (P2 rot 1.27 → 2.85 mrad, hand 1.0 → 2.3 mm).
# A printed key fills the slot below the stage hole and a 3 mm 6061 strap on the wall's inboard face ties it across the
# slot (2 × M4 into heat-set inserts in the wall either side + 2 into the key); both come off for a pitch swap.
# W37a (D20, rnd.integration: slot strap × can 65 mm³): the GIM8108-8 flange's −120° ear lobe (centre x −98, z −48.5, boss r
# 6.5) sits on the wall's inboard face right where the strap's top edge (z −51) and its −26 screw (x −96: head and washer
# 9.7 mm from the ear centre) were. The strap is notched round the lobe (`notch_clr` over the boss) and its −X screw moves
# out to −36 (washer r 4.5 + boss 6.5 + notch 1.0, 0.4 mm to spare), so the strap's −X end runs 7 mm further (`x`: 77 long, 6 mm edge
# distance); the notch leaves 9.0 mm of strap under the lobe. GIM6010: the same strap (its ears do not reach the notch).
SLOT_KEY = dict(clr=0.2, strap=(77.0, 14.0, 3.0), x=(-42.0, 35.0), z_strap=-58.0, screw_x=(-36.0, -8.0, 8.0, 26.0), notch_clr=1.0,
                screw="ISO 4762 M4 × 10 + ISO 7089 washer into heat-set inserts")


def slot_key() -> Part:
    """D26: printed key in the inner wall's exit slot (0.2 mm a side), from the stage hole to the wall's lower edge."""
    from .belt_stage import WALL_SLOT_HW, WALL_A_HOLE_R
    k = SLOT_KEY
    outline = Pos(_X0, W_IN, 10) * Rot(-90, 0, 0) * fillet(Box(_XS, _ZS, WALL_T).edges().filter_by(Axis.Z), 20)
    slot = _ST * (Rot(0, 0, 270) * Pos(0, 0, -6.0) * Box(300, 2 * (WALL_SLOT_HW - k["clr"]), 6.0, align=(Align.MIN, Align.CENTER, Align.MIN)))
    from .belt_stage import wall_a_cuts
    key = (outline & slot) - _ST * Pos(0, 0, -10) * Cylinder(WALL_A_HOLE_R + k["clr"], 20, align=MIN) - _ST * wall_a_cuts(MOT, EAR_SITE)   # + the lip counterbore
    for dx in k["screw_x"][1:3]:
        key -= Pos(-BELT_C + dx, W_IN - WALL_T / 2 - 0.01, k["z_strap"]) * Rot(-90, 0, 0) * Cylinder(2.8, 6.0, align=MIN)   # inserts
    return key


def slot_strap() -> Part:
    """D26: 3 mm 6061 strap across the exit slot on the inner wall's inboard face, 4 × Ø4.5."""
    k = SLOT_KEY
    L, H, t = k["strap"]
    (xa, xb) = k["x"]
    y0 = W_IN - WALL_T / 2
    s = Pos(-BELT_C + (xa + xb) / 2, y0 - t / 2, k["z_strap"]) * Box(xb - xa, t, H)
    for dx in k["screw_x"]:
        s -= Pos(-BELT_C + dx, y0, k["z_strap"]) * Rot(90, 0, 0) * Cylinder(2.25, 10, align=MIN)
    _, f = cm.nose_flange(MOT, EAR_SITE)                                                # W37a: notched round the flange ears' lobes
    for a in f["ang"]:
        s -= _ST * Pos(f["bolt_r"] * math.cos(math.radians(a)), f["bolt_r"] * math.sin(math.radians(a)), -1.0) * Cylinder(cm.ear_boss_r(EAR_SITE, a) + k["notch_clr"], f["t"] + 2.0, align=MIN)
    return s


def slot_key_fasteners():
    """[(label, head-top point, axis)] of the strap's 4 M4 in the module frame (heads on the strap, driven from inboard)."""
    k = SLOT_KEY
    y = W_IN - WALL_T / 2 - k["strap"][2] - 0.8 - 4.0
    return [(f"exit-slot strap M4 x {dx:+.0f}", (-BELT_C + dx, y, k["z_strap"]), (0.0, -1.0, 0.0)) for dx in k["screw_x"]]


def bracket() -> Part:
    """The assembled bracket (body + bolted outer wall + D26 exit-slot key and strap, treated as bonded: ESTIMATE, the
    real key works through its strap screws and the slot faces in contact) for the FEA and stiffness cases; the prints are
    bracket_body(), bracket_wall_out() and slot_key()."""
    return bracket_body() + bracket_wall_out() + slot_key() + slot_strap()


def pulley_a() -> Part:
    """M8: 608-2Z in a POM U-groove tyre (Ø28 × 8, cable centre r 12) on a Ø8 axle, centred on the cable plane, drawn at the
    nominal a (balancer.A_NOM: the a that gives params K at the nominal spring rate; W33c, was drawn at 48)."""
    from ..balancer import A_NOM
    pa = PULLEY_A
    return Pos(0, Y_BAL, A_NOM * 1000) * Rot(-90, 0, 0) * (Cylinder(pa["od"] / 2, pa["w"]) - Cylinder(pa["d"] / 2, pa["w"]))


def module(with_motor: bool = True):
    """(name, part, colour) list in the module frame. Stage frame (belt_stage.small_stage_v3): flange plane z = 0,
    cartridge +Z; mapped so stage +Z → world −Y, flange plane at Y_F, axis at x = −BELT_C."""
    from .belt_stage import small_stage_v4, bolted_cartridge
    from . import encoder as _enc
    out = [("bracket", bracket_body(), "white"), ("bracket_wall", bracket_wall_out(), "white"), ("shaft", pitch_shaft(), "orange"),
           ("pitch_hub", pitch_hub(), "orange"), ("pitch_hub_crank", crank() + _enc.pitch_magnet(), "steel"),   # M3: magnet bonded in the crank ("pitch_hub_collar", hub_clamp_ring(), "steel"),   # name: a "collar"/"hub" mate in rnd.spacing
           ("pulleyA", pulley_a(), "steel"),
           ("bracket_wall_spring_ring", spring_ring(), "dark"),   # screwed to the outer wall (a mate for rnd.spacing)
           ("bracket_slot_key", slot_key(), "white"), ("bracket_slot_strap", slot_strap(), "steel")]   # D26: exit-slot key + strap
    out += [(n, _ST * pp, c) for n, pp, c in small_stage_v4(20, MOT, idler())]       # D26: direct stage (stub on the motor, 6001 in the outer wall) + idler
    out += _enc.pitch_parts()                                                          # M3: AS5048A strip board ("enc_pcb")
    if with_motor:
        out += [(n, _ST * pp, c) for n, pp, c in bolted_cartridge(MOT, EAR_SITE)]
    return out


def masses(density=1.27):
    """D24/D19 roll-up (2026-11-27). The bolted cartridge's sleeve is counted here only by what it adds over the loop-10 can
    (nose, flange, rear cap); the motor is the actuator mass."""
    from .belt_stage import small_stage_v4, stub_metal_mass
    st = dict((n, p) for n, p, _ in small_stage_v4(20, MOT, idler()))
    # D26: the turned C45 stub (flange + shaft) and the idler (2 × 625 + printed roller + M5 axle) replace the Oldham drive
    # Astra #3 m7 (2026-11-28): the whole C45+QT integral pinion shaft (flange + neck + teeth + seat) from its CAD volume; the
    # v4 roll-up counted only the flange + 10 g (the keyed 20T and the Ø12 shaft were never in it)
    oldham = (stub_metal_mass(st) + st["idler_roller"].volume * 1.27e-3 * 0.7 + st["idler_axle"].volume * 7.85e-3
              + 2 * 4.0)   # g (625-2RS ≈ 4 g each)
    can_extra = (cm.can_bolted(MOT, EAR_SITE).volume + cm.can_cap_bolted(MOT).volume - cm.can().volume) * density * 0.8e-3
    m = {"bracket body + bolted outer wall (walls, web, cage)": bracket().volume / 1e6 * density * 0.6,
         f"pitch shaft + integral {P_TEETH}T + pitch hub (ferrule) + clock-spring ring": (pitch_shaft().volume + pitch_hub().volume + spring_ring().volume) / 1e6 * density * 0.7,
         "balancer crank (HUB_TIE crank_mat) + Ø6 pin B": crank().volume * HUB_TIE["crank_density"],
         "C1 hub tie: 4 × M4 10.9 studs + nuts + 8 crush sleeves (steel) + C45+QT clamp ring (Astra #3 m9)": (4 * 8.78 * hub_tie_length() + 4 * 100.0) * 7.85e-6
         + hub_clamp_ring().volume * 7.85e-6 + HUB_TIE["n"] * math.pi / 4 * (HUB_TIE["sleeve"][0] ** 2 - HUB_TIE["sleeve"][1] ** 2) * (Y_TUBE_END - Y_TUBE_IN + hub_print_under_ring()) * 7.85e-6,
         "D26 integral pinion shaft (C45+QT) + idler + can nose/flange/cap": (oldham + can_extra) / 1e3,
         "D26 exit-slot key (printed) + 6061 strap + 4 × M4": slot_key().volume / 1e6 * density * 0.8 + slot_strap().volume * 2.7e-6 + 0.004,
         "bearings 2×61808 + 2×61804 (ESTIMATE)": 0.056,
         "spring + cable + 2 × (608-2Z + POM tyre) + Ø8 axles (ESTIMATE; M8: was U604, 0.09)": 0.11,
         "V-band clamp, stainless 3\" (ESTIMATE)": 0.11,
         "screws: 3 × M4 ear bolts + nuts, 3 × M4 wall, inserts (ESTIMATE)": 0.010}
    return m


# ---------------------------------------------------------------------------------------------------------------------
# W26a fastener audit (rnd/fastener_audit.py, RND_PLAN §4 10(c)): what holds each part of this module. (part a, part b, kind,
# how) with fnmatch patterns on the robot part names without the l_/r_ prefix; a screw joint's "how" starts with its count
# per arm. "(not drawn)" = specified here, not yet in the CAD. The D26 cartridge rows are the same for every bolted stage.
def cartridge_joints(p, site, wall_a, wall_b):
    return [(f"{p}can", wall_a, "screw", f"4 × M4 × 12 + washers + nuts: D24 v2 flange ears (site {site})"),
            (f"{p}can_cap", f"{p}can", "screw", "2 × M3 × 10 into the sleeve lugs' heat-set inserts"),
            (f"{p}motor", f"{p}can_cap", "screw", "3 × M3 × 8 DIN 7984: rear cap → motor"),
            (f"{p}motor", f"{p}can", "captured", "motor in the can, clamped by its rear cap"),
            (f"{p}kx_hub_v2", f"{p}motor", "screw", "8 × M3 × 6 DIN 7984 + Loctite 243: drive stub → motor output (belt_stage.STUB)"),
            (f"{p}kx_hub_v2", f"{p}shaft_12", "fused", "the D26 drive stub (one C45 part, drawn as hub + shaft)"),
            (f"{p}shaft_12", f"{p}brg_B_6001", "press", "6001 inner race pressed on the stub"),
            (f"{p}brg_B_6001", f"{p}brg_B_bushing", "bond", "6001 bonded in its bushing (Loctite 638)"),
            (f"{p}brg_B_bushing", wall_b, "bond", "bushing bonded in wall B's Ø38.2 seat (D26)"),
            (f"{p}shaft_12", f"{p}al_pulley", "screw", "2 × M4 set screws on the stub's flat (20T, D26 stage)"),
            (f"{p}tension_ring", f"{p}can", "captured", "ring between the can nose and wall A (clamped by the ears)"),
            (f"{p}tension_ring", wall_a, "captured", "clamped by the flange ears")]


JOINTS = [
    ("sh_bracket_wall", "sh_bracket", "screw", "3 × M4 × 12 into heat-set inserts in the web's end (WEB_INSERTS_Z)"),
    ("sh_bracket_slot_strap", "sh_bracket", "screw", "4 × M4 × 10 + washers: 2 into the wall's inserts, 2 into the key's (SLOT_KEY)"),
    ("sh_bracket_slot_key", "sh_bracket_slot_strap", "screw", "the strap's 2 inner M4 (counted with the strap)"),
    ("sh_bracket_slot_key", "sh_bracket", "captured", "keyed in the inner wall's exit slot (0.2 mm), held by the strap"),
    ("sh_bracket_slot_key", "sh_can", "clear", "the key closes the slot under the can's stage hole; no load (swap: key and strap off)"),
    *cartridge_joints("sh_", "pitch4", "sh_bracket", "sh_bracket_wall"),
    ("sh_shaft", "sh_pitch_hub", "screw", "4 × M4 tie studs + nuts on the C45 ring (HUB_TIE: crank → tube → hub in compression; double-D drive)"),
    ("sh_shaft", "sh_pitch_hub_crank", "captured", "the crank is the hub ties' threaded end (studs Loctited in it; counted above)"),
    ("sh_shaft", "sh_bracket", "bearing", "61808 A in the inner wall (bearing not drawn); axially by the crank and the hub"),
    ("sh_pitch_hub", "sh_bracket_wall", "bearing", "61808 B in the outer wall (not drawn)"),
    ("sh_shaft", "sh_bracket_wall", "bearing", "through the outer wall's 61808 B (not drawn)"),
    ("sh_idler_axle", "sh_bracket_wall", "screw", "1 × M5 idler axle bolt, head on the outer wall, captive nut (D26)"),
    ("sh_idler_axle", "sh_bracket", "captured", "axle tip in the inner wall's blind slot"),
    ("sh_idler_roller", "sh_idler_axle", "bearing", "roller on its bearing"),
    ("sh_pulleyA", "sh_bracket", "captured", "608 on a Ø8 axle in the balancer fork's slot, axle between the cheeks (M8)"),
    ("sh_enc_pcb", "sh_bracket", "screw", "2 × M2 into the pitch post's pilots (encoder.py)"),
    ("sh_bracket_wall_spring_ring", "sh_bracket_wall", "clip", "W26a (D33): 3 bayonet lugs into the outer wall's spigot, twist-lock + a detent "
     "(was 'screwed to the outer wall', 3 × M3 ESTIMATE, not drawn); lugs not drawn"),
    ("sh_pitch_hub", "roll_ferrule_m", "clip", "V-band quick-release clamp (roll_vband_clamp) + 3 dowels at the detach plane"),
    ("sh_bracket", "carriage", "screw", "2 × M5 × 16 down through the shoulder tie's top flange into heat-set inserts in the carriage's top end; "
     "the tie's lip hooks under the carriage's foot (W26a, SHOULDER_TIE: the arm's wrench into the carriage)"),
    ("torso_shell", "sh_bracket", "screw", "4 × M4 × 12, 2 per half-shell, down through the torso top into the shoulder ties' bosses (W26a; counted once: torso)"),
    ("sh_bracket_wall_spring_ring", "torso_shell", "clear", "the R17 port shroud runs inside the shoulder port; the shell's front corner touches "
     "its ring (0.5 mm³, pre-existing, W22a note); no load"),
]
