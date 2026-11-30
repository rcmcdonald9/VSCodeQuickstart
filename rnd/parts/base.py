"""Base v0: 4 omni wheel modules ("+" layout, one wheel forward, axles radial), deck, skirt, battery bay, mast coupling, lidar.

Wheel module (same pattern as every joint): GIM cartridge (torque only) → KX74 wheel hub on a Ø40 shaft in 2 × 61808 in
the pod plates → wheel flange (6 × #10 on a 1.875" circle, AndyMark DuraOmni) → 6" omni wheel. Wheel loads never reach
the motor bearing. The cartridge points inward; the four cartridges leave a centre bay for the 6S battery (slides out
from the back). Deck and skirt are printed in quarters (each ≤ 256 mm).

W24b (2026-11-28, RND_PLAN §4 item 10a / §1 rule 7a: "the base has no fastener design"). Every base joint now has a real
fastener at a defined position and axis (fasteners() below; the CAD carries the holes, bosses, insert bores, nut pockets and
counterbores; rnd/assembly_seq.py base_fasteners() exports them for the build guide and probes the tool access;
fastener_loads() sizes them against the base load cases → docs/rnd/base_fasteners.md). Structure, bottom up:
- the **belly pan** (covers.base_frame, 3 mm, quarters split on the wheel axes) is the build plate: the pods stand on it
  (4 × M3 countersunk from below into inserts in the plate feet), so it no longer has to pass the pod plates;
- the **deck** (4 quarters joined on the bench, upside down, by M4 through-bolts in seam lugs) closes the top: pods,
  torque hangers, caster guides, ballast cradles and skirt tabs hang from it on screws driven from the deck top into
  inserts set from below (the screw pulls the insert into its own shoulder);
- the wheel train: hub bolted to the GIM output on the bench (4 × M3, output pattern ESTIMATE), shaft tied to the hub by
  4 × M4 from the wheel flange (inserts set from the hub's motor face), wheel on the flange (3 × M5 into inserts);
- the battery drops out of the bottom on its own tray (belly_4, 4 × M3 countersunk): the W24b service path (the rear
  wheel module still blocks the old "slides out the back" path).
"""
from __future__ import annotations

import math
import os

from build123d import Align, Axis, Box, Cylinder, Part, Plane, Pos, RegularPolygon, Rot, extrude, fillet

from ..params import BASELINE
from . import cartridge_m as cm
from .kx import KX74, collar, hub_pip as hub

MIN = (Align.CENTER, Align.CENTER, Align.MIN)
D = BASELINE
R_W = D.base.wheel_radius_pos * 1000          # 210
WHEEL_D, WHEEL_W = D.base.wheel_d * 1000, 46.0
Z_AX = WHEEL_D / 2                            # axle height 76 mm
R_SHELL = D.base.radius * 1000
Z0, Z1 = D.base.clearance * 1000, (D.base.clearance + D.base.height) * 1000
HUB_R = R_W - WHEEL_W / 2 - 48.0              # KX face radius (wheel inner face − hub/bearing stack) = 139
DECK_T = 6.0


# ---------------------------------------------------------------------------------------------------------------------
# W24b fastener geometry (sizes: ISO 4762 / 10642 / 7380 / DIN 7984 / ISO 4032 / DIN 562 nominal; heat-set insert bores are the
# usual maker figures, ESTIMATE until the insert datasheet is in hand)
BELLY_T = 3.0                                  # belly pan (covers.base_frame; was covers.WALL 2.2): a flush M3 countersunk head is 1.86 deep
CLR = {3: 3.4, 4: 4.5, 5: 5.5}                 # clearance holes
INS = {3: (4.0, 5.7), 4: (5.6, 8.1), 5: (6.4, 9.5)}   # heat-set insert bore Ø × depth (ESTIMATE)
HEAD = {3: (5.5, 3.0), 4: (7.0, 4.0), 5: (8.5, 5.0)}  # ISO 4762 head Ø, height
CSK = {3: (6.72, 1.86), 4: (8.96, 2.48)}       # ISO 10642 head Ø, height
NUT = {4: (7.0, 3.2), 5: (8.0, 4.7)}           # ISO 4032 across flats, height
ZC = KX74.gap + KX74.face_t + cm.NECK + cm.FLOOR + cm.MOTOR["h"]   # can floor (stage z) of the wheel cartridge
MOTOR_FACE = ZC - cm.FLOOR - cm.MOTOR["h"]     # GIM output face, stage z (world r 126.3)
POD_PLATES = (-18.0, -36.0)                    # stage z of the two bearing plates (each z0 … z0 + 8). W24b: 4 mm inboard (was −22 / −40)
POD_BRIDGE = dict(t=12.0, z_in=11.0)           # bridge under the deck: 12 thick (M5 insert from below), inboard to stage z 11 (world r 128)
POD_BOLTS = ((6.0, 34.0), (6.0, -34.0), (-23.0, 0.0))   # (stage z, y): inner pair at world r 133 (the tension row under the wheel's
#                                             outboard moment), one outer at r 162 (W25d: was a pair; the outer row only works for the reversed moment)
POD_FEET = ((-14.0, 32.5), (-32.0, -32.5))   # (stage z, y): plate-foot inserts over the belly (W25d: 1 per plate, one each side of the
#                                             belly's split on the wheel axis, was 4)
POD_RIB = dict(r=(HUB_R - POD_PLATES[0] + 0.3, HUB_R - (POD_PLATES[1] + 8.0) - 0.3), y=(25.5, 39.5), h=4.0)
#                                             W31b (W30a open item): a printed rib on the belly between the pod's two plates, at their legs
#                                             (|y| 25 … 40; world r 157.3 … 166.7, 0.3 mm play a side), 4 high: the pods-as-posts FEA puts the
#                                             pod's moment into the feet as a radial force (470 N at the threshold bump), which the 2 × M3 alone
#                                             (2 × 270 N bearing in the belly) would carry at 1.1×; the rib takes it in bearing on the legs
POD_FOOT_FEA = 470.0                           # N: the largest radial belly reaction on a pod's feet, fea_deck_posts.md (bump w0, W31b plate)
LINER_WALL = 2.0                               # W31b trim: the wheel-well liner's wall (covers.base_frame; was covers.WALL 2.2, the covers' ≥ 2 mm rule)
LINER_X = R_W - WHEEL_W / 2 - 6.0 - LINER_WALL  # world r of the wheel-well liner's inner wall (covers.base_frame: wheel + 6, LINER_WALL)
LINER_SCREWS = ((48.8, 32.0), (48.8, -32.0))   # (stage x, y) on the outer plate (world z 125): stand-off bosses out to the liner
#                                             (W25d: no screws: the liner is captured by these bosses, the skirt, the belly and the deck)
HUB = dict(r_fl=35.0, t_fl=8.0, r_boss=24.0, face=-9.0)          # hub: Ø70 × 8 flange on the GIM output, Ø48 boss to stage z −9 (world r 148)
SHAFT = dict(r=20.0, bore=10.0, fl_r=30.0, fl=(-48.0, -38.0))      # Ø40 tube (Ø20 bore) world r 148–177, Ø60 × 10 flange 177–187
# W25d (owner D33, 2026-11-29: "the fewer things I have to screw in, the easier it will be to assemble"): the wheel train keeps
# the W24b layout with half the screws, each margin recomputed in fastener_loads(): hub → output 4 → 2, shaft ties 4 → 2, wheel 6 → 3.
HUB_SCREWS = dict(r=cm.MOTOR["out_pcd"] / 2, ang=(22.5, 202.5), cb=6.5)   # 2 of the GIM's 8 output holes, 180° apart (PCD 34 ESTIMATE)
TIE = dict(r=16.0, ang=(67.5, 247.5), cb=(7.5, 4.2))   # 2 × M4 × 55: wheel flange → shaft wall → inserts in the hub flange
WHEEL_HOLES = dict(r=47.625 / 2, ang=(0.0, 60.0, 120.0, 180.0, 240.0, 300.0))   # the DuraOmni's 6 × #10 on 1.875"
WHEEL_BOLTS = dict(r=WHEEL_HOLES["r"], ang=(0.0, 120.0, 240.0))                 # 3 of them used (M5 × 55 into inserts in the flange)


def _T(ang):
    """Stage frame (KX face z = 0, cartridge +Z) → world: cartridge points radially inward at wheel angle `ang`."""
    return Rot(0, 0, ang) * Pos(HUB_R, 0, Z_AX) * Rot(0, -90, 0)


def _bore(pt, ax, r, depth, start=0.0):
    """Cylinder from start mm behind pt (along −ax, into the material) for depth mm; ax points out of the hole."""
    o = tuple(pt[i] - start * ax[i] for i in range(3))
    return Plane(origin=o, z_dir=tuple(-x for x in ax)).location * Cylinder(r, depth, align=MIN)


def _hexp(pt, ax, af, depth):
    """Hex nut pocket (across flats af) from pt into the material (−ax) for depth mm."""
    return Plane(origin=tuple(pt), z_dir=tuple(-x for x in ax)).location * extrude(RegularPolygon(af / math.sqrt(3), 6), amount=depth)


def _polar(r, a):
    return r * math.cos(math.radians(a)), r * math.sin(math.radians(a))


def omni_wheel() -> Part:
    """6" DuraOmni placeholder in the stage frame: wheel spans z = -48 … -94 (axis Z). W24b: 3 clearance holes for the
    M5 hub bolts on the wheel's 1.875" pattern (the real hub web is narrower than the rollers: ESTIMATE, bolt length set
    on the wheel in hand)."""
    w = Pos(0, 0, -48 - WHEEL_W) * (Cylinder(60, WHEEL_W, align=MIN) - Cylinder(15, WHEEL_W, align=MIN))
    for row, dz in ((0, -60), (1, -82)):
        for k in range(10):
            a = 2 * math.pi * (k + 0.5 * row) / 10
            w += Pos(66 * math.cos(a), 66 * math.sin(a), dz) * Rot(0, 0, math.degrees(a) + 90) * Rot(0, 90, 0) * Cylinder(10, 26)
    for a in WHEEL_HOLES["ang"]:
        x, y = _polar(WHEEL_HOLES["r"], a)
        w -= Pos(x, y, -48 - WHEEL_W) * Cylinder(CLR[5] / 2, WHEEL_W, align=MIN)
    return w


def wheel_shaft() -> Part:
    """Ø40 printed shaft through the pod's 2 × 61808 (W24b: Ø20 bore, 4 mm inboard with the plates) and the Ø60 × 10 wheel
    flange: 4 × M4 tie holes (counterbored at the flange face) through the wall to the hub, 3 × M5 inserts for the wheel
    (set from the flange face)."""
    sh = SHAFT
    z0, z1 = HUB["face"], sh["fl"][1]
    s = Pos(0, 0, z1) * (Cylinder(sh["r"], z0 - z1, align=MIN) - Cylinder(sh["bore"], z0 - z1, align=MIN))
    s += Pos(0, 0, sh["fl"][0]) * (Cylinder(sh["fl_r"], sh["fl"][1] - sh["fl"][0], align=MIN) - Cylinder(sh["bore"], sh["fl"][1] - sh["fl"][0], align=MIN))
    cut = []
    for a in TIE["ang"]:
        x, y = _polar(TIE["r"], a)
        cut += [Pos(x, y, sh["fl"][0]) * Cylinder(CLR[4] / 2, z0 - sh["fl"][0], align=MIN),
                Pos(x, y, sh["fl"][0]) * Cylinder(TIE["cb"][0] / 2, TIE["cb"][1], align=MIN)]
    for a in WHEEL_BOLTS["ang"]:
        x, y = _polar(WHEEL_BOLTS["r"], a)
        cut.append(Pos(x, y, sh["fl"][0]) * Cylinder(INS[5][0] / 2, INS[5][1], align=MIN))
    return s - cut


def wheel_hub() -> Part:
    """W24b wheel hub (replaces the KX74 socket placeholder; D17 "bolted"): a Ø70 × 8 flange on the GIM output (4 × M3 × 12
    through counterbores in the boss, on the bench) and a Ø48 boss that the shaft's inner end sits on; the 4 × M4 ties
    from the wheel flange thread into inserts set from the flange's motor face (each screw pulls its insert into the
    shoulder). Printed PETG-CF (ESTIMATE, as D17)."""
    h = HUB
    f0 = MOTOR_FACE - h["t_fl"]
    p = Pos(0, 0, f0) * Cylinder(h["r_fl"], h["t_fl"], align=MIN)
    p += Pos(0, 0, h["face"]) * Cylinder(h["r_boss"], f0 - h["face"], align=MIN)
    cut = []
    for a in HUB_SCREWS["ang"]:
        x, y = _polar(HUB_SCREWS["r"], a)
        cut += [Pos(x, y, h["face"]) * Cylinder(HUB_SCREWS["cb"] / 2, f0 - h["face"], align=MIN),
                Pos(x, y, f0) * Cylinder(CLR[3] / 2, h["t_fl"], align=MIN)]
    for a in TIE["ang"]:
        x, y = _polar(TIE["r"], a)
        cut += [Pos(x, y, MOTOR_FACE - INS[4][1]) * Cylinder(INS[4][0] / 2, INS[4][1], align=MIN),
                Pos(x, y, h["face"]) * Cylinder(CLR[4] / 2, MOTOR_FACE - h["face"], align=MIN)]
    return p - cut


def pod() -> Part:
    """Two bearing plates (61808 seats) + top bridge, in the stage frame (stage +x = world +z). W24b: the plates stand on
    the belly (feet with M3 inserts), the bridge is 12 mm and runs inboard over the hub to take 4 × M5 from the deck top
    (inserts set from below), and two bosses on the outer plate carry the wheel-well liner (M3 inserts)."""
    zlo, zhi = Z0 + BELLY_T - Z_AX, (Z1 - DECK_T) - Z_AX    # plates from the belly's top face to the deck underside
    p = None
    for z0 in POD_PLATES:
        pl = Pos((zlo + zhi) / 2, 0, z0) * Box(zhi - zlo, 80, 8, align=MIN)
        pl -= Pos(0, 0, z0) * Cylinder(26, 8, align=MIN)
        pl -= Pos(-40, 0, z0) * Box(22, 50, 8, align=MIN)                  # lightening below the seat
        p = pl if p is None else p + pl
    br = POD_BRIDGE
    zb0 = POD_PLATES[1]
    p += Pos(zhi - br["t"] / 2, 0, (zb0 + br["z_in"]) / 2) * Box(br["t"], 80, br["z_in"] - zb0)   # ties the plates under the deck
    xo = POD_PLATES[1]                                                    # outer plate's wheel-side face (stage z)
    lz = HUB_R - LINER_X                                                  # liner wall face (stage z, < xo)
    for sx, sy in LINER_SCREWS:
        p += Pos(sx, sy, lz) * Cylinder(4.5, xo - lz, align=MIN)
    cut = []
    for sz, sy in POD_BOLTS:                                              # deck M5: insert from the bridge underside, clearance above
        cut += [Pos(zhi - br["t"], sy, sz) * Rot(0, 90, 0) * Cylinder(INS[5][0] / 2, INS[5][1], align=MIN),
                Pos(zhi - br["t"], sy, sz) * Rot(0, 90, 0) * Cylinder(CLR[5] / 2, br["t"], align=MIN)]
    pl = HARNESS["pod_lead"]                                              # W25d (W24c B-LDR): lead hole + underside groove (world r, y of w0)
    cut.append(Pos(zhi - br["t"] - 0.5, 0.0, HUB_R - pl["r"]) * Rot(0, 90, 0) * Cylinder(pl["d"] / 2, br["t"] + 1.0, align=MIN))
    (r0, y0), (r1, y1) = pl["groove"]
    gl = math.hypot(r1 - r0, y1 - y0)
    ga = math.degrees(math.atan2((HUB_R - r1) - (HUB_R - r0), y1 - y0))       # box length (local y) along the lead, in the stage (y, z) plane (z = HUB_R − r)
    cut.append(Pos(zhi - br["t"] - 0.5, (y0 + y1) / 2, HUB_R - (r0 + r1) / 2) * Rot(ga, 0, 0)
               * Box(pl["gd"] + 0.5, gl, pl["gw"], align=(Align.MIN, Align.CENTER, Align.CENTER)))
    for sz, sy in POD_FEET:                                               # belly M3: insert up into each plate foot
        cut.append(Pos(zlo, sy, sz) * Rot(0, 90, 0) * Cylinder(INS[3][0] / 2, INS[3][1], align=MIN))
    return p - cut


def wheel_module(ang):
    T = _T(ang)
    zc = ZC
    return [(f"w{ang}_can", T * Pos(0, 0, zc) * Rot(180, 0, 0) * cm.can(), "white"),
            (f"w{ang}_motor", T * Pos(0, 0, zc) * Rot(180, 0, 0) * cm.motor_dummy(), "dark"),
            (f"w{ang}_hub", T * wheel_hub(), "dark"),          # W24b: bolted hub on the GIM output (was the KX74 socket placeholder)
            (f"w{ang}_shaft", T * wheel_shaft(), "orange"), (f"w{ang}_pod", T * pod(), "white"),
            (f"w{ang}_wheel", T * omni_wheel(), "dark"),
            (f"w{ang}_torque_hanger", T * torque_hanger_pose(zc), "white")]


HANGER = dict(t=12.0, x_out=103.0, bolt_x=97.0, bolt_y=16.0)   # W24b flange: 12 thick, out to world r 103, 2 × M5 at r 97 (y ±16)


def torque_hanger_pose(zc):
    """Wheel torque hanger in the stage frame: pin at (x 30, y 0) behind the can floor (z = zc … zc + 10); the flange screws
    under the deck (stage x = deck underside); the fork is open downward (stage −x), so the battery top stays clear.
    W24b: the flange is 12 mm (M5 inserts set from below) and runs out to world r 103, so its 2 × M5 at r 97 pass through
    the mast coupling's rear wall at the 180° wheel (two of the coupling's bolts hold that hanger; elsewhere M5 × 20 from
    the deck top). Built at the real cartridge stack (ZC) whatever zc the caller passes (the printability check passes 0)."""
    tp = cm.TORQUE_PIN
    reach = (Z1 - DECK_T) - Z_AX - tp["r"]
    h = cm.torque_hanger(reach, slot_in=4.0)
    hz = HANGER
    z_out, z_b = HUB_R - ZC - hz["x_out"], HUB_R - ZC - hz["bolt_x"]           # local z of the flange's outer end / the bolts
    h += Pos(reach - hz["t"], -24, z_out) * Box(hz["t"], 48, 9.0 - z_out, align=(Align.MIN, Align.MIN, Align.MIN))
    for y in (hz["bolt_y"], -hz["bolt_y"]):
        h -= Pos(reach - hz["t"], y, z_b) * Rot(0, 90, 0) * Cylinder(INS[5][0] / 2, INS[5][1], align=MIN)
        h -= Pos(reach - hz["t"], y, z_b) * Rot(0, 90, 0) * Cylinder(CLR[5] / 2, hz["t"], align=MIN)
    tb = HARNESS["hanger_tab"]                                                 # W25d (W24c): tie tab for the base ring trunk
    zl = lambda r: HUB_R - ZC - r                                              # world r → hanger-local z (at the real stack)
    xt0, xt1 = reach - (Z1 - DECK_T - tb["z"][0]), reach - (Z1 - DECK_T - tb["z"][1])
    h += Pos(xt0, -tb["w"] / 2, zl(tb["r"][1]) - 0.5) * Box(xt1 - xt0, tb["w"], zl(tb["r"][0]) - zl(tb["r"][1]) + 0.5, align=(Align.MIN, Align.MIN, Align.MIN))
    for sr, sy in tb["slots"]:
        h -= Pos((xt0 + xt1) / 2, sy, zl(sr)) * Box(xt1 - xt0 + 1, tb["slot"][1], tb["slot"][0])
    return Pos(tp["r"], 0, zc) * h


def _wheel_chord():
    """Half-chord of the 6" omni (rollers included, r 76.3) at the deck underside: the wheel's top pokes 3.5 mm into
    the deck. R17 (2026-11-27): the cut-out is the wheel's footprint + 3 mm a side (was 130 × 60: a Ø12 probe went
    from the wheel well up into the base interior and under the lift cover)."""
    r = omni_wheel().bounding_box().max.Y
    return math.sqrt(max(r * r - (Z1 - DECK_T - Z_AX) ** 2, 0.0))


def _rz(ang, x, y):
    c, s = math.cos(math.radians(ang)), math.sin(math.radians(ang))
    return x * c - y * s, x * s + y * c


def _az(x, y):
    return math.degrees(math.atan2(y, x)) % 360.0


def _in_quarter(q, x, y, lo=45.0):
    """Is (x, y) in the sector [90q + lo, 90q + lo + 90)?"""
    return (_az(x, y) - (90 * q + lo)) % 360.0 < 90.0


# W24b deck joints (world, mm). The deck is one bench sub-assembly: the four quarters are joined upside down by M4
# through-bolts in seam lugs (front seams; the rear seams are spliced by the mast coupling and the caster guides, the
# ballast hatches take the middle of those seams), then it goes on as one piece and everything below hangs from it.
SEAM = dict(az=(45.0, 315.0), r=(100.0, 150.0), t=8.0, L=30.0, z=(129.0, 149.0), gap=0.15, bolt_z=137.0)   # W25d: the r 45 pair is gone
#                                             (D33: 6 → 4 seam bolts, hand calc 2.1×, fea_deck.md; its lugs, r 30 … 60, also stood in the W24c
#                                             base-ring trunk at r 60, z 140)
COUPLING_BOLTS = ((-100.0, 38.0), (-100.0, -38.0), (-20.0, 38.0), (-20.0, -38.0))  # + the 180° hanger's two
COUPLING_BOSS = dict(r=6.0, z0=137.0)          # under-deck bosses for the coupling's M5 inserts (set from below)
CASTER_BOLTS = ((24.0, 12.0), (24.0, -12.0), (-24.0, 12.0), (-24.0, -12.0))   # guide block, local (radial, tangential): 2 each side of the seam
SQ_NUT = dict(s=7.0, t=2.2, z=136.0)           # DIN 562 M4 square nut in a side slot of the guide block (top at z 138.2)
SOLENOID_SCREWS = ((-34.0, 0.0, 100.0), (-34.0, 0.0, 120.0))   # 2 × M3 on the block's inboard face (pocket not drawn, ESTIMATE)
CRADLE = dict(y=(48.0, 59.5), t=8.0, screws_x=(-145.0, -122.0))   # cradle top flange under the deck, 2 × M3 (outboard of the mast coupling)
SKIRT_TABS = dict(az=(16.0, 36.0, 54.0, 74.0), az_bot=(28.0, 62.0), r=(236.0, 248.5), w=16.0, top=(143.0, 149.0), bot=(28.0, 34.0), screw_r=241.5,
                  peg=(2.5, 3.0))   # W25d: the 4 top tabs sit under the rim screws (one M3 clamps rim + deck + skirt); the 2 bottom tabs carry a
#                                     Ø5 × 3 printed peg into the belly (no screw)
CLIP = dict(az=(25.0, 65.0), z=60.0, r=(242.0, 248.5))   # bumper-ring clip screws (the clips come with the LED strip)
RIM_SCREWS = dict(az=SKIRT_TABS["az"], r=SKIRT_TABS["screw_r"])  # 2 per arc: the rim prints as 8 arcs (4 arcs would be 310 mm chords); W25d: they
#                                             pass the deck into the skirt's top tabs (the skirt-top screws are gone)
LIDAR = dict(c=(R_SHELL - 70, 0.0), r_body=28.0, ear_r=39.0, ear_w=11.0, t=3.0, screw_r=35.0, ang=(160.0, 75.0, -75.0))   # W25d: the rear ear
#                                             20° off the axis (it was at 180°, right on the W24c lidar-lead hole behind the lidar)
# W25d: the W24c harness mounting features (docs/rnd/harness.md "Harness as built", rnd/parts/harness_cad.py routes)
HARNESS = dict(
    deck_holes=(((-170.6, -60.0), 12.0, "lift pigtail grommet (B-LIFT)"), ((-205.0, 100.0), 10.0, "base e-stop lead (B-ESB)"),
                ((147.5, 0.0), 10.0, "lidar lead grommet behind the lidar (B-LDR; W24c: Ø8 at x 145.9, the lead lying on the deck top grazed its edge)")),
    hanger_tab=dict(r=(56.0, 73.3), w=15.0, z=(145.0, 149.0), slots=((61.0, 4.5), (61.0, -4.5)), slot=(4.5, 2.0)),   # tie points for the base ring (r 60, z 140)
    plug_pocket=dict(x=(-30.0, -10.0), y=22.0),       # coupling front wall: the upper plug half + the umbilical's exit (z Z1 … Z1 + 40)
    plug_flange=dict(y=30.0, t=2.0, rebate_y=31.0),   # W41a: the base plug's top flange, captured in a deck-top rebate under the socket's wall stubs
    ring_lead=dict(az=60.2, z=48.3, d=5.0),          # light-ring lead: Ø5 through the skirt, 2.5 mm into the ring's inner face
    lidar_exit=dict(x=(150.0, 162.0), w=8.0, h=6.0), # lidar lead notch at the base of its envelope, rear
    pod_lead=dict(r=143.0, d=10.0, groove=((141.0, -1.0), (124.0, 17.0)), gw=8.0, gd=4.0),   # w0: the lidar lead drops through the
    #                                             pod bridge under the deck hole and runs inboard in a groove on its underside (cut in all 4 pods)
)


def deck_sites():
    """{group: [(label, (x, y, z), axis)]}: screw head points on the deck top / under it (world), the heads' bearing faces."""
    S = {}
    S["pod"] = [(f"w{a} pod M5 r {HUB_R - sz:.0f} y {sy:+.0f}", (*_rz(a, HUB_R - sz, sy), Z1), (0, 0, 1)) for a in (0, 90, 180, 270) for sz, sy in POD_BOLTS]
    S["hanger"] = [(f"w{a} torque hanger M5 y {y:+.0f}", (*_rz(a, HANGER["bolt_x"], y), Z1 + (40.0 if a == 180 else 0.0)), (0, 0, 1))
                   for a in (0, 90, 180, 270) for y in (HANGER["bolt_y"], -HANGER["bolt_y"])]
    S["coupling"] = [(f"coupling M5 ({x:.0f}, {y:+.0f})", (x, y, Z1 + 40.0), (0, 0, 1)) for x, y in COUPLING_BOLTS]
    S["caster"] = []
    for az in CASTER_AZ:
        for lx, ly in CASTER_BOLTS:
            v = (_at(az) * Pos(lx, ly, Z1)).position
            S["caster"].append((f"caster {az:.0f} guide M4 ({lx:+.0f}, {ly:+.0f})", (v.X, v.Y, v.Z), (0, 0, 1)))
    S["cradle"] = [(f"ballast cradle {'l' if s > 0 else 'r'} M3 x {x:.0f}", (x, s * sum(CRADLE["y"]) / 2, Z1), (0, 0, 1)) for s in (1, -1) for x in CRADLE["screws_x"]]
    S["rim"] = [(f"rim + skirt {k} top tab M3 {90 * k + a:.0f}°", (*_polar(RIM_SCREWS["r"], 90 * k + a), Z1 + 8.0), (0, 0, 1)) for k in range(4) for a in RIM_SCREWS["az"]]
    cx, cy = LIDAR["c"]
    S["lidar"] = [(f"lidar ear M3 {a:+.0f}°", (cx + LIDAR["screw_r"] * math.cos(math.radians(a)), cy + LIDAR["screw_r"] * math.sin(math.radians(a)), Z1 + LIDAR["t"]), (0, 0, 1))
                  for a in LIDAR["ang"]]
    S["seam"] = []
    for a in SEAM["az"]:
        u = (math.cos(math.radians(a)), math.sin(math.radians(a)))
        n = (-u[1], u[0])
        o = SEAM["gap"] + SEAM["t"]
        for r in SEAM["r"]:
            S["seam"].append((f"deck seam {a:.0f}° r {r:.0f} M4", (u[0] * r + n[0] * o, u[1] * r + n[1] * o, SEAM["bolt_z"]), (n[0], n[1], 0.0)))
    return S


# W30a (2026-11-29): the A11 chassis plate. W25d's joined-deck FEA: the 6 mm PETG deck failed the mast case (29 MPa vs 12,
# 8.6 mm sag: the coupling's front bolts push the deck down ≈ 100 mm from the nearest pod). The $40 A11 line (3 mm 6061,
# laser-cut, in the BOM since loop 40 but dropped from the W24b CAD) becomes a plate in a 3 mm pocket on the deck's underside
# (z 149 … 152: the deck prints top face down, so the pocket is its last layers, no support), clamped by bolts that are already
# there: the 12 pod bolts, the 6 hanger bolts, the 4 coupling bolts (now tapped M5 in the plate: the 4 under-deck bosses and
# their inserts go) and the w180 hanger pair through the coupling, and the cradle screws. It ties the 4 quarters across all
# four seams and carries the mast moment to the pods. Every stack keeps its height (the plate replaces 3 mm of the deck), so
# no screw changes length except the coupling's (M5 × 60 into inserts → M5 × 50 into the plate). Fitted in step 3: laid on the
# pod bridges + hanger flanges, then the bench-joined deck is lowered over it (its pocket locates the plate).
CHASSIS = dict(t=3.0, clear=0.3, r_max=178.0, tap=4.2, density=2.70e-3, round=4.0,
               keep=(("box", -56.0, 0.0, 112.0, 120.0, 0.0),        # under the coupling (x −110 … −10, |y| ≤ 50): x −112 … 0, |y| ≤ 60
                     ("box", -25.0, 0.0, 70.0, 292.0, 0.0)),        # the band to the w90 / w270 pods' inner bolts (x −34, y ±133): x −60 … 10
               cut=(("rbox", -60.0, 0.0, 44.0, 44.0, 8.0),          # window under the mast foot (low stress: the coupling is rigid)
                    ("poly", ((-113.0, 41.0), (-113.0, 61.0), (-93.0, 61.0))),     # rear corners (low stress)
                    ("poly", ((-113.0, -41.0), (-93.0, -61.0), (-113.0, -61.0)))))
#                                             W30a iterations (mast case, fea_deck): v0 a 0.44 kg spider 9.8 / 80 MPa, 1.14 mm; v2 + a w180 arm
#                                             0.23 kg 10.8 / 115 MPa, 1.86 mm; v6 (this, before the trims) 0.20 kg 10.6 / 129 MPa, 1.96 mm; v7 + a w0 arm
#                                             0.27 kg 10.2 / 118 MPa, 1.38 mm (over the 10 kg base, D33)
#                                             keep: the plate's outline as a union of primitives (world mm): ("box", cx, cy, w, h, deg),
#                                             ("arm", azimuth, r0, r1, width), ("disc", cx, cy, r), ("poly", ((x, y), …)); then the keep-outs
#                                             (chassis_keepout) and the r_max circle trim it
CHASSIS_W30A = CHASSIS
# W31b (2026-11-29): the w0 arm. With W30a's plate the joined deck passed every case but the 15 mm threshold bump under w0 (pods-as-
# posts model 14.7 MPa vs 12: the w0 quarter was not on the plate). PIP_DECK_PLATE=full (default, the lead's recommendation) adds a
# w0 arm: a frame from the band to the w0 pod's two inner bolts (x 133, y ±34), through the w0 hanger's 2 bolts (x 97, y ±16), so it
# is clamped by 4 bolts that are already there (no fastener added); a window between band and hanger bolts, the tip open between
# the inner bolts (the lidar lead hole, the lidar's inserts and the w0 pod's outer bolt under the lidar stay clear). Paid for by
# the W31b base trims (the liners' wall, the hollow caster-guide blocks: docs/rnd/W31b_PROGRESS.md). PIP_DECK_PLATE=w30a keeps
# W30a's plate. (The rear corners are cut by 45° boxes here: build123d left zero-width slits in the outline when the triangles
# were cut after the arm's union, and gmsh rejected the plate.)
CHASSIS_FULL = dict(CHASSIS_W30A,
                    keep=CHASSIS_W30A["keep"] + (("arm", 0.0, -10.0, 141.0, 84.0),),   # the w0 arm: x −10 … 141, |y| ≤ 42
                    cut=(CHASSIS_W30A["cut"][0],
                         ("box", -117.142, 65.142, 40.0, 40.0, 45.0),   # rear corners (= W30a's triangles)
                         ("box", -117.142, -65.142, 40.0, 40.0, 45.0),
                         ("rbox", 53.0, 0.0, 70.0, 52.0, 8.0),          # arm window, band → hanger bolts: x 18 … 88, |y| ≤ 26
                         ("rbox", 128.0, 0.0, 44.0, 44.0, 6.0)))        # open tip between the inner pod bolts: x ≥ 106, |y| ≤ 22
DECK_PLATE = os.environ.get("PIP_DECK_PLATE", "full")
assert DECK_PLATE in ("full", "w30a"), "PIP_DECK_PLATE must be full | w30a"
CHASSIS = CHASSIS_FULL if DECK_PLATE == "full" else CHASSIS_W30A


def chassis_keepout():
    """2D regions the plate must stay out of (world mm): the front seams' lugs (printed with the deck, they hang from the pocket
    face), the ballast hatches, the plug pass-through, the lidar's inserts and lead hole, the lift-pigtail hole, the caster guides."""
    from build123d import Circle, Rectangle
    ko = []
    for a in SEAM["az"]:
        for r in SEAM["r"]:
            u = (math.cos(math.radians(a)), math.sin(math.radians(a)))
            ko.append(Pos(u[0] * r, u[1] * r) * Rot(0, 0, a) * Rectangle(SEAM["L"] + 4.0, 2 * (SEAM["gap"] + SEAM["t"]) + 3.0))
    for side in (1, -1):
        (x0, x1), (y0, y1), _ = BAL_X, BAL_Y, BAL_Z
        ko.append(Pos((x0 + x1) / 2, side * (y0 + y1) / 2) * Rectangle(x1 - x0 + 4.0, y1 - y0 + 4.0))
    ko.append(Pos(-20.0, 0.0) * Rectangle(26.0, 46.0))                                      # plug pass-through (22 × 42) + 2
    cx, cy = LIDAR["c"]
    ko.append(Pos(cx, cy) * Circle(LIDAR["screw_r"] + 6.0))                                   # lidar inserts (r 35) + its lead hole (x 147.5)
    for (x, y), d, _ in HARNESS["deck_holes"]:
        ko.append(Pos(x, y) * Circle(d / 2 + 4.0))
    for az in CASTER_AZ:
        p = (_at(az) * Pos(0, 0, 0)).position
        ko.append(Pos(p.X, p.Y) * Circle(TUBE_RO + 3.0))
    return ko


def chassis_outline(spec=None):
    """The plate's 2D outline (a build123d Sketch at z 0, world x / y), holes not cut."""
    from build123d import Circle, Polygon, Rectangle
    from build123d import RectangleRounded
    c = dict(CHASSIS, **(spec or {}))

    def prim(k):
        if k[0] == "box":
            return Pos(k[1], k[2]) * Rot(0, 0, k[5]) * Rectangle(k[3], k[4])
        if k[0] == "rbox":                                                       # ("rbox", cx, cy, w, h, corner r): lightening windows
            return Pos(k[1], k[2]) * RectangleRounded(k[3], k[4], k[5])
        if k[0] == "arm":
            _, az, r0, r1, w = k
            return Rot(0, 0, az) * Pos((r0 + r1) / 2, 0) * Rectangle(r1 - r0, w)
        if k[0] == "disc":
            return Pos(k[1], k[2]) * Circle(k[3])
        return Polygon(*k[1], align=None)
    f = None
    for k in c["keep"]:
        f = prim(k) if f is None else f + prim(k)
    for k in c.get("cut", ()):
        f -= prim(k)
    f &= Circle(c["r_max"])
    for k in chassis_keepout():
        f -= k
    if c.get("round", 0) > 0:                                                    # laser-cut corners rounded (the re-entrant ones are
        from build123d import Sketch, fillet as _fil                             # the plate's stress raisers)
        faces = []
        for fc in f.faces():
            try:
                fc = _fil([v for v in fc.vertices()], c["round"])
            except Exception:
                pass
            faces.append(fc)
        f = Sketch() + faces
    return f


def chassis_holes(spec=None):
    """[(x, y, Ø, what)] through the plate: every deck-top screw inside its outline (clearance; the coupling's 4 tapped M5)."""
    c = dict(CHASSIS, **(spec or {}))
    S = deck_sites()
    out = []
    for g, d in (("pod", CLR[5]), ("hanger", CLR[5]), ("cradle", CLR[3])):
        out += [(x, y, d, g) for lab, (x, y, z), ax in S[g]]
    out += [(x, y, c["tap"], "coupling (tapped M5)") for x, y in COUPLING_BOLTS]
    return out


def chassis_plate(spec=None) -> Part:
    """W30a: the A11 chassis plate (3 mm 6061-T6, laser-cut; 4 holes tapped M5) in the deck's underside pocket, z 149 … 152."""
    c = dict(CHASSIS, **(spec or {}))
    from build123d import Circle
    f = chassis_outline(spec)
    for x, y, d, _ in chassis_holes(spec):
        f -= Pos(x, y) * Circle(d / 2)
    return Pos(0, 0, Z1 - DECK_T) * extrude(f, c["t"])


def chassis_mass(spec=None):
    c = dict(CHASSIS, **(spec or {}))
    return chassis_plate(spec).volume * c["density"] / 1000


def _deck_features(q, plate=True):
    """(adds, cuts) for deck quarter q."""
    S = deck_sites()
    adds, cuts = [], []
    zt, zb = Z1, Z1 - DECK_T
    inq = lambda x, y: _in_quarter(q, x, y)
    for lab, (x, y, z), ax in S["pod"] + S["hanger"] + S["coupling"]:
        if inq(x, y):
            cuts.append(Pos(x, y, zb) * Cylinder(CLR[5] / 2, DECK_T, align=MIN))
    if not plate:                                                                # W24b: the coupling's inserts in bosses under the deck
        for x, y in COUPLING_BOLTS:                                              # (W30a: tapped into the chassis plate instead)
            if inq(x, y):
                b = COUPLING_BOSS
                adds.append(Pos(x, y, b["z0"]) * Cylinder(b["r"], zb - b["z0"], align=MIN))
                cuts += [Pos(x, y, b["z0"]) * Cylinder(INS[5][0] / 2, INS[5][1], align=MIN),
                         Pos(x, y, b["z0"]) * Cylinder(CLR[5] / 2, zt - b["z0"], align=MIN)]
    for lab, (x, y, z), ax in S["caster"]:
        if inq(x, y):
            cuts.append(Pos(x, y, zb) * Cylinder(CLR[4] / 2, DECK_T, align=MIN))
    for lab, (x, y, z), ax in S["cradle"]:
        if inq(x, y):
            cuts.append(Pos(x, y, zb) * Cylinder(CLR[3] / 2, DECK_T, align=MIN))
    for lab, (x, y, z), ax in S["rim"]:                                          # W25d: rim + deck + skirt top tab on one M3 (clearance here)
        if inq(x, y):
            cuts.append(Pos(x, y, zb) * Cylinder(CLR[3] / 2, DECK_T, align=MIN))
    for (x, y), d, _ in HARNESS["deck_holes"]:                                   # W25d: W24c harness leads through the deck
        if inq(x, y):
            cuts.append(Pos(x, y, zb) * Cylinder(d / 2, DECK_T, align=MIN))
    for lab, (x, y, z), ax in S["lidar"]:                                        # inserts set from the deck top
        if inq(x, y):
            cuts.append(Pos(x, y, zt - INS[3][1]) * Cylinder(INS[3][0] / 2, INS[3][1], align=MIN))
    for a in SEAM["az"]:                                                         # seam lugs: + n side quarter has the bolt head, − n the nut
        u = (math.cos(math.radians(a)), math.sin(math.radians(a)))
        n = (-u[1], u[0])
        for r in SEAM["r"]:
            for sgn in (1, -1):
                d = sgn * (SEAM["gap"] + SEAM["t"] / 2)
                cx, cy = u[0] * r + n[0] * d, u[1] * r + n[1] * d
                if not inq(cx, cy):
                    continue
                adds.append(Pos(cx, cy, SEAM["z"][0]) * Rot(0, 0, a) * Box(SEAM["L"], SEAM["t"], SEAM["z"][1] - SEAM["z"][0], align=MIN))
                o = sgn * (SEAM["gap"] + SEAM["t"])
                face = (u[0] * r + n[0] * o, u[1] * r + n[1] * o, SEAM["bolt_z"])
                ax = (sgn * n[0], sgn * n[1], 0.0)
                cuts.append(_bore(face, ax, CLR[4] / 2, SEAM["t"] + 0.5))
                if sgn < 0:
                    cuts.append(_hexp(face, ax, NUT[4][0], NUT[4][1]))
    return adds, cuts


def _grow(f, d):
    """2D outward offset (the pocket's clearance round the plate)."""
    from build123d import offset
    return offset(f, d)


def deck_quarter(q, plate=True, spec=None, pocket_grow=None) -> Part:
    """Quarter deck (printed top face down, ribbed infill), with cut-outs for the wheels. W24b: seam lugs (front seams),
    the coupling's insert bosses, and the holes, countersinks and inserts of every screw driven from the deck top.
    W30a: the 3 mm underside pocket for the chassis plate (plate=False: the W24b / W25d deck, bosses and no pocket)."""
    r = R_SHELL - 4
    p = Pos(0, 0, Z1 - DECK_T) * Cylinder(r, DECK_T, align=MIN)
    p &= Rot(0, 0, 90 * q + 45) * Pos(r / 2, r / 2, Z1 - DECK_T) * Box(r, r, DECK_T, align=MIN)      # one diagonal quadrant
    if plate:
        c = dict(CHASSIS, **(spec or {}))
        g = c["clear"] if pocket_grow is None else pocket_grow
        o = chassis_outline(spec)
        p -= Pos(0, 0, Z1 - DECK_T) * extrude(_grow(o, g) if g > 0 else o, c["t"])
    adds, cuts = _deck_features(q, plate)
    for a in adds:
        p += a
    for k in range(4):                                                               # wheel cut-outs (the wheels rise to z 152.5)
        cuts.append(Rot(0, 0, 90 * k) * Pos(R_W, 0, Z1 - DECK_T) * Box(WHEEL_W + 6, 2 * _wheel_chord() + 6, DECK_T, align=MIN))
    cuts.append(Pos(-60 + 40, 0, Z1 - 20) * Box(22, 42, 40, align=MIN))              # blind-mate plug pass-through
    pf = HARNESS["plug_flange"]                                                      # W41a: + the plug flange's 2 mm rebate (|y| ≤ 31)
    cuts.append(Pos(-60 + 40, 0, Z1 - pf["t"]) * Box(22, 2 * pf["rebate_y"], pf["t"] + 1, align=MIN))
    for side in (1, -1):                                                             # A10 v2: ballast hatches (they straddle the 135°/225° seams)
        cuts.append(_hatch(side))
    return p - cuts


def rim() -> Part:
    """Looks pass v2: rounded rim ring on the deck edge. W24b: prints as 8 arcs (split at the wheel gaps and at 45° + 90k;
    4 arcs would be 310 mm chords), 2 × M3 countersunk per arc into inserts in the deck top. Drawn as one ring."""
    from build123d import Cone, fillet as _f
    r = Pos(0, 0, Z1) * (Cylinder(R_SHELL + 2, 8, align=MIN) - Cylinder(R_SHELL - 14, 8, align=MIN))
    try:
        r = _f(r.edges().group_by(Axis.Z)[-1], 3.8)
    except ValueError:
        pass
    cuts = [Rot(0, 0, 90 * k) * Pos(R_W, 0, Z1 - 5) * Box(130, 60, 20, align=MIN) for k in range(4)]    # wheel cut-outs
    for lab, (x, y, z), ax in deck_sites()["rim"]:
        cuts += [Pos(x, y, Z1) * Cylinder(CLR[3] / 2, 8, align=MIN), Pos(x, y, z - CSK[3][1]) * Cone(CLR[3] / 2, CSK[3][0] / 2, CSK[3][1], align=MIN)]
    if DECK_COVER == "shell":                                                        # W31b: the deck cover's snap groove in the inner face
        g0, g1, gz0, gz1 = COVER["groove"]
        cuts.append(Pos(0, 0, gz0) * (Cylinder(g1, gz1 - gz0, align=MIN) - Cylinder(g0 - 1.0, gz1 - gz0, align=MIN)))
    return r - cuts


def skirt_quarter(q) -> Part:
    """W24b: inward tabs at the top and bottom, and two bosses for the bumper-ring clip screws (inserts from outside).
    W25d: 4 top tabs under the 4 rim screws of this quarter (each M3 × 20 countersunk clamps rim + deck + tab, into an insert set
    from below in the tab); 2 bottom tabs, each with a Ø5 × 3 printed peg down into the belly (located, no screw)."""
    s = Pos(0, 0, Z0) * (Cylinder(R_SHELL, Z1 - Z0 - DECK_T, align=MIN) - Cylinder(R_SHELL - 2, Z1 - Z0 - DECK_T, align=MIN))
    # loop 27: seams moved into the wheel windows (quarter q spans 90q … 90q + 90°), freeing the 45° azimuth for the dock pads
    s &= Rot(0, 0, 90 * q) * Pos(R_SHELL / 2 + 1, R_SHELL / 2 + 1, Z0) * Box(R_SHELL + 2, R_SHELL + 2, 200, align=MIN)
    t = SKIRT_TABS
    cuts = []
    tab = lambda az, z0, z1: Rot(0, 0, az) * Pos((t["r"][0] + t["r"][1]) / 2, 0, z0) * Box(t["r"][1] - t["r"][0], t["w"], z1 - z0, align=MIN)
    for a in t["az"]:
        az = 90 * q + a
        s += tab(az, *t["top"])
        x, y = _polar(t["screw_r"], az)
        cuts += [Pos(x, y, t["top"][0]) * Cylinder(INS[3][0] / 2, INS[3][1], align=MIN),          # top tab: insert from below
                 Pos(x, y, t["top"][0]) * Cylinder(CLR[3] / 2, t["top"][1] - t["top"][0], align=MIN)]
    for a in t["az_bot"]:
        az = 90 * q + a
        x, y = _polar(t["screw_r"], az)
        s += tab(az, *t["bot"]) + Pos(x, y, t["bot"][0] - t["peg"][1]) * Cylinder(t["peg"][0], t["peg"][1], align=MIN)   # peg into the belly
    for a in CLIP["az"]:
        az = 90 * q + a
        s += Rot(0, 0, az) * Pos(CLIP["r"][0], 0, CLIP["z"]) * Rot(0, 90, 0) * Cylinder(4.0, CLIP["r"][1] - CLIP["r"][0], align=MIN)
        cuts.append(Rot(0, 0, az) * Pos(R_SHELL - INS[3][1], 0, CLIP["z"]) * Rot(0, 90, 0) * Cylinder(INS[3][0] / 2, INS[3][1], align=MIN))
    for k in range(4):                                                               # wheel windows
        cuts.append(Rot(0, 0, 90 * k) * Pos(R_SHELL, 0, Z0 - 1) * Box(40, 140, 2 * (Z_AX + 62 - Z0) + 2))
    rl = HARNESS["ring_lead"]                                                        # W25d (W24c): light-ring lead through the skirt
    if _in_quarter(q, *_polar(R_SHELL, rl["az"]), lo=0.0):
        cuts.append(Rot(0, 0, rl["az"]) * Pos(R_SHELL - 6, 0, rl["z"]) * Rot(0, 90, 0) * Cylinder(rl["d"] / 2, 10, align=MIN))
    s = s - cuts
    if q == 0:
        s = s + dock_pad_carrier()
        for z, name in DOCK_PADS:
            w, h = (62, 13) if name != "ID" else (42, 11)
            s -= Rot(0, 0, DOCK_PAD_AZ) * Pos(R_SHELL - 0.5, 0, z) * Box(3, w, h)  # pads sit flush in the skirt
    return s


DOCK_PAD_AZ = 45.0              # azimuth of the docking contacts (rnd/dock_sim.py PAD_AZ), between the wheels at 0° and 90°
DOCK_PADS = ((60.0, "+"), (100.0, "−"), (40.0, "ID"))   # pad centre heights above the floor (match rnd/parts/dock.py)


def bumper_light() -> Part:
    """Light ring around the skirt. A12 (loop 40, review finding 13): it stood 4 mm proud at z 43–53 right across the dock
    pads (ID pad at 40, + at 60), so the dock's V faces would have hit the ring, not the pads. The ring now has a 30°
    gap centred on the pads."""
    r = Pos(0, 0, Z0 + 18) * (Cylinder(R_SHELL + 4, 10, align=MIN) - Cylinder(R_SHELL, 10, align=MIN))
    gap = Pos(R_SHELL, 0, Z0 + 13) * Box(2 * R_SHELL * math.sin(math.radians(15)) + 20, 2 * R_SHELL * math.sin(math.radians(15)), 20, align=(Align.CENTER, Align.CENTER, Align.MIN))
    rl = HARNESS["ring_lead"]                                                  # W25d (W24c): the strip's lead leaves the ring's inner face
    lead = Rot(0, 0, rl["az"]) * Pos(R_SHELL - 1, 0, rl["z"]) * Rot(0, 90, 0) * Cylinder(rl["d"] / 2, 3.5, align=MIN)
    return r - Rot(0, 0, DOCK_PAD_AZ) * gap - lead


def dock_pad_carrier() -> Part:
    """Loop 27: carrier inside the skirt at 45° for the docking contacts. Two brass pads 60 × 12 mm (+ at 60 mm, − at
    100 mm) and a 40 × 10 mm ID pad (40 mm) sit in 1.5 mm pockets, flush with the skirt; wires leave through Ø4 holes.
    Contact force is only the dock's leaf springs (~5 N each), so the 6 mm carrier is ample."""
    c = Pos(R_SHELL - 2 - 3, 0, 28) * Box(6, 84, 90, align=(Align.CENTER, Align.CENTER, Align.MIN))
    c &= Cylinder(R_SHELL - 1.0, 400)                                                # follow the skirt's inner curvature
    for z, name in DOCK_PADS:
        w, h = (62, 13) if name != "ID" else (42, 11)
        c -= Pos(R_SHELL - 1.5, 0, z) * Box(4, w, h)                               # pad pocket through the skirt wall
        c -= Pos(R_SHELL - 5, 0, z) * Rot(0, 90, 0) * Cylinder(2, 12)              # wire hole
    return Rot(0, 0, DOCK_PAD_AZ) * c


def battery():
    return Pos(0, 0, Z0 + 8) * Box(150, 75, 65, align=MIN)          # 6S 10 Ah pack envelope (ESTIMATE)


# ---------------------------------------------------------------------------------------------------------------------
# A10 v2 (2026-11-27, review finding 4; rnd/tip.py): D18b lockable casters, removable rear ballast, power board on the belly.
CASTER_R = D.base.caster_r * 1000              # 205: ball contact radius at the diagonals
CASTER_AZ = (45.0, 135.0, 225.0, 315.0)
# D26 cost-down (wave 11): the 2" ball transfer (≈ $45, and 0.54 kg of ball alone) → a printed PETG skid foot with a
# replaceable Ø19 PTFE glide pad: a 44° cone flank (PTFE tape on it) from the pad (r 9.5, z 2) to r 30 at z 22, so any
# step from ≈ 2 to 22 mm meets the flank, not a vertical face; then the Ø60 body up to the top plate (z 49, as before).
GLIDE_R, GLIDE_T = 9.5, 2.0                    # Ø19 self-adhesive PTFE furniture glide (contact), 2 mm
CUP_R, CUP_Z0, CUP_H = 30.0, 22.0, 27.0        # foot body: the flank ends at z 22, body to z 49
FLANK = math.degrees(math.atan((CUP_Z0 - GLIDE_T) / (CUP_R - GLIDE_R)))   # 44.3°: climb force ≈ tan(flank + atan μ) × the spring force
FLOAT = D.base.caster_float * 1000             # 22 mm free stroke when the lock is released
TUBE_RI, TUBE_RO = 32.0, 34.0                  # printed guide tube round the cup (2 mm a side: moving pair)
GUIDE_Z0 = CUP_Z0 + CUP_H + 4 + FLOAT + 3      # guide block bottom: the unit's top plate stops 3 mm under it at full float
ROD_Y, ROD_R, BORE_R = 20.0, 4.0, 5.5          # 2 × Ø8 steel guide rods (one carries the lock plate), Ø11 bores (bushings not drawn)
STEEL = 7.85e-3                                # g/mm³
BAL_X, BAL_Y, BAL_Z = (-151.0, -59.0), (63.5, 107.95), (31.0, 107.2)  # left block (the right one mirrors y); clears the 180° can, the
#                                             135° caster tube (r 34 at (−145, 145)) and the w90 can; lifts out through a deck hatch.
#                                             D26: one saw-cut 92 mm drop of 1-3/4 × 3" (44.45 × 76.2) A36 flat bar (was 7 laser-cut 1/4" plates
#                                             102 × 43 × 71): same 2.44 kg, 1.45 mm wider, 5.2 mm taller, 10 mm shorter


def _at(az):
    return Rot(0, 0, az) * Pos(CASTER_R, 0, 0)


def caster_unit(az, floated=False):
    """D18b v2 (D26): printed skid foot (PTFE glide + 44° flank + Ø60 body) on a steel top plate with two Ø8 guide rods, the
    5 N spring and the one-way rod lock (caulk-gun plate) acting on one rod. Deployed: the glide on the floor; floated:
    lifted FLOAT mm. W24b: the top plate is 36 × 48 (it was 56 × 20, drawn across the rods, and gave the foot screws no
    lever); the foot hangs on 4 × M4 × 12 from the plate top into inserts; the rods take an M4 × 10 each from below into
    their tapped ends (commercial tapped-end shafts; heads in the foot's top recesses, fitted before the foot)."""
    from build123d import Cone
    z = FLOAT if floated else 0.0
    zp = CUP_Z0 + CUP_H
    u = Cylinder(GLIDE_R, GLIDE_T, align=MIN)
    u += Pos(0, 0, GLIDE_T) * Cone(GLIDE_R, CUP_R, CUP_Z0 - GLIDE_T, align=MIN)
    u += Pos(0, 0, CUP_Z0) * Cylinder(CUP_R, CUP_H, align=MIN)
    u += Pos(0, 0, zp) * Box(*PLATE, 4, align=MIN)
    for s in (1, -1):
        u += Pos(0, s * ROD_Y, zp + 4) * Cylinder(ROD_R, (Z1 - DECK_T - 3 - FLOAT) - (zp + 4), align=MIN)
    cuts = []
    for x, y in FOOT_SCREWS:
        cuts += [Pos(x, y, zp) * Cylinder(CLR[4] / 2, 4, align=MIN), Pos(x, y, zp - INS[4][1]) * Cylinder(INS[4][0] / 2, INS[4][1], align=MIN)]
    return _at(az) * Pos(0, 0, z) * (u - cuts)


FOOT_SCREWS = ((0.0, 8.0), (0.0, -8.0))   # caster foot → top plate, 2 × M4 (local x, y; W25d: was 4 at (±12, ±8))
PLATE = (36.0, 48.0)             # caster top plate (local x, y): fits inside the Ø64 tube bore over the full float


def caster_guide(az):
    """Printed (PETG) guide hung from the deck: a tube round the cup down to the belly pan (closes the base to a finger)
    and a block with the two rod bores, the lock plate pocket and the 24 V pull solenoid (envelope). W24b: 4 × M4 × 20 from
    the deck top into DIN 562 square nuts in side slots (2 each side of the deck seam it straddles: it splices the
    quarters), 2 × M3 for the solenoid on the inboard face; the tube now stands on the belly."""
    zt = Z1 - DECK_T
    z_t0 = Z0 + BELLY_T
    g = Pos(0, 0, z_t0) * (Cylinder(TUBE_RO, GUIDE_Z0 - z_t0, align=MIN) - Cylinder(TUBE_RI, GUIDE_Z0 - z_t0, align=MIN))
    g += Pos(0, 0, GUIDE_Z0) * Cylinder(TUBE_RO, zt - GUIDE_Z0, align=MIN)
    cuts = [Pos(0, s * ROD_Y, GUIDE_Z0) * Cylinder(BORE_R, zt - GUIDE_Z0, align=MIN) for s in (1, -1)]
    q = SQ_NUT
    for lx, ly in CASTER_BOLTS:
        cuts.append(Pos(lx, ly, zt - 20) * Cylinder(CLR[4] / 2, 20, align=MIN))
        sx = 1 if lx > 0 else -1                                               # slot opens on the near face (outboard / inboard)
        x0, x1 = lx - sx * (q["s"] / 2 + 0.2), sx * (TUBE_RO + 1)
        cuts.append(Pos((x0 + x1) / 2, ly, q["z"] - 0.2) * Box(abs(x1 - x0), q["s"] + 0.4, q["t"] + 0.4, align=MIN))
    for x, y, z in SOLENOID_SCREWS:
        cuts.append(Pos(x, y, z) * Rot(0, 90, 0) * Cylinder(CLR[3] / 2, 8, align=MIN))
    if GUIDE_CAVITY:
        cuts.append(guide_cavity())
    return _at(az) * (g - cuts)


# W31b trim: the guide block's middle is hollow (it was a solid Ø68 × 70 printed block, 144 g sliced, at ≈ 1 MPa in the
# snag): a 3 mm outer wall (the tube carried on up), the two rod sleeves (3 mm round the Ø11 bores, the rods guided over the
# full 70 mm as before), a web from each sleeve to the wall, a pad on the inboard wall for the solenoid's 2 × M3; solid
# slabs top (z 127 … 149: the 4 bolts and square nuts) and bottom (z 78 … 85: the top plate's stop, the rods' lower bearing).
# The cavity is the lock plate's and the solenoid's pocket (W24b: "not drawn"); its lower end is a 45° cone, so the guide
# prints top face down (the bolting face on the bed) with no bridge or support.
GUIDE_CAVITY = dict(r=31.0, z=(85.0, 107.0, 127.0), r_cone=9.0, sleeve=8.5, web=4.0, pad=(-31.0, -25.0, 9.0))


def guide_cavity():
    """The guide block's cavity (local frame, before _at(az)): cylinder + 45° cone, minus sleeves, webs and the solenoid pad."""
    from build123d import Cone
    c = GUIDE_CAVITY
    z0, z1, z2 = c["z"]
    cav = Pos(0, 0, z1) * Cylinder(c["r"], z2 - z1, align=MIN) + Pos(0, 0, z0) * Cone(c["r_cone"], c["r"], z1 - z0, align=MIN)
    for s in (1, -1):
        cav -= Pos(0, s * ROD_Y, z0 - 1) * Cylinder(c["sleeve"], z2 - z0 + 2, align=MIN)
        y0 = ROD_Y + c["sleeve"] - 1.0
        cav -= Pos(0, s * (y0 + c["r"] + 1.0) / 2, z0 - 1) * Box(c["web"], c["r"] + 1.0 - y0, z2 - z0 + 2, align=MIN)
    x0, x1, hw = c["pad"]
    cav -= Pos((x0 + x1) / 2 - 0.5, 0, z0 - 1) * Box(x1 - x0 + 1.0, 2 * hw, z2 - z0 + 2, align=MIN)
    return cav


def caster_wells():
    """Cutters for the belly pan (covers.base_frame): the cup passes through it with 2 mm a side (a finger can't enter)."""
    return [_at(az) * Pos(0, 0, Z0 - 5) * Cylinder(TUBE_RI, 20, align=MIN) for az in CASTER_AZ]


def ballast(side=1):
    """Removable steel block (D26: a saw-cut drop of 1-3/4 × 3" A36 hot-rolled flat bar, ends deburred), rear sector; side +1 left, −1 right."""
    (x0, x1), (y0, y1), (z0, z1) = BAL_X, BAL_Y, BAL_Z
    y = (y0 + y1) / 2 * side
    return Pos((x0 + x1) / 2, y, z0) * Box(x1 - x0, y1 - y0, z1 - z0, align=MIN)


def ballast_kg():
    return 2 * ballast(1).volume * STEEL / 1000


def ballast_cradle(side=1):
    """Printed cradle: a 2.5 mm floor under the block, cantilevered from an inboard wall screwed to the deck underside.
    W24b: an 8 mm top flange on the wall (inboard of the hatch) takes 2 × M3 × 12 from the deck top (inserts from above), outboard of the mast coupling."""
    (x0, x1), (y0, y1), (z0, z1) = BAL_X, BAL_Y, BAL_Z
    zt = Z1 - DECK_T
    c = Pos((x0 + x1) / 2, side * (y0 - 1.0 + y1) / 2, z0 - 2.5) * Box(x1 - x0, y1 - y0 + 1.0, 2.5, align=MIN)   # W24b: the floor now meets the wall (it stood 1 mm off it)
    c += Pos((x0 + x1) / 2, side * (y0 - 2.5), z0 - 2.5) * Box(x1 - x0, 3.0, zt - (z0 - 2.5), align=MIN)
    f0, f1 = CRADLE["y"]
    c += Pos((x0 + x1) / 2, side * (f0 + f1) / 2, zt - CRADLE["t"]) * Box(x1 - x0, f1 - f0 + 0.5, CRADLE["t"], align=MIN)
    for x in CRADLE["screws_x"]:
        c -= Pos(x, side * (f0 + f1) / 2, zt - INS[3][1]) * Cylinder(INS[3][0] / 2, INS[3][1], align=MIN)
    return c


def _hatch(side=1, grow=0.0):
    (x0, x1), (y0, y1), _ = BAL_X, BAL_Y, BAL_Z
    y = (y0 + y1) / 2 * side
    return Pos((x0 + x1) / 2, y, Z1 - DECK_T) * Box(x1 - x0 + 1 + grow, y1 - y0 + 1 + grow, DECK_T, align=MIN)


def ballast_lid(side=1):
    """Printed hatch lid over each block (snap tabs not drawn): lift it, lift the block out by the webbing pull loop laid under it in the cradle (R3, no tools)."""
    return _hatch(side, -0.6)


# ---------------------------------------------------------------------------------------------------------------------
# W36c (2026-11-30): the W31a safety board pair in the base, replacing the 90 × 56 × 45 power_board placeholder (its 4
# PB_PADS / 2 PB_SCREWS), and the chassis power parts that were in no envelope. Spec: docs/rnd/safety_board_kicad.md
# "Envelope for the base engineer" (outlines from rnd/kicad_layouts.py, checked free by `python -m rnd.kicad_fit --check`).
# - POWER board (4 layers, 1.6 mm): the 315° L + the strip to the battery's −y side, underside z 34 on 6 mm printed belly
#   posts (M3 inserts, top z 34; bottom-side SMD ≤ 3 mm), parts to z 82 over the L (C1) and z 62 over the strip.
# - LOGIC board (2 layers): the L only, underside z 85 on 4 × M3 M-F hex spacers 49.4 mm (power top z 35.6 → 85), parts to
#   z 104 (the vertical JST-VH harness headers along its top edge).
# - 4 stacks (belly post → power board → spacer → logic board → M3 × 6) + 1 power-only post in the strip (M3 × 8).
# - The two boards are drawn as their slabs plus their tall parts (C1, the 14 lug studs, J6, J24–J27, J30 / J31, F4, the
#   logic headers) at the layout's positions, so the harness can be laid between them and every check sees them.
# - Chassis power parts (base engineer, ≤ 0.3 m from the studs): K1 in the rear-right cell (225° side of w270), F1 + R5 (+ the
#   pack's XT90 pair) on a printed bracket (W38a: in the rear-left cell, the mirror of K1's; the XT90 pair on the battery tray's +y wall), the
#   NH-50 clamp plate (R1–R3, R7 + TH1) on 3 printed posts above the electronics tray in the 45° sector.
# Sizes of the bought parts are ESTIMATES (datasheet drawings not in hand): see each constant.
PB_OUT = ((-54.0, -53.0), (46.0, -53.0), (46.0, -46.0), (174.0, -46.0), (174.0, -110.0), (108.0, -110.0), (108.0, -174.0),
          (46.0, -174.0), (46.0, -79.0), (-54.0, -79.0))            # power board outline (world x, y), the L + the strip
LB_OUT = ((46.0, -46.0), (174.0, -46.0), (174.0, -110.0), (108.0, -110.0), (108.0, -174.0), (46.0, -174.0))   # logic board
PCB_T = 1.6
PB_Z, LB_Z = 34.0, 85.0                         # board undersides
PB_TOP = PB_Z + PCB_T                           # 35.6
PB_PART_Z = (82.0, 62.0)                        # parts ceiling over the L / over the strip
LB_PART_Z = 104.0
PB_STACKS = ((50.5, -106.7), (170.5, -76.0), (104.5, -170.5), (49.5, -170.5))   # shared M3 stacks (world x, y)
PB_POST_ONLY = (-49.5, -66.0)                   # power-only post in the strip
PB_POSTS = PB_STACKS + (PB_POST_ONLY,)          # printed belly posts (covers.base_frame): Ø8, top z 34, M3 insert
PB_POST_R = 4.0
SPACER = dict(af=5.5, L=LB_Z - PB_TOP)          # M3 male-female hex spacer 49.4 mm (a 50 mm stock spacer puts the logic board at 85.6)
BAR_A = dict(x=(46.6, 167.7), y=(-51.6, -46.6), z=(36.0, 62.0))        # band A heatsink bar (insulated Al, on the TO-220 / TO-247 tabs)
BAR_Q6 = dict(x=(27.3, 37.8), y=(-58.6, -53.6), z=(36.0, 62.0))        # Q6's bar (strip)
# 10 AWG lug studs (M5 PEM-style press-in, ESTIMATE: Ø11 hex base 6 high, Ø5 × 12 thread) and the other tall power-board parts
PB_STUDS = dict(J2=(19.0, -72.0), J3=(85.0, -150.0), J4=(40.4, -72.0), J5=(78.0, -117.0), J10=(161.8, -86.0), J7=(100.3, -70.0),
                J8=(127.9, -70.0), J9=(155.5, -70.0), J22=(72.7, -68.0), J23=(-40.0, -66.5), J11=(102.5, -142.0), J12=(102.5, -153.0),
                J20=(-4.0, -68.0), J21=(-22.8, -70.0))
STUD = dict(base_d=11.0, base_h=6.0, d=5.0, h=12.0)
PB_C1 = dict(c=(140.0, -94.8), r=15.0, h=45.0)                          # 4.7 mF snap-in Ø30 × ≈ 45 (ESTIMATE): layout tl (178.5, 33.3)
PB_J6 = dict(c=(84.5, -102.7), s=(16.0, 10.0, 14.0))                    # pre-charge R5 terminal block (2-way, 5 mm pitch, ESTIMATE)
PB_F4 = dict(c=(-14.0, -57.0), s=(20.0, 7.0, 18.0))                     # F4 ATO holder (ESTIMATE)
PB_CASTER_J = [(64.4, y) for y in (-126.2, -136.2, -146.2, -156.2)]     # J24–J27 JST-VH 2-pin vertical (pins x 62.4 / 66.4)
VH2 = (10.0, 8.0, 13.0)                                                  # B2P-VH body ESTIMATE; ≈ 25 mm free above a mated plug
HDR26 = (40.6, 8.9, 9.0)                                                 # 2 × 13 box header, 2.54 mm
J30_C = (77.0, -167.5)                                                   # J30 (power) and J31 (logic) right above it
LB_HEADERS = dict(J13=((55.0, -52.0), 16.0), J14=((75.0, -54.0), 16.0), J15=((93.0, -54.0), 16.0), J16=((108.5, -52.0), 10.0),
                  J17=((120.0, -52.0), 10.0), J18=((137.0, -51.0), 20.0))   # logic top edge: (centre, width along x); 10 deep, 17 high
LB_HDR_H = LB_PART_Z - (LB_Z + PCB_T)
RIBBON = dict(w=33.0, t=1.2, y_out=-175.4, z_lo=70.0, z_hi=106.0, idc=(42.0, 9.0, 7.0))   # 26-way 1.27 mm, folded over the leg's edge


def _prism(pts, z0, h):
    from build123d import Polygon
    p = extrude(Polygon(*pts, align=None), amount=h)
    if p.bounding_box().min.Z < -1e-6:                         # a clockwise outline extrudes down
        p = Pos(0, 0, h) * p
    return Pos(0, 0, z0) * p


def _box(x, y, z):
    """axis box from (x0, x1), (y0, y1), (z0, z1)"""
    return Pos((x[0] + x[1]) / 2, (y[0] + y[1]) / 2, z[0]) * Box(x[1] - x[0], y[1] - y[0], z[1] - z[0], align=MIN)


def power_board() -> Part:
    """W31a power board (4 layers, 2 oz outer): the L + strip slab with its 5 Ø3.2 mounting holes, and its tall parts: C1, the
    14 lug studs, J6, F4's holder, J24–J27 (caster solenoids, under the logic board: plugged before it goes on) and J30."""
    p = _prism(PB_OUT, PB_Z, PCB_T)
    p -= [Pos(x, y, PB_Z) * Cylinder(1.6, PCB_T, align=MIN) for x, y in PB_POSTS]
    p += Pos(*PB_C1["c"], PB_TOP) * Cylinder(PB_C1["r"], PB_C1["h"], align=MIN)
    for x, y in PB_STUDS.values():
        p += Pos(x, y, PB_TOP) * extrude(RegularPolygon(STUD["base_d"] / math.sqrt(3), 6), amount=STUD["base_h"])
        p += Pos(x, y, PB_TOP + STUD["base_h"]) * Cylinder(STUD["d"] / 2, STUD["h"], align=MIN)
    for c, s in ((PB_J6["c"], PB_J6["s"]), (PB_F4["c"], PB_F4["s"])):
        p += Pos(c[0], c[1], PB_TOP) * Box(*s, align=MIN)
    for x, y in PB_CASTER_J:
        p += Pos(x, y, PB_TOP) * Box(*VH2, align=MIN)
    p += Pos(*J30_C, PB_TOP) * Box(*HDR26, align=MIN)
    return p


def power_board_bars():
    return [("power_board_bar_a", _box(BAR_A["x"], BAR_A["y"], BAR_A["z"])), ("power_board_bar_q6", _box(BAR_Q6["x"], BAR_Q6["y"], BAR_Q6["z"]))]


def logic_board() -> Part:
    """W31a logic board (2 layers): the L slab with the 4 stack holes, the harness headers along its top edge (J13 K1 coil / aux,
    J14 / J15 mushrooms, J16 ARM, J17 TH1, J18 Pi; vertical JST-VH ≈ 17 mm) and J31 right above the power board's J30."""
    p = _prism(LB_OUT, LB_Z, PCB_T)
    p -= [Pos(x, y, LB_Z) * Cylinder(1.6, PCB_T, align=MIN) for x, y in PB_STACKS]
    for (x, y), w in LB_HEADERS.values():
        p += Pos(x, y, LB_Z + PCB_T) * Box(w, 10.0, LB_HDR_H, align=MIN)
    p += Pos(*J30_C, LB_Z + PCB_T) * Box(*HDR26, align=MIN)
    return p


def board_spacer(x, y) -> Part:
    """M3 male-female hex spacer, 5.5 AF × 49.4 (its male end through the power board into the belly post's insert)."""
    return Pos(x, y, PB_TOP) * extrude(RegularPolygon(SPACER["af"] / math.sqrt(3), 6), amount=SPACER["L"])


def ribbon(piece="all") -> Part:
    """J30 → J31: 26-way 1.27 mm ribbon with an IDC socket on each header, up from J30, out over the leg's bottom edge
    (y −174) and back in to J31 from above (≈ 90 mm). W38a: drawn as two pieces as it is fitted: "low" (the J30 socket, out under
    the logic board's place and up past the leg's edge: plugged before the logic board goes on) and "top" (folded over the
    edge onto J31 once the board is on); "all" = both."""
    r = RIBBON
    w, t = r["w"], r["t"]
    x0, x1 = J30_C[0] - w / 2, J30_C[0] + w / 2
    ys = J30_C[1]
    i0, i1 = PB_TOP + HDR26[2], LB_Z + PCB_T + HDR26[2]
    yo = r["y_out"]
    lo = Pos(J30_C[0], ys, i0) * Box(*r["idc"], align=MIN)
    lo += _box((x0, x1), (ys - t / 2, ys + t / 2), (i0 + r["idc"][2], r["z_lo"] + t))                # up out of the J30 socket
    lo += _box((x0, x1), (yo - t / 2, ys + t / 2), (r["z_lo"], r["z_lo"] + t))                        # out under the logic board
    lo += _box((x0, x1), (yo - t / 2, yo + t / 2), (r["z_lo"], r["z_hi"] - t))                        # up past the leg's edge
    top = Pos(J30_C[0], ys, i1) * Box(*r["idc"], align=MIN)
    top += _box((x0, x1), (yo - t / 2, ys + t / 2), (r["z_hi"] - t, r["z_hi"]))                       # back in over the board
    top += _box((x0, x1), (ys - t / 2, ys + t / 2), (i1 + r["idc"][2], r["z_hi"]))                    # down into the J31 socket
    return lo if piece == "low" else top if piece == "top" else lo + top


# Chassis power parts (ESTIMATE sizes; leads 10 AWG to the studs above)
K1 = dict(c=(-76.0, -142.0), flange=(64.0, 48.0, 4.0), body=(48.0, 48.0, 58.0), z0=Z0 + BELLY_T + 9.0, boss=(10.0, 9.0),
          studs=((-12.0, 0.0), (12.0, 0.0)), stud=(12.0, 6.0, 5.0, 10.0), feet=((-28.0, 0.0), (28.0, 0.0)))
# TE Kilovac ALEV100 (electrical.py CONTACTOR): ≈ 52 × 48 × 58 body on a 64 × 48 × 4 flange, 2 × M5 power studs on top (VIN, VBUS),
# the coil / aux as flying leads (to J13 on the logic board), 2 mounting feet (M4) — ESTIMATE (no drawing in hand), 0.32 kg
# (params power_board_mass note). On 2 printed belly bosses (Ø10 × 9, M4 inserts) in the rear-right cell: x −112 … −48, y −176 … −112, free to the deck.
K1_MASS = 0.32
NH50 = dict(body=(49.2, 46.8, 26.2), L=70.6, term=(6.0, 1.0), holes=(39.7, 36.5))
# Vishay Dale NH-50 / RH-50 housing ≈ 49 (terminal axis) × 47 × 26, 70.6 over the solder terminals (Vishay doc 30201: the 2.781"
# figure, letter unconfirmed), 4 Ø3.2 mounting holes, 2 of them used (diagonal, D33); ≈ 45 g each — ESTIMATE
NH50_MASS = 0.045
CLAMP = dict(t=4.0, az=45.0, u=(128.0, 222.0), v=(36.3, 40.3), z=(Z0 + BELLY_T, 108.0), foot=24.0, density=2.70e-3,
             res=dict(R1=(149.4, -1), R2=(198.6, -1), R3=(149.4, 1), R7=(198.6, 1)), res_z=47.0,
             screws=(138.0, 210.0), th1=(134.0, 78.0), notch=40.0)
# W38a: everything 4 mm outward (u 124 → 128): lowered from above, R1's / R3's outer bottom corner (u 122, |v| 66.5) and the foot's inner
# corner passed under the w0 / w90 pod bridge (|y| ≤ 40 at r ≥ 128) by 0.76 mm; now 2.5 mm outside it
# The clamp's NH-50s on two vertical 6061 angle plates (4 mm web + 24 mm foot) either side of the electronics tray in the 45°
# sector (local u radial 124–218, the web at |v| 36–40 just outside the tray's ±35, the resistors standing on its outer face
# (terminal axis vertical) toward the w0 pod (plate A: R1, R2 + TH1 on its inner face) and the w90 pod (plate B: R3, R7)). The
# base node's plug columns (NODE_ROW, |v| ≤ 14) stay open. Each plate stands on the belly on its foot: 2 × M4 × 8 countersunk
# from below into tapped holes in the foot (no insert); the resistors (2 × M3 each) and TH1 (2 × M3) go into tapped holes in
# the web on the bench. (A single horizontal plate over the tray was tried first: it covered the node's plug columns.)
TH1 = dict(r=8.0, h=10.0, ear=(28.0, 8.0, 1.0), screws=12.0)
BRACKET = dict(x=(-105.0, -46.0), y=(115.0, 176.0), floor=6.0, wall=(-52.0, -46.0), wall_y=(115.0, 168.0), wall_h=Z0 + BELLY_T + 74.0,
               screws=((-70.0, 121.0), (-66.0, 172.0)))
# W38a: the printed bracket moves to the REAR-LEFT CELL (x −105 … −46, y 115–176, the mirror of K1's cell: between the w90 pod / can
# (|x| ≤ 43.3), the left ballast cradle (y ≤ 108), the 135° caster guide and the w90 liner). In W36c's left strip (y 56–82) it lay in
# the w90 cartridge's slide-in path and crowded the XT90 / BMS / base-node finger room. F1's MIDI holder lies along y on the
# bracket's floor (input stud at the front, y 128.5: the pack's XT90 chassis half and the dock lead; output stud at the back → J2),
# R5 (RH-50) stands on the 6 mm wall along the cell's +x side (terminal axis vertical, its flange on the wall's −x face, 2 × M3 × 10
# from the resistor side into the wall's inserts, bench). The bracket: 2 × M3 × 8 countersunk from below through the belly into
# inserts in its floor (as the pods). R5's terminals → J6 ≈ 0.29 m straight (the 0.3 m rule); F1 → J2 ≈ 0.25 m.
F1 = dict(c=(-92.5, 145.5), base=(25.0, 58.0, 22.0), studs=((0.0, -17.0), (0.0, 17.0)), stud=(5.0, 12.0), screws=((0.0, -26.0), (0.0, 26.0)))
# 60 A MIDI bolt-down fuse in its holder (Littelfuse 498 class, electrical.py MAIN_FUSE): ≈ 58 × 25 × 22 + 2 × M5 studs, 2 × M3 — ESTIMATE
R5 = dict(c=(-65.1, 141.4), z0=50.0)             # RH-50 standing: body x −78.2 … −52 (26.2 off the wall), y c ± 23.4, z z0 … z0 + 49.2
XT90 = dict(face=-14.0, y=58.0, z=55.0, s=(39.0, 21.5, 10.8))   # its finger room clears the tray wall's top edge and runs under the BMS drop's
# W38a: the mated XT90 pair is no longer on the bracket: it lies flat along x over the battery tray's +y wall (belly_4, top z 48) beside
# the pack's +y face (mating face x −14, axis y 58, z 55), outside the pack but at the bay's edge, so battery service (base on its
# side, tray lowered) unplugs it right at the opening. The pack half (B-BAT, x −14 … 25) plugs in toward −x into the chassis half
# (x −53 … −14), whose 10 AWG leads run back along x −52 to F1's input stud (+) and to J3 (−); both halves are drawn by the harness
# (rnd/parts/harness_cad.py B-BAT, rnd/harness.py XT90 39 × 21.5 × 10.8).


def _nh50(cx, cy, z0, axis="y", flip=False) -> Part:
    """NH-50 / RH-50 housing (base flange side at z0, body up; flip = hung under a plate: body down from z0) + 2 solder terminals."""
    bx, by, bh = NH50["body"]
    tw, tt = NH50["term"]
    L = NH50["L"]
    zb = z0 - bh if flip else z0
    if axis == "y":
        p = Pos(cx, cy, zb) * Box(by, bx, bh, align=MIN)
        for s in (1, -1):
            p += Pos(cx, cy + s * (bx / 2 + (L - bx) / 4), zb + bh / 2) * Box(tw, (L - bx) / 2, tt)
    else:
        p = Pos(cx, cy, zb) * Box(bx, by, bh, align=MIN)
        for s in (1, -1):
            p += Pos(cx + s * (bx / 2 + (L - bx) / 4), cy, zb + bh / 2) * Box((L - bx) / 2, tw, tt)
    return p


def k1_contactor() -> Part:
    k = K1
    cx, cy = k["c"]
    fx, fy, ft = k["flange"]
    bx, by, bh = k["body"]
    p = Pos(cx, cy, k["z0"]) * Box(fx, fy, ft, align=MIN)
    p += Pos(cx, cy, k["z0"] + ft) * Box(bx, by, bh, align=MIN)
    sd, sh, d, h = k["stud"]
    zt = k["z0"] + ft + bh
    for sx, sy in k["studs"]:
        p += Pos(cx + sx, cy + sy, zt) * Cylinder(sd / 2, sh, align=MIN) + Pos(cx + sx, cy + sy, zt + sh) * Cylinder(d / 2, h, align=MIN)
    p -= [Pos(cx + x, cy + y, k["z0"]) * Cylinder(CLR[4] / 2, ft, align=MIN) for x, y in k["feet"]]
    return p


def _clamp_local(side):
    """side −1: plate A (toward w0), +1: plate B (toward w90); in the az-45 frame (x = u radial, y = v tangential)"""
    c = CLAMP
    (u0, u1), (v0, v1), (z0, z1) = c["u"], c["v"], c["z"]
    s = side
    web = _box((u0, u1), (s * v0, s * v1) if s > 0 else (s * v1, s * v0), (z0, z1))
    vf = (v1, v1 + c["foot"])
    foot = _box((u0, u1), (s * vf[0], s * vf[1]) if s > 0 else (-vf[1], -vf[0]), (z0, z0 + c["t"]))
    p = web + foot
    rr = CASTER_R - c["notch"]                                                  # relief over the caster guide's belly ring (r 36.5)
    p -= _box((rr, u1 + 1.0), (s * v0 - 0.5, s * v1 + 0.5) if s > 0 else (s * v1 - 0.5, s * v0 + 0.5), (z0, z0 + 5.0))
    for u in c["screws"]:
        p -= Pos(u, s * (v1 + c["foot"] / 2), z0) * Cylinder(3.3 / 2, c["t"], align=MIN)      # M4 tapped
    return p


def clamp_plate(side=-1) -> Part:
    return Rot(0, 0, CLAMP["az"]) * _clamp_local(side)


def clamp_parts():
    """the two clamp plates with their NH-50s and TH1 (bench sub-assemblies)"""
    c = CLAMP
    R = Rot(0, 0, c["az"])
    bx, by, bh = NH50["body"]
    L = NH50["L"]
    tw, tt = NH50["term"]
    out = [("power_clamp_a", clamp_plate(-1), "grey"), ("power_clamp_b", clamp_plate(1), "grey")]
    v1 = c["v"][1]
    for ref, (u, s) in c["res"].items():
        vc = s * (v1 + bh / 2)
        p = Pos(u, vc, c["res_z"]) * Box(by, bh, bx, align=MIN)                               # 46.8 along u, 26.2 out, 49.2 up
        for k in (0, 1):
            zt = c["res_z"] - (L - bx) / 2 if k == 0 else c["res_z"] + bx
            p += Pos(u, vc, zt) * Box(tw, tt, (L - bx) / 2, align=MIN)
        out.append((f"power_clamp_{ref.lower()}", R * p, "dark"))
    tu, tz = c["th1"]
    v0 = c["v"][0]
    th = Pos(tu, -(v0 - TH1["h"] / 2), tz) * Rot(90, 0, 0) * Cylinder(TH1["r"], TH1["h"])
    th += Pos(tu, -(v0 - TH1["ear"][2] / 2), tz) * Box(TH1["ear"][0], TH1["ear"][2], TH1["ear"][1])
    out.append(("power_clamp_th1", R * th, "dark"))
    return out


def power_bracket() -> Part:
    """W38a: printed bracket in the rear-left cell: a 6 mm floor (F1's holder, 2 inserts) and R5's wall along the cell's +x side."""
    b = BRACKET
    zf = Z0 + BELLY_T
    p = _box(b["x"], b["y"], (zf, zf + b["floor"]))
    p += _box(b["wall"], b["wall_y"], (zf, b["wall_h"]))                   # R5's wall
    cx, cy = F1["c"]
    for sx, sy in F1["screws"]:
        p -= Pos(cx + sx, cy + sy, zf + b["floor"] - INS[3][1]) * Cylinder(INS[3][0] / 2, INS[3][1], align=MIN)
    for x, y in b["screws"]:
        p -= Pos(x, y, zf) * Cylinder(INS[3][0] / 2, INS[3][1], align=MIN)
    for y, z in _r5_holes():                                                   # R5's 2 inserts (diagonal of its 4 flange holes), from the wall's −x face
        p -= Pos(b["wall"][0], y, z) * Rot(0, 90, 0) * Cylinder(INS[3][0] / 2, INS[3][1], align=MIN)
    return p


def _r5_holes():
    """(y, z) of R5's 2 used flange holes: 39.7 along the terminal axis (z) × 36.5 across (y), diagonal"""
    bx, by, _ = NH50["body"]
    return [(R5["c"][1] + s * NH50["holes"][1] / 2, R5["z0"] + bx / 2 + s * NH50["holes"][0] / 2) for s in (1, -1)]


def f1_fuse() -> Part:
    cx, cy = F1["c"]
    bx, by, bh = F1["base"]
    z0 = Z0 + BELLY_T + BRACKET["floor"]
    p = Pos(cx, cy, z0) * Box(bx, by, bh, align=MIN)
    for sx, sy in F1["studs"]:
        p += Pos(cx + sx, cy + sy, z0 + bh) * Cylinder(F1["stud"][0] / 2, F1["stud"][1], align=MIN)
    return p


def r5_precharge() -> Part:
    """RH-50 standing: terminal axis vertical, its base (flange) on the bracket wall's −x face"""
    bx, by, bh = NH50["body"]
    cx, cy = R5["c"]
    L = NH50["L"]
    tw, tt = NH50["term"]
    xw = BRACKET["wall"][0]
    p = Pos(xw - bh / 2, cy, R5["z0"]) * Box(bh, by, bx, align=MIN)
    for z in (R5["z0"] - (L - bx) / 2, R5["z0"] + bx):
        p += Pos(xw - bh / 2, cy, z) * Box(tt, tw, (L - bx) / 2, align=MIN)
    return p


def power_parts():
    """W36c: the board stack and the chassis power parts, as module() entries. Bench sub-assemblies are one part each, as the guide
    moves them: the power board with its 2 heatsink bars and its 4 spacers (pushed through its holes, screwed into the posts in
    place), the power bracket with F1 and R5, each clamp plate with its NH-50s (+ TH1 on plate a)."""
    pb = power_board()
    for _, b in power_board_bars():
        pb += b
    for x, y in PB_STACKS:
        pb += board_spacer(x, y)
    out = [("power_board", pb, "dark"), ("logic_board", logic_board(), "dark"), ("power_board_ribbon", ribbon("low"), "grey"),
           ("power_board_ribbon_top", ribbon("top"), "grey")]   # W38a: the J30 piece before the logic board, the J31 fold after it
    out += [("power_k1", k1_contactor(), "dark"), ("power_bracket", power_bracket() + f1_fuse() + r5_precharge(), "white")]
    cp = dict((n, p) for n, p, _ in clamp_parts())
    for side in ("a", "b"):
        part = cp[f"power_clamp_{side}"]
        for n, q in cp.items():
            if n != f"power_clamp_{side}" and ((side == "a" and n[-2:] in ("r1", "r2", "h1")) or (side == "b" and n[-2:] in ("r3", "r7"))):
                part += q
        out.append((f"power_clamp_{side}", part, "grey"))
    return out


# masses of the W36c parts, kg (bought parts ESTIMATE; Al and FR4 from the drawn volumes)
FR4 = 1.85e-3                                                                   # g/mm³
POWER_MASS = dict(power_board_parts=0.25, logic_board_parts=0.04, ribbon=0.008, spacers=4 * 0.003, k1=K1_MASS, f1=0.06, nh50=5 * NH50_MASS,
                  th1=0.005, xt90_pair=0.03, leads_10awg=0.25)
#   power board parts ≈ C1 30 g, 14 studs × 6 g, 10 TO-220 / TO-247 × 4 g, K2 10 g, the rest ≈ 85 g (ESTIMATE); logic parts ≈ 40 g;
#   10 AWG leads: ≈ 3 m chassis runs × 75 g/m (ESTIMATE, was in the placeholder's 0.08 "K2 / fuses / 10 AWG")


def power_masses():
    """{item: kg} for the W36c electronics + chassis power parts (replaces params Base.power_board_mass 0.75 ESTIMATE) and the
    printed bracket / posts that belong to the structure (struct_mass)."""
    Al = 2.70e-3
    pb = _prism(PB_OUT, 0, PCB_T).volume * FR4 / 1000 + POWER_MASS["power_board_parts"]
    lb = _prism(LB_OUT, 0, PCB_T).volume * FR4 / 1000 + POWER_MASS["logic_board_parts"]
    bars = sum(p.volume for _, p in power_board_bars()) * Al / 1000
    plate = (clamp_plate(-1).volume + clamp_plate(1).volume) * Al / 1000
    m = POWER_MASS
    elec = {"power board (4 layers + parts)": pb, "logic board (2 layers + parts)": lb, "heatsink bars (Al)": bars,
            "spacers + ribbon": m["spacers"] + m["ribbon"], "K1 (ALEV100)": m["k1"], "F1 (MIDI + holder)": m["f1"],
            "R1–R3, R7 (NH-50) + R5 (RH-50)": m["nh50"], "TH1": m["th1"], "clamp plate (Al)": plate, "XT90 pair": m["xt90_pair"],
            "10 AWG chassis leads": m["leads_10awg"]}
    printed = {"power bracket (printed, solid volume × 0.6)": power_bracket().volume * 1.27e-3 * 0.6 / 1000}
    return elec, printed


def power_centroid():
    """mass-weighted centroid (m, base frame) of the W36c electronics (params Base.power_board_xyz)"""
    elec, _ = power_masses()
    sites = {"power board (4 layers + parts)": (60.0, -95.0, 45.0), "logic board (2 layers + parts)": (95.0, -95.0, 90.0),
             "heatsink bars (Al)": (100.0, -50.0, 49.0), "spacers + ribbon": (90.0, -130.0, 60.0), "K1 (ALEV100)": (K1["c"][0], K1["c"][1], 65.0),
             "F1 (MIDI + holder)": (F1["c"][0], F1["c"][1], 45.0), "R1–R3, R7 (NH-50) + R5 (RH-50)": (74.0, 114.0, 72.0),
             "TH1": (134.0, 134.0, 78.0), "clamp plate (Al)": (122.0, 122.0, 60.0), "XT90 pair": (XT90["face"], XT90["y"], XT90["z"]),
             "10 AWG chassis leads": (40.0, -20.0, 80.0)}
    M = sum(elec.values())
    return M, tuple(round(sum(elec[k] * sites[k][i] for k in elec) / M / 1000, 4) for i in range(3))


EB = dict(r=(110.0, 160.0), w=70.0, z=(Z0 + 11.0, Z0 + 41.0), standoff=8.0)      # electronics bay at 45° (local radial r, width); W24b: on 8 mm standoffs
EB_SCREWS = ((115.0, 28.0), (155.0, -28.0), (115.0, -28.0), (155.0, 28.0))      # belly posts, local (radial, tangential) at 45°; W25d: the first
#                                                                                   two (diagonal) take a screw, the other two only carry the tray


EB_TRAY = dict(floor=2.0, boss=((125.0, 20.0), (125.0, -20.0), (145.0, 20.0), (145.0, -20.0)), boss_d=5.0, boss_h=4.0,
               board=((122.0, 148.0), 48.0))   # W25d tray: floor, 4 bosses, the board stack (radial r0 … r1, width) clear of the 2 screws' drivers


def base_electronics():
    """W25d (guide v4 finding: it was a solid box with its tray screws inside it): the electronics tray at 45°: a 2 mm printed
    floor on the 4 belly posts (EB_SCREWS; Ø3.4 holes, 2 × M3 × 8 from the floor top into the inserts of the first two posts), 4 Ø5
    bosses and the board stack (DC-DC, CAN, flow sensor; envelope) on them, kept out of the two screws' Ø12 driver paths."""
    (r0, r1), (z0, z1) = EB["r"], EB["z"]
    t = EB_TRAY
    zf = z0 + t["floor"]
    p = Pos((r0 + r1) / 2, 0, z0) * Box(r1 - r0, EB["w"], t["floor"], align=MIN)
    for lx, ly in EB_SCREWS:
        p -= Pos(lx, ly, z0) * Cylinder(CLR[3] / 2, t["floor"], align=MIN)
    for lx, ly in t["boss"]:
        p += Pos(lx, ly, zf) * Cylinder(t["boss_d"] / 2, t["boss_h"], align=MIN)
    (b0, b1), bw = t["board"]
    p += Pos((b0 + b1) / 2, 0, zf + t["boss_h"]) * Box(b1 - b0, bw, z1 - zf - t["boss_h"], align=MIN)
    return Rot(0, 0, 45) * p


CAM_LEVER = dict(axis=(-60.0, Z1 + 20.0), hub=18.0, shaft=10.0, bore=10.4, lip=11.6, relief=12.4, relief_y=33.0, tip_y=31.3)   # W41a (y: world)


def coupling():
    """Mast socket on the deck at x = -60: printed block + cam lever (placeholder) + blind-mate plug housing (W24c: 3 × XT60 +
    a 14-pin pogo block, was 12: + LIDAR_TX / RX; the upper plug half sits in a pocket through the block's front wall, x −30 … −10,
    |y| ≤ 22, which is also the umbilical's exit). W24b: 6 × M5 × 60
    from its top through the deck: 4 into inserts in bosses under the deck, 2 (rear wall, y ±16) into the 180° torque
    hanger's flange.
    W41a (fastener audit: the lever and the plug were held by nothing):
    - plug: its housing gets a 2 mm top flange (|y| ≤ 30) that drops into a 2 mm rebate in the deck top round the pass-through;
      the socket's front-wall stubs (|y| 22 … 50) sit on the flange's ends, so the 4 coupling screws trap it: the mating force
      goes into the rebate floor, the pull-off into the stubs. No screws (D33).
    - cam lever: a quarter-turn printed lever on the socket's +y wall (axis y, at the mast's centre, z Z1 + 20). Its hub (Ø18,
      in the 3 mm gap) carries a Ø10 shaft through a Ø10.4 bore in the wall; the shaft's split tip snaps past the bore's step
      into a Ø12.4 relief at the socket face (printed snap: it only keeps the lever on). A 1.5 mm face ramp between the hub and
      the wall (not drawn) advances the shaft tip onto the mast's +y face as the lever turns down: the clamp force goes
      through the ramp into the wall, not through the snap. Released, the tip sits 1.3 mm back from the mast."""
    c = Pos(-60, 0, Z1) * (Box(100, 100, 40, align=MIN) - Box(60.6, 60.6, 40, align=MIN))
    pk = HARNESS["plug_pocket"]                                                # W25d (W24c): upper plug half + umbilical exit
    c -= Pos(sum(pk["x"]) / 2, 0, Z1) * Box(pk["x"][1] - pk["x"][0] + 0.2, 2 * pk["y"], 40, align=MIN)
    holes = [Pos(x, y, Z1) * Cylinder(CLR[5] / 2, 40, align=MIN) for x, y in COUPLING_BOLTS]
    holes += [Pos(-HANGER["bolt_x"], y, Z1) * Cylinder(CLR[5] / 2, 40, align=MIN) for y in (HANGER["bolt_y"], -HANGER["bolt_y"])]
    cl = CAM_LEVER
    xa, za = cl["axis"]
    holes += [Pos(xa, 30.3, za) * Rot(-90, 0, 0) * Cylinder(cl["bore"] / 2, 19.7, align=MIN),          # shaft bore through the +y wall
              Pos(xa, 30.0, za) * Rot(-90, 0, 0) * Cylinder(cl["relief"] / 2, cl["relief_y"] - 30.0, align=MIN)]   # snap relief
    c = c - holes
    lever = Pos(-60, 58, Z1 + 20) * Box(70, 10, 12)
    lever += Pos(xa, 50.0, za) * Rot(-90, 0, 0) * Cylinder(cl["hub"] / 2, 3.0, align=MIN)                 # hub in the 3 mm gap
    lever += Pos(xa, cl["tip_y"], za) * Rot(-90, 0, 0) * Cylinder(cl["shaft"] / 2, 50.0 - cl["tip_y"], align=MIN)
    # the split tip's Ø11.6 snap lip (in the relief, y 31.3 … 32.5) is not drawn: the guide sweeps the lever in along −y, and the lip only clears the Ø10.4 bore by flexing
    pf = HARNESS["plug_flange"]
    plug = Pos(-60 + 40, 0, Z1 - 20) * Box(20, 40, 20, align=MIN)
    plug += Pos(-60 + 40, 0, Z1 - pf["t"]) * Box(20, 2 * pf["y"], pf["t"], align=MIN)                   # flange under the wall stubs
    return c, lever, plug


def lidar():
    """Lidar envelope (Ø56 × 41) on a printed adapter ring with 3 ears (W24b: 3 × M3 × 8 button heads into inserts in the
    deck top; the lidar screws to the adapter from below on the bench: its own M2.5 pattern, ESTIMATE)."""
    cx, cy = LIDAR["c"]
    p = Pos(cx, cy, Z1) * Cylinder(LIDAR["r_body"], 41, align=MIN)
    for a in LIDAR["ang"]:
        ear = Pos(cx, cy, Z1) * Rot(0, 0, a) * Pos((LIDAR["r_body"] + LIDAR["ear_r"]) / 2 - 1, 0, 0) * Box(LIDAR["ear_r"] - LIDAR["r_body"] + 2, LIDAR["ear_w"], LIDAR["t"], align=MIN)
        p += ear
        x, y = cx + LIDAR["screw_r"] * math.cos(math.radians(a)), cy + LIDAR["screw_r"] * math.sin(math.radians(a))
        p -= Pos(x, y, Z1) * Cylinder(CLR[3] / 2, LIDAR["t"], align=MIN)
    le = HARNESS["lidar_exit"]                                                 # W25d (W24c): the lead leaves the base at the rear
    p -= Pos(sum(le["x"]) / 2, cy, Z1) * Box(le["x"][1] - le["x"][0], le["w"], le["h"], align=MIN)
    return p


def module():
    out = []
    for ang in (0, 90, 180, 270):
        out += wheel_module(ang)
    for q in range(4):
        out += [(f"deck{q}", deck_quarter(q), "white"), (f"skirt{q}", skirt_quarter(q), "white")]
    c, lever, plug = coupling()
    out += [("deck_plate", chassis_plate(), "dark")]   # W30a: A11, 3 mm 6061 in the deck's underside pocket (named deck_*: it is part of the deck, every deck mate / deck-off rule applies)
    out += [("rim", rim(), "white"), ("battery", battery(), "dark"), ("coupling", c, "white"), ("cam_lever", lever, "orange"), ("plug", plug, "dark"),
            ("lidar", lidar(), "dark"),
            ("bumper_light", bumper_light(), "orange"),
            ("base_electronics", base_electronics(), "dark")]
    for az in CASTER_AZ:                                                             # A10 v2 (rnd/tip.py): D18b lockable casters
        out += [(f"caster{az:.0f}_unit", caster_unit(az), "dark"), (f"caster{az:.0f}_guide", caster_guide(az), "white")]
    for side, n in ((1, "l"), (-1, "r")):                                            # A10 v2: removable rear ballast
        out += [(f"ballast_{n}", ballast(side), "dark"), (f"ballast_cradle_{n}", ballast_cradle(side), "white"), (f"ballast_lid_{n}", ballast_lid(side), "white")]
    out += power_parts()                                                             # W36c: the W31a board pair + the chassis power parts
    out += deck_top_cover_parts()                                                    # W31b (owner): hides the deck-top screw heads
    return out


# ---------------------------------------------------------------------------------------------------------------------
# W31b (owner, 2026-11-29: "the base now has a bunch of ugly screws poking out of the top cover, so maybe just an aesthetic
# cover to hide those screws would be nice"; D35, same day: base ceiling 12 kg, the snap-on cover is the default).
# PIP_DECK_COVER picks one (both: no new screw, off by hand, fitted last, at the end of step 4):
# - "shell" (default): see deck_cover_quarter() below;
# - "caps": a printed push-on cap over each exposed deck-top screw head (11 pod + 6 hanger M5, 16 caster-guide M4,
#   4 cradle M3; the w0 outer pod bolt is under the lidar, the coupling's 6 on the coupling top under the mast foot, the 16 rim
#   screws are flush countersunk, the lidar's 3 buttons sit on its adapter): 1.2 mm wall and top, the bore 0.2 mm over the head
#   (3 crush ribs grip it, not drawn, ESTIMATE), ≈ 11 g in all;
# - "none".
DECK_COVER = os.environ.get("PIP_DECK_COVER", "shell")
assert DECK_COVER in ("caps", "shell", "none"), "PIP_DECK_COVER must be caps | shell | none"
SCREW_CAP = dict(wall=1.2, clear=0.2, lift=1.0)
COVER = dict(t=1.2, z_top=Z1 + 8.0, r=235.3, lip=1.2, ribs=(30.0, 75.0, 120.0, 165.0, 210.0, 255.0, 300.0, 345.0), rib_r=(70.0, 225.0),
             groove=(236.0, 237.0, Z1 + 2.0, Z1 + 3.6), bump=(236.6, Z1 + 2.2, Z1 + 3.4, 12.0), bumps=())   # W31b: bumps not drawn (see below)
#                                             groove: the rim's inner-face snap groove (r0, r1, z0, z1); bump: the lip's snap bumps (outer r, z0,
#                                             z1, arc °), at these azimuths off each segment's start (45° + 90q), clear of the rim's wheel gaps (90k ± 8°):
#                                             the print has 4 a segment (12°, 30°, 60°, 82°), 0.6 mm proud of the rim's face; they are not drawn,
#                                             since the guide's rigid sweep reads the snap's deflection on the way in as a 0.6 mm interference


def cap_sites():
    """[(name, (x, y, z of the head's bearing face), d)] of the exposed deck-top screw heads the caps cover (fasteners() entries)."""
    out = []
    n = {}
    for e in fasteners():
        g = e["group"]
        if e["kind"] in ("insert", "nut") or g not in ("pod_deck", "hanger", "caster_deck", "cradle") or e["axis"][2] < 0.9:
            continue
        x, y, z = e["head"]
        if z > Z1 + 12.0 or "y +0" in e["label"] and e["label"].startswith("w0 pod"):   # the coupling-top pair; the w0 outer bolt (under the lidar)
            continue
        k = n[g] = n.get(g, 0) + 1
        out.append((f"screw_cap_{g}_{k:02d}", (x, y, Z1 + SCREW_CAP["lift"]), int(e["d"])))
    return out


def screw_cap(d):
    """Push-on cap for an ISO 4762 head of size Md (+ the M5 / M4 washer under it), held by the head alone, its rim SCREW_CAP lift (1 mm) over the deck (spacing target; a shadow line)."""
    dk, kh = HEAD[d]
    ri, w = dk / 2 + SCREW_CAP["clear"], SCREW_CAP["wall"]
    return Cylinder(ri + w, kh + w, align=MIN) - Cylinder(ri, kh, align=MIN)


def deck_cover_quarter(q):
    """W31b (default, PIP_DECK_COVER=shell): quarter q of the snap-on cosmetic deck cover (a 90° sector at 45° + 90q, as the deck
    quarters; 235 × 235 mm, prints top face down). A 1.2 mm PETG top inside the rim, flush with it (z 161.8 … 163: 1 mm over the
    M5 heads + washers, the tallest), a 1.2 mm lip round its edge down to the deck with snap bumps (4 a segment) that click into a groove in
    the rim's inner face, and radial ribs down to the deck (cut clear of every head); open round the coupling, the lidar (its ears
    and lead hole), the e-stop and lift-pigtail lead holes, the upper's lift unit and the lift pigtail's run, plug and finger room (guide v5),
    and the ballast hatches (the ballast still lifts out with the cover on).
    No screw: pressed down by hand, it clicks in; lifted by a finger under its inner edge at the coupling, it clicks out."""
    c = COVER
    z0 = c["z_top"] - c["t"]
    p = Pos(0, 0, z0) * Cylinder(c["r"], c["t"], align=MIN)
    p += Pos(0, 0, Z1) * (Cylinder(c["r"], z0 - Z1, align=MIN) - Cylinder(c["r"] - c["lip"], z0 - Z1, align=MIN))
    r1, bz0, bz1, arc = c["bump"]
    for a in c["bumps"]:                                                               # snap bumps on the lip, into the rim's groove
        az = 90 * q + 45 + a
        p += Rot(0, 0, az - arc / 2) * Pos(0, 0, bz0) * _sector(c["r"] - 0.2, r1, arc, bz1 - bz0)
    for a in c["ribs"]:
        p += Rot(0, 0, a) * Pos(sum(c["rib_r"]) / 2, 0, Z1) * Box(c["rib_r"][1] - c["rib_r"][0], c["t"], z0 - Z1, align=MIN)
    p &= Rot(0, 0, 90 * q + 45) * Pos(c["r"] / 2 + 1, c["r"] / 2 + 1, Z1) * Box(c["r"] + 2, c["r"] + 2, 20, align=MIN)
    cuts = [Pos(-60, 0, Z1) * Box(103.0, 103.0, 20, align=MIN),                          # the coupling (100 × 100) + 1.5
            Pos(0, 0, Z1) * Cylinder(15.0, 20, align=MIN),                                # the segments' sharp tips at the centre
            Pos(-177.75, -17.9, Z1) * Box(144.5, 113.4, 20, align=MIN)]                   # the upper's lift unit behind the coupling (its
    #                                             lift_cover x −225.8 … −107.5, y −72.6 … 36.8, from z 158; + 2 mm, open to the rim behind it: the lift can
    #                                             comes in from there in step 5): it comes off with the upper core
    cuts.append(Pos(-79.0, -56.5, Z1) * Box(60.0, 13.0, 20))                              # the 9 mm sliver left between the coupling and the right hatch
    cuts.append(Pos(-195.0, -86.0, Z1) * Box(90.0, 92.0, 20, align=MIN))                  # the lift pigtail (harness_cad B-LIFT): its run round the
    #                                             lift can, its XT30 at the drop hole and that plug's finger room (guide v5), x −240 … −150, y −132 … −40
    cx, cy = LIDAR["c"]
    cuts.append(Pos(cx, cy, Z1) * Cylinder(LIDAR["ear_r"] + 3.0, 20, align=MIN))          # the lidar, its ears and its lead hole
    for (x, y), d, _ in HARNESS["deck_holes"]:
        cuts.append(Pos(x, y, Z1) * Cylinder(d / 2 + 5.0, 20, align=MIN))
    for side in (1, -1):
        (x0, x1), (y0, y1), _ = BAL_X, BAL_Y, BAL_Z
        cuts.append(Pos((x0 + x1) / 2, side * (y0 + y1) / 2, Z1) * Box(x1 - x0 + 5, y1 - y0 + 5, 20, align=MIN))
    for lab, (x, y, z), ax in deck_sites()["pod"] + deck_sites()["hanger"] + deck_sites()["caster"] + deck_sites()["cradle"]:
        cuts.append(Pos(x, y, Z1) * Cylinder(6.0, z0 - Z1, align=MIN))                   # the ribs clear every head + washer
    return p - cuts


def deck_top_cover_parts():
    if DECK_COVER == "caps":
        return [(n, Pos(x, y, z) * screw_cap(d), "dark") for n, (x, y, z), d in cap_sites()]
    if DECK_COVER == "shell":
        out = []                                                                       # (q1 is two pieces: the lift unit and a hatch split it)
        for q in range(4):
            for k, s in enumerate(sorted(deck_cover_quarter(q).solids(), key=lambda s: -s.volume)):
                out.append((f"top_cover_deck_q{q}{'abc'[k - 1] if k else ''}", s, "white"))
        return out                                                                     # (named *deck*: it rests on the deck and in the rim,
#                                             spacing's deck mates; not deck*: the guide's step-3 deck pattern must not move it with the deck)
    return []


def _sector(r0, r1, arc, h):
    """Annular sector r0 … r1 from azimuth 0 to arc (°, < 180), h tall, from z 0."""
    s = Cylinder(r1, h, align=MIN) - Cylinder(r0, h, align=MIN)
    s &= Pos(0, r1, h / 2) * Box(4 * r1, 2 * r1, h)                                  # azimuth 0 … 180
    return s & (Rot(0, 0, arc) * Pos(0, -r1, h / 2) * Box(4 * r1, 2 * r1, h))        # and arc − 180 … arc


def masses(density=1.27):
    pods = 4 * pod().volume / 1e6 * density * 0.6
    shafts = 4 * wheel_shaft().volume / 1e6 * density * 0.7
    hubs = 4 * wheel_hub().volume / 1e6 * density * 0.7                       # W24b: bolted hub (was the KX74 socket placeholder)
    deck = sum(deck_quarter(q).volume for q in range(4)) / 1e6 * density * 0.6
    skirt = sum(skirt_quarter(q).volume for q in range(4)) / 1e6 * density
    c, lever, plug = coupling()
    coup = (c.volume + lever.volume) / 1e6 * density * 0.6
    fx = fastener_mass()
    return {"pods": pods, "wheel shafts + flanges": shafts, "wheel hubs (W24b, bolted)": hubs, "deck quarters (ribbed)": deck,
            "skirt quarters": skirt, "mast coupling + lever": coup,
            "bearings 8×61808 (ESTIMATE)": 0.16, "cans for 4 wheel cartridges (printed)": 4 * cm.can().volume / 1e6 * density * 0.7,
            "W24b base fasteners + inserts (base_fasteners.md)": fx, "cam, connector (ESTIMATE)": 0.05,
            "chassis plate A11 (3 mm 6061, W30a; W31b: + the w0 arm unless PIP_DECK_PLATE=w30a)": chassis_mass(),
            f"deck-top cover ({DECK_COVER}, W31b)": sum(p.volume for _, p, _ in deck_top_cover_parts()) / 1e6 * density}


# ---------------------------------------------------------------------------------------------------------------------
# W24b: the base fastener list. One entry per physical fastener (and per heat-set insert / nut), in world coordinates
# (mm, z up), in the format rnd/video/web_export_cad.py writes to fasteners.json: kind (shcs, shcs+washer, csk, lowhead,
# nut, insert), nominal d, length L, head = the head's top point (an insert / nut: its end toward the screw head), axis =
# unit vector out of the hole toward the driver. Extra keys: group (fastener_loads row), size, retain, removed (name keys of
# parts that are off for this operation; "only:<prefix>" = a bench step probed on those parts alone), cb (hex-key depth
# inside a counterbore above the head), turn (the part turns to bring the screw to an accessible angle: the wheel).
BOLT_STEEL = 7.85e-3


def _stage_pt(ang, sx, sy, sz):
    v = (_T(ang) * Pos(sx, sy, sz)).position
    return (v.X, v.Y, v.Z)


def _stage_ax(ang, d):
    o, e = _stage_pt(ang, 0, 0, 0), _stage_pt(ang, *d)
    v = [e[i] - o[i] for i in range(3)]
    n = math.sqrt(sum(x * x for x in v))
    return tuple(x / n for x in v)


def _can_pt(ang, x, y, z):
    v = (_T(ang) * Pos(0, 0, ZC) * Rot(180, 0, 0) * Pos(x, y, z)).position
    return (v.X, v.Y, v.Z)


def fasteners():
    out = []

    def add(group, joint, label, kind, d, L, head, axis, size, retain, removed=(), cb=0.0, turn=False, src="rnd/parts/base.py (W24b)"):
        out.append(dict(group=group, joint=joint, label=label, kind=kind, d=float(d), L=float(L), head=[round(float(x), 3) for x in head],
                        axis=[round(float(x), 5) for x in axis], size=size, retain=retain, removed=tuple(removed), cb=cb, turn=turn, src=src))

    def ins(group, joint, label, d, top, axis, retain="heat-set insert"):
        add(group, joint, f"insert under {label}", "insert", d, INS[d][1], top, axis, f"M{d} heat-set insert Ø{INS[d][0]} × {INS[d][1]}", retain)

    up, down = (0.0, 0.0, 1.0), (0.0, 0.0, -1.0)
    zb = Z1 - DECK_T
    S = deck_sites()
    zlo = Z0 + BELLY_T
    for a in (0, 90, 180, 270):
        w = f"w{a}"
        out_ax = _stage_ax(a, (0, 0, -1))                                           # radially outward (toward the wheel)
        # wheel pod → deck: 4 × M5 × 20 + washer from the deck top into inserts set from the bridge underside
        for lab, (x, y, z), ax in [s for s in S["pod"] if s[0].startswith(w + " ")]:
            rr = math.hypot(x, y)
            rem = ("lidar",) if a == 0 and abs(y) < 1.0 else ()   # W25d: w0's single outer bolt sits under the lidar (fitted before it)
            add("pod_deck", "wheel pod → deck", lab, "shcs+washer", 5, 20, (x, y, Z1 + 0.8 + HEAD[5][1]), up, "M5 × 20 ISO 4762 + ISO 7089 washer",
                "M5 insert set from the bridge underside (pulled into its shoulder)", rem)
            ins("pod_deck", "wheel pod → deck", lab, 5, (x, y, zb - POD_BRIDGE["t"] + INS[5][1]), up)
        # wheel pod → belly: 4 × M3 × 10 countersunk from below into inserts in the plate feet
        for sz, sy in POD_FEET:
            p = _stage_pt(a, zlo - Z_AX, sy, sz)
            lab = f"{w} pod foot M3 r {HUB_R - sz:.0f} y {sy:+.1f}"
            add("pod_belly", "wheel pod → belly pan", lab, "csk", 3, 8, (p[0], p[1], Z0), down, "M3 × 8 ISO 10642", "M3 insert in the plate foot")
            ins("pod_belly", "wheel pod → belly pan", lab, 3, (p[0], p[1], zlo), down)
        # liner: no fastener (W25d): captured by the pod's two stand-off bosses (in), the skirt (out), the belly and the deck
        # motor → can: 3 × DIN 7984 M3 × 8 through the can floor into the GIM housing (bench)
        for k in range(0, cm.MOTOR["rear_holes"], 2):
            t = 2 * math.pi * k / cm.MOTOR["rear_holes"]
            x, y = cm.MOTOR["rear_pcd"] / 2 * math.cos(t), cm.MOTOR["rear_pcd"] / 2 * math.sin(t)
            h, e = _can_pt(a, x, y, -0.5), _can_pt(a, x, y, -1.5)
            ax = tuple((e[i] - h[i]) for i in range(3))                     # out of the floor, toward the centre bay
            add("motor_can", "wheel motor → can", f"{w} motor → can M3 {math.degrees(t):.0f}°", "lowhead", 3, 8, h, ax, "M3 × 8 DIN 7984",
                "GIM6010 housing thread (rear pattern, PCD ESTIMATE)", (f"only:{w}_can", f"only:{w}_motor", f"only:{w}_hub"))
        # hub → GIM output: 4 × M3 × 12 through counterbores in the boss (bench, before the cartridge goes in)
        f0 = MOTOR_FACE - HUB["t_fl"]
        for ang_s in HUB_SCREWS["ang"]:
            x, y = _polar(HUB_SCREWS["r"], ang_s)
            add("hub_motor", "wheel hub → GIM output", f"{w} hub → output M3 {ang_s:.1f}°", "shcs", 3, 12, _stage_pt(a, x, y, f0 - HEAD[3][1]), out_ax,
                "M3 × 12 ISO 4762 (Loctite 243)", "GIM6010 output thread (4 of 8, PCD 34 ESTIMATE until measured)",
                (f"only:{w}_can", f"only:{w}_motor", f"only:{w}_hub"), cb=(f0 - HEAD[3][1]) - HUB["face"])
        # shaft → hub: 4 × M4 × 55 from the wheel flange through the shaft wall into inserts in the hub flange (wheel off)
        for ang_s in TIE["ang"]:
            x, y = _polar(TIE["r"], ang_s)
            seat = SHAFT["fl"][0] + TIE["cb"][1]
            lab = f"{w} shaft → hub tie M4 {ang_s:.1f}°"
            add("tie", "wheel shaft → hub", lab, "shcs", 4, 55, _stage_pt(a, x, y, seat - HEAD[4][1]), out_ax, "M4 × 55 ISO 4762 (0.4 N·m, Loctite 243)",
                "M4 insert set from the hub's motor face (pulled into its shoulder)", (f"{w}_wheel",), cb=0.2)
            ins("tie", "wheel shaft → hub", lab, 4, _stage_pt(a, x, y, MOTOR_FACE - INS[4][1]), out_ax)
        # wheel → flange: 6 × M5 × 55 from the wheel's outer face into inserts in the flange (turn the wheel for access)
        for ang_s in WHEEL_BOLTS["ang"]:
            x, y = _polar(WHEEL_BOLTS["r"], ang_s)
            lab = f"{w} wheel M5 {ang_s:.0f}°"
            add("wheel", "omni wheel → shaft flange", lab, "shcs", 5, 55, _stage_pt(a, x, y, -48 - WHEEL_W - HEAD[5][1]), out_ax,
                "M5 × 55 ISO 4762 (0.6 N·m; length set on the wheel in hand)", "M5 insert set from the flange face", turn=True)
            ins("wheel", "omni wheel → shaft flange", lab, 5, _stage_pt(a, x, y, SHAFT["fl"][0]), out_ax)
    # torque hangers: 2 × M5 each (w180: two of the coupling's M5 × 60 through its rear wall)
    for lab, (x, y, z), ax in S["hanger"]:
        if z > Z1 + 1:
            add("hanger", "torque hanger → deck (through the mast coupling)", lab, "shcs+washer", 5, 60, (x, y, z + 0.8 + HEAD[5][1]), up,
                "M5 × 60 ISO 4762 + washer (one of the coupling's)", "M5 insert set from the hanger flange's underside")
        else:
            add("hanger", "torque hanger → deck", lab, "shcs+washer", 5, 20, (x, y, z + 0.8 + HEAD[5][1]), up, "M5 × 20 ISO 4762 + washer",
                "M5 insert set from the hanger flange's underside")
        ins("hanger", "torque hanger → deck", lab, 5, (x, y, zb - HANGER["t"] + INS[5][1]), up)
    for lab, (x, y, z), ax in S["coupling"]:                               # W30a: tapped M5 in the chassis plate (were inserts in bosses)
        add("coupling", "mast coupling → deck", lab, "shcs+washer", 5, 50, (x, y, z + 0.8 + HEAD[5][1]), up, "M5 × 50 ISO 4762 + washer",
            "M5 thread tapped in the 3 mm 6061 chassis plate (A11, W30a)")
    for lab, (x, y, z), ax in S["caster"]:
        add("caster_deck", "caster guide → deck", lab, "shcs+washer", 4, 20, (x, y, z + 0.8 + HEAD[4][1]), up, "M4 × 20 ISO 4762 + washer",
            "DIN 562 M4 square nut in a side slot of the guide block")
        add("caster_deck", "caster guide → deck", f"square nut under {lab}", "nut", 4, SQ_NUT["t"], (x, y, SQ_NUT["z"] + SQ_NUT["t"]), up, "M4 DIN 562 square nut", "side slot")
    for az in CASTER_AZ:
        zp = CUP_Z0 + CUP_H
        for lx, ly in FOOT_SCREWS:
            v = (_at(az) * Pos(lx, ly, zp + 4 + HEAD[4][1])).position
            lab = f"caster {az:.0f} foot → plate M4 ({lx:+.0f}, {ly:+.0f})"
            add("caster_foot", "caster foot → top plate (bench)", lab, "shcs", 4, 12, (v.X, v.Y, v.Z), up, "M4 × 12 ISO 4762",
                "M4 insert in the printed foot", (f"only:caster{az:.0f}_unit",))
            ins("caster_foot", "caster foot → top plate (bench)", lab, 4, (v.X, v.Y, zp), up)
        for s in (1, -1):
            v = (_at(az) * Pos(0, s * ROD_Y, zp - HEAD[4][1])).position
            add("caster_rod", "caster guide rod → top plate (bench)", f"caster {az:.0f} rod M4 y {s * ROD_Y:+.0f}", "shcs", 4, 10, (v.X, v.Y, v.Z), down,
                "M4 × 10 ISO 4762 (3 N·m)", "tapped M4 end of the Ø8 shaft (commercial tapped-end shaft)", (f"only:caster{az:.0f}_unit", "@construction"))
        for x, y, z in SOLENOID_SCREWS:
            h = (_at(az) * Pos(x - HEAD[3][1], y, z)).position
            e = (_at(az) * Pos(x - HEAD[3][1] - 1, y, z)).position
            add("solenoid", "lock solenoid → caster guide (bench)", f"caster {az:.0f} solenoid M3 z {z:.0f}", "shcs", 3, 6, (h.X, h.Y, h.Z),
                (e.X - h.X, e.Y - h.Y, e.Z - h.Z), "M3 × 6 ISO 4762", "JF-1264B frame thread (ESTIMATE)", (f"only:caster{az:.0f}_guide",))
    for lab, (x, y, z), ax in S["cradle"]:
        add("cradle", "ballast cradle → deck", lab, "shcs", 3, 10, (x, y, z + HEAD[3][1]), up, "M3 × 10 ISO 4762", "M3 insert set from the flange top")
        ins("cradle", "ballast cradle → deck", lab, 3, (x, y, zb), up)
    for lab, (x, y, z), ax in S["rim"]:                                    # W25d: one screw clamps rim arc + deck + skirt top tab
        add("rim", "rim arcs + skirt top tabs → deck", lab, "csk", 3, 20, (x, y, z), up, "M3 × 20 ISO 10642",
            "M3 insert set from the skirt top tab's underside")
        ins("rim", "rim arcs + skirt top tabs → deck", lab, 3, (x, y, SKIRT_TABS["top"][0] + INS[3][1]), up)
    for lab, (x, y, z), ax in S["lidar"]:
        add("lidar", "lidar adapter → deck", lab, "lowhead", 3, 8, (x, y, z + 2.0), up, "M3 × 8 ISO 7380 button", "M3 insert set in the deck top")
        ins("lidar", "lidar adapter → deck", lab, 3, (x, y, Z1), up)
    for q in range(4):
        for a in CLIP["az"]:
            az = 90 * q + a
            u = (math.cos(math.radians(az)), math.sin(math.radians(az)), 0.0)
            r = R_SHELL + 1.5 + 2.0
            lab = f"bumper-ring clip M3 {az:.0f}°"
            add("clip", "bumper light ring clips → skirt", lab, "lowhead", 3, 6, (u[0] * r, u[1] * r, CLIP["z"]), u, "M3 × 6 ISO 7380 button (clip from the LED-strip kit)",
                "M3 insert set from outside into the skirt boss")
            ins("clip", "bumper light ring clips → skirt", lab, 3, (u[0] * R_SHELL, u[1] * R_SHELL, CLIP["z"]), u)
    for lab, (x, y, z), ax in S["seam"]:
        add("seam", "deck quarter seams (bench, deck upside down)", lab, "shcs", 4, 20, (x + HEAD[4][1] * ax[0], y + HEAD[4][1] * ax[1], z), ax,
            "M4 × 20 ISO 4762", "ISO 4032 M4 nut in a hex pocket of the other lug", ("only:deck",))
        o = 2 * (SEAM["gap"] + SEAM["t"])
        nut = (x - o * ax[0], y - o * ax[1], z)
        add("seam", "deck quarter seams (bench, deck upside down)", f"nut on {lab}", "nut", 4, NUT[4][1], nut, (-ax[0], -ax[1], 0.0), "M4 ISO 4032 nut", "hex pocket")
    for lab, (x, y) in [(f"battery tray M3 ({x:+.0f}, {y:+.1f})", (x, y)) for x, y in BATTERY_TRAY["screws"]]:
        add("battery", "battery tray (belly_4) → belly pan", lab, "csk", 3, 8, (x, y, Z0), down, "M3 × 8 ISO 10642", "M3 insert set in the belly quarter's pad")
        ins("battery", "battery tray (belly_4) → belly pan", lab, 3, (x, y, BATTERY_TRAY["pad_z"] - INS[3][1]), down)
    for lx, ly in EB_SCREWS[:2]:                                            # W25d: 2 screws into inserts in printed belly posts (was 4 brass standoffs + 8 screws)
        x, y = _rz(45.0, lx, ly)
        lab = f"electronics tray M3 ({x:.0f}, {y:.0f})"
        add("electronics", "electronics bay → belly posts", lab, "shcs", 3, 8, (x, y, EB["z"][0] + 2.0 + HEAD[3][1]), up,
            "M3 × 8 ISO 4762", "M3 insert in a printed belly post", BASE_OPEN + ("base_electronics",))
        ins("electronics", "electronics bay → belly posts", lab, 3, (x, y, EB["z"][0]), up)
    # W36c: the W31a board stack (docs/rnd/safety_board_kicad.md): the 4 M3 M-F spacers' male ends go through the power board
    # into the inserts of 4 printed belly posts (the spacers are parts: power_board_spacer_*), the logic board takes 4 × M3 × 6
    # into the spacers' tops, the strip's power-only post an M3 × 8; the chassis power parts (K1, F1 + R5 bracket, clamp plates)
    for k, (x, y) in enumerate(PB_POSTS):
        lab = f"board post M3 ({x:.1f}, {y:.1f})"
        ins("power_board", "power board → printed belly posts (spacers / M3 × 8)", lab, 3, (x, y, PB_Z), up)
        if k == len(PB_STACKS):
            add("power_board", "power board → printed belly posts (spacers / M3 × 8)", f"power board M3 ({x:.1f}, {y:.1f})", "shcs", 3, 8,
                (x, y, PB_TOP + HEAD[3][1]), up, "M3 × 8 ISO 4762", "M3 insert in the printed belly post", BASE_OPEN, cb=16.0)   # the hex key past J23's stud (9.5 mm off)
    for x, y in PB_STACKS:
        add("logic_board", "logic board → M3 spacers", f"logic board M3 ({x:.1f}, {y:.1f})", "shcs", 3, 6, (x, y, LB_Z + PCB_T + HEAD[3][1]), up,
            "M3 × 6 ISO 4762", "the spacer's M3 female thread", BASE_OPEN)
    for fx_, fy_ in K1["feet"]:
        x, y = K1["c"][0] + fx_, K1["c"][1] + fy_
        lab = f"K1 foot M4 ({x:.0f}, {y:.0f})"
        add("k1", "K1 contactor → printed belly bosses", lab, "shcs", 4, 12, (x, y, K1["z0"] + K1["flange"][2] + HEAD[4][1]), up,
            "M4 × 12 ISO 4762", "M4 insert in a printed belly boss", BASE_OPEN, cb=K1["body"][2] + 2.0)   # a long-arm key beside the body (head 4 mm off it)
        ins("k1", "K1 contactor → printed belly bosses", lab, 4, (x, y, K1["z0"]), up)
    zf = Z0 + BELLY_T
    for x, y in BRACKET["screws"]:
        lab = f"power bracket M3 ({x:.0f}, {y:.0f})"
        add("power_bracket", "power bracket (F1, R5) → belly pan", lab, "csk", 3, 8, (x, y, Z0), down, "M3 × 8 ISO 10642",
            "M3 insert set in the bracket's floor")
        ins("power_bracket", "power bracket (F1, R5) → belly pan", lab, 3, (x, y, zf + INS[3][1]), down)
    for sx, sy in F1["screws"]:
        x, y = F1["c"][0] + sx, F1["c"][1] + sy
        lab = f"F1 holder M3 ({x:.0f}, {y:.0f})"
        add("bracket_bench", "F1 holder → power bracket (bench)", lab, "shcs", 3, 10, (x, y, zf + BRACKET["floor"] + 4.0 + HEAD[3][1]), up,
            "M3 × 10 ISO 4762", "M3 insert in the bracket's floor", ("@construction",))
        ins("bracket_bench", "F1 holder → power bracket (bench)", lab, 3, (x, y, zf + BRACKET["floor"]), up)
    for y, z in _r5_holes():
        lab = f"R5 M3 ({y:.0f}, {z:.0f})"
        xw = BRACKET["wall"][0]
        add("bracket_bench", "R5 (RH-50) → power bracket wall (bench)", lab, "shcs", 3, 10, (xw - 3.0 - HEAD[3][1], y, z), (-1.0, 0.0, 0.0),
            "M3 × 10 ISO 4762", "M3 insert in the bracket's wall", ("@construction",))
        ins("bracket_bench", "R5 (RH-50) → power bracket wall (bench)", lab, 3, (xw, y, z), (-1.0, 0.0, 0.0))
    c = CLAMP
    a = math.radians(c["az"])
    rz = lambda u, v: (u * math.cos(a) - v * math.sin(a), u * math.sin(a) + v * math.cos(a))
    for side, pn in ((-1, "a"), (1, "b")):
        n = (-math.sin(a) * side, math.cos(a) * side, 0.0)                     # outward web normal (toward the resistors)
        for u in c["screws"]:
            x, y = rz(u, side * (c["v"][1] + c["foot"] / 2))
            add("clamp", "clamp plate foot → belly pan", f"clamp plate {pn} M4 ({x:.0f}, {y:.0f})", "csk", 4, 8, (x, y, Z0), down,
                "M4 × 8 ISO 10642", "M4 tapped in the 4 mm 6061 foot")
        for ref, (u, s_) in c["res"].items():
            if s_ != side:
                continue
            for sg in (1, -1):
                uu, zz = u + NH50["holes"][0] / 2 * sg, c["res_z"] + NH50["body"][0] / 2 + NH50["holes"][1] / 2 * sg
                x, y = rz(uu, side * (c["v"][1] + 3.0 + HEAD[3][1]))
                add("clamp_bench", "NH-50 → clamp plate web (bench)", f"{ref} M3 ({uu:.0f}, {zz:.0f})", "shcs", 3, 6, (x, y, zz), n,
                    "M3 × 6 ISO 4762", "M3 tapped in the 4 mm 6061 web", ("@construction",))   # bench: the flange holes lie outside the housing (drawn as a solid envelope)
    for sg in (1, -1):
        uu = c["th1"][0] + TH1["screws"] * sg
        x, y = rz(uu, -(c["v"][0] - 1.0 - HEAD[3][1]))
        add("clamp_bench", "TH1 → clamp plate a (bench)", f"TH1 M3 ({uu:.0f})", "shcs", 3, 6, (x, y, c["th1"][1]), (-math.sin(a), math.cos(a), 0.0),
            "M3 × 6 ISO 4762", "M3 tapped in the 4 mm 6061 web", ("@construction",))
    for k, e in enumerate(out):
        e["key"] = f"base_{e['group']}"
        e["name"] = f"fx_base_{e['group']}_{k:03d}"
    return out


BASE_OPEN = ("@deck_off",)   # the upper core lifted off, then the deck: the probe keeps only the base parts below the deck (assembly_seq)
DECK_OFF = ("deck", "rim", "coupling", "cam_lever", "plug", "lidar", "ballast_lid")   # (W30a: the deck_plate comes off with the deck: "deck" prefix)
BATTERY_TRAY = dict(opening=(80.0, 42.5), lip=(44.0, 50.5), ring=(49.0, 55.5, 3.0), pad_r=4.5, pad_z=Z0 + BELLY_T + 6.5,
                    pads=((36.0, 46.5), (-36.0, 46.5), (36.0, -46.5), (-36.0, -46.5)), screws=((36.0, 46.5), (-36.0, -46.5)),   # W25d: 2 diagonal screws (was 4)
                    wall=(75.5, 38.0, 2.0, 20.0), ribs=(-25.0, 0.0, 25.0))   # W31b trim: walls 35 → 20 high (they only locate the pack, 0.5 mm play; the strap holds it down)


def _fx_mass(e):
    """Steel / brass mass of one entry, g (nominal geometry, thread as 0.85 of the shank)."""
    d, L, k = e["d"], e["L"], e["kind"]
    if k == "insert":
        return 8.5e-3 * math.pi * ((INS[int(d)][0] * 1.05 / 2) ** 2 - (d / 2) ** 2) * L
    if k == "nut":
        af = NUT.get(int(d), (1.7 * d, 0.8 * d))[0]
        return BOLT_STEEL * (0.866 * af * af - math.pi * d * d / 4) * L
    shank = BOLT_STEEL * math.pi * d * d / 4 * L * 0.85
    if k.startswith("shcs"):
        dk, kh = HEAD.get(int(d), (1.5 * d, d))
        head = BOLT_STEEL * math.pi * dk * dk / 4 * kh * 0.8 + (BOLT_STEEL * math.pi * (9.0 ** 2 - 5.3 ** 2) / 4 if "washer" in k else 0.0)
    elif k == "csk":
        dk, kh = CSK.get(int(d), (2 * d, 0.6 * d))
        head = BOLT_STEEL * math.pi / 12 * kh * (dk * dk + dk * d + d * d)
    else:
        head = BOLT_STEEL * math.pi * (1.9 * d) ** 2 / 4 * 0.55 * d
    return shank + head


def fastener_mass():
    """kg of every base fastener + insert + nut, plus the battery strap (15 g). (W25d: the 4 brass standoffs, 3 g each, are gone.)"""
    return (sum(_fx_mass(e) for e in fasteners()) + 15.0) / 1000


# ---------------------------------------------------------------------------------------------------------------------
# W24b load cases (hand calcs; ESTIMATE where marked). Capacities: heat-set insert pull-out in PETG / PETG-CF, the usual
# maker test figures (ESTIMATE: M3 0.8, M4 1.2, M5 1.6 kN; a C-coupon pull test settles it); printed bearing / compression
# 30 / 45 MPa (ESTIMATE); ISO 898 8.8 proof loads (M3 2.9, M4 5.0, M5 8.2 kN). Target: ≥ 2 on printed / insert capacities
# (they are estimates), ≥ 1.5 on steel.
G = 9.81
LOADS = dict(m_robot=32.6, m_basket=9.07, wheel_share=0.455, bump=2.0, tau=11.0, r_wheel=0.0762, a_stop=0.6 * G, shock=3.0,
             snag=440.0, snag_real=252.0, m_upper=22.0, h_upper=0.55, x_basket=0.46, a_mast=1.0)
CAP = dict(ins={3: 800.0, 4: 1200.0, 5: 1600.0}, bear=30.0, comp=45.0, proof={3: 2900.0, 4: 5000.0, 5: 8200.0},
           tap5=3100.0)   # W30a: M5 tapped in 3 mm 6061-T6: 3.75 threads, ≈ 30 mm² × 207 MPa shear ≈ 6.2 kN, halved for a thin sheet (ESTIMATE)


def fastener_loads():
    """[dict(group, joint, n, fastener, case, load (N per fastener), cap (N), margin, basis)] — the base hand calcs."""
    L, C = LOADS, CAP
    W = (L["m_robot"] + L["m_basket"]) * G
    Fz = L["bump"] * L["wheel_share"] * W                       # worst wheel: COM 86 mm toward it (tip.md), basket on, ×2 bumps
    Ft = L["tau"] / L["r_wheel"]                                # GIM peak at the rim (traction-limited ≈ 0.6 × 186 N: lower)
    rows = []

    def row(group, n, fastener, case, load, cap, basis):
        rows.append(dict(group=group, n=n, fastener=fastener, case=case, load=round(load), cap=round(cap), margin=round(cap / max(load, 1e-6), 1), basis=basis))

    # pod → deck: wheel at r 210, bolt rows at r 133 / 162 (centroid 147.5), deck underside 149 above the floor contact
    npod = len(POD_BOLTS)
    inner = [b for b in POD_BOLTS if b[0] > 0]                   # the row in tension under the outboard moment (world r 133)
    outer = [b for b in POD_BOLTS if b[0] < 0]                   # r 162
    rows_dx = abs(inner[0][0] - outer[0][0]) / 1000
    r_c = HUB_R - (inner[0][0] + outer[0][0]) / 2                # mid-way between the rows (as W24b)
    My = Fz * (R_W - r_c) / 1000 + Ft * (Z1 - DECK_T) / 1000     # vertical outboard of the rows + the radial edge force at the floor
    row("pod_deck", 4 * npod, f"M5 × 20 into M5 inserts ({len(inner)} inner + {len(outer)} outer per pod)",
        f"wheel {Fz:.0f} N up at r 210 + {Ft:.0f} N radial at the floor (threshold edge): M {My:.1f} N·m on rows {rows_dx * 1000:.0f} mm apart, the inner pair in tension",
        My / rows_dx / len(inner), C["ins"][5], "insert pull-out (ESTIMATE); belly tie and the bridge edge not counted")
    Fs = L["wheel_share"] * W                                    # static worst wheel
    Mr = Ft * (Z1 - DECK_T) / 1000 - Fs * (R_W - r_c) / 1000      # inward edge force with only the static wheel load: the moment reverses
    row("pod_deck", 4 * npod, "(same, reversed moment)", f"{Ft:.0f} N inward at the floor, static wheel {Fs:.0f} N: M {Mr:.1f} N·m, the single outer bolt in tension",
        Mr / rows_dx / len(outer), C["ins"][5], "insert pull-out (ESTIMATE)")
    Mx = Ft * (Z1 - DECK_T) / 1000
    ys = [y for _, y in POD_BOLTS]
    Iy = sum(y * y for y in ys)
    row("pod_deck", 4 * npod, "(same, tangential)", f"drive force {Ft:.0f} N tangential at the floor: M {Mx:.1f} N·m on the bolt group (y ±{max(ys):.0f}, Σy² {Iy:.0f} mm²)",
        Mx * 1000 * max(ys) / Iy, C["ins"][5], "insert pull-out (ESTIMATE)")
    nb = len(POD_FEET)
    zd_, zf_ = Z1 - DECK_T, Z0 + BELLY_T                         # W31b: the pod is a post between the belly (feet) and the deck (bridge)
    Rb = Ft * zd_ / (zd_ - zf_)
    row("pod_belly", 4 * nb, f"M3 × 8 countersunk into M3 inserts ({nb} per pod)",
        f"drive force {Ft:.0f} N tangential at the floor: the pod post's belly reaction {Rb:.0f} N (statics, deck z {zd_:.0f} / belly z {zf_:.0f}), "
        f"{nb} screws (W31b: the radial reaction goes to the locating rib, next row)",
        Rb / nb, 3.0 * BELLY_T * C["bear"], "bearing in the 3 mm belly (ESTIMATE)")
    pr = POD_RIB
    lw, rl, rt = 40.0 - 25.0, pr["y"][1] - pr["y"][0], pr["r"][1] - pr["r"][0]
    cap_rib = min(2 * min(lw, rl) * pr["h"] * C["bear"], 2 * rt * rl * 12.0)
    row("pod_rib", 0, f"printed rib on the belly between the pod's two plate legs (2 per pod, {rt:.1f} × {rl:.0f} × {pr['h']:.0f} high, 0.3 mm play a side; W31b)",
        f"threshold bump: the pods-as-posts FEA's belly reaction on the bumped pod's feet, {POD_FOOT_FEA:.0f} N radial (fea_deck_posts.md; "
        f"the 2 × M3 alone: {2 * 3.0 * BELLY_T * C['bear']:.0f} N, {2 * 3.0 * BELLY_T * C['bear'] / POD_FOOT_FEA:.1f}×)",
        POD_FOOT_FEA, cap_rib, f"the plate legs bearing on the rib (2 × {min(lw, rl):.0f} × {pr['h']:.0f} mm at 30 MPa) and the rib root in shear across "
        f"layers (2 × {rt:.1f} × {rl:.0f} mm at 12 MPa), the lower (ESTIMATE)")
    row("motor_can", 12, "DIN 7984 M3 × 8 into the GIM housing", f"reaction torque {L['tau']} N·m on 3 screws at r 28.5", L["tau"] / (3 * 0.0285),
        3.0 * cm.FLOOR * C["bear"], "bearing in the 4 mm can floor (ASA; friction not counted)")
    nh, nt, nw = len(HUB_SCREWS["ang"]), len(TIE["ang"]), len(WHEEL_BOLTS["ang"])
    row("hub_motor", 4 * nh, "M3 × 12 into the GIM output (PCD 34 ESTIMATE)", f"{L['tau']} N·m on {nh} screws at r 17 (in bearing; preload friction not counted)",
        L["tau"] / (nh * 0.017), 3.0 * HUB["t_fl"] * C["bear"], "bearing in the 8 mm printed hub flange")
    Fa = Ft                                                     # axial (radial-to-robot) edge force on the wheel
    pre_tie = 0.4 / (0.2 * 0.004)
    row("tie", 4 * nt, "M4 × 55 into M4 inserts (0.4 N·m)", f"preload {pre_tie:.0f} N + {Fa:.0f} N axial / {nt}",
        pre_tie + Fa / nt, C["ins"][4], "insert pull-out (ESTIMATE)")
    row("tie", 4 * nt, "(same, torque)", f"{L['tau']} N·m at r 16 on {nt} ties in bearing (preload friction {nt * pre_tie * 0.2 * 0.016:.1f} N·m not counted)",
        L["tau"] / (nt * 0.016), C["bear"] * 4.0 * 10.0, "M4 shank bearing on 10 mm of the printed shaft wall (30 MPa, ESTIMATE)")
    pre_w = 0.4 / (0.2 * 0.005)                                 # W25d: 0.4 N·m (was 0.6 on 6 bolts)
    Mw = Fa * L["r_wheel"]
    tw = 2 * Mw / (nw * WHEEL_BOLTS["r"] / 1000) + Fa / nw      # W25d: + the axial force's own share (W24b left it out)
    row("wheel", 4 * nw, "M5 × 55 into M5 inserts (0.4 N·m)", f"preload {pre_w:.0f} N + {Fa:.0f} N axial at the rim (M {Mw:.1f} N·m on the {nw}-bolt circle, + {Fa:.0f} N / {nw} → {tw:.0f} N)",
        pre_w + tw, C["ins"][5], f"insert pull-out (ESTIMATE); no separation (preload {pre_w:.0f} > {tw:.0f} N)")
    row("wheel", 4 * nw, "(same, torque)", f"{L['tau']} N·m on {nw} bolts at r {WHEEL_BOLTS['r']:.1f} in bearing (preload friction not counted)",
        L["tau"] / (nw * WHEEL_BOLTS["r"] / 1000), C["bear"] * INS[5][0] * INS[5][1], "insert OD bearing in the printed flange (30 MPa × Ø6.4 × 9.5, ESTIMATE)")
    tp = cm.TORQUE_PIN
    Fp = L["tau"] / (tp["r"] / 1000)
    lever = ((Z1 - DECK_T) - (Z_AX + tp["r"])) / 1000
    row("hanger", 8, "M5 into M5 inserts (2 per hanger)", f"GIM peak {L['tau']} N·m → {Fp:.0f} N at the pin, {lever * 1000:.0f} mm under the deck: bolts 32 mm apart",
        Fp * lever / 0.032, C["ins"][5], "insert pull-out (ESTIMATE); the w180 pair adds its coupling share (below)")
    Mc = L["m_basket"] * G * L["x_basket"] + (L["m_upper"] + L["m_basket"]) * L["a_mast"] * L["h_upper"]
    Tc = Mc / 0.090 / 4
    row("coupling", 6, "M5 × 50 tapped into the chassis plate (4; W30a, were inserts in bosses) + the w180 hanger pair (M5 × 60 into its inserts)",
        f"basket at the load-box face + a {L['a_mast']} m/s² stop: M {Mc:.0f} N·m, 4 rear bolts, 90 mm lever",
        Tc + Fp * lever / 0.032, C["ins"][5], "insert pull-out (ESTIMATE); worst bolt = w180 hanger pair (hanger + coupling share); the plate's M5 thread "
        f"(3 mm 6061-T6, {C['tap5']:.0f} N stripping, ESTIMATE) carries {Tc:.0f} N")
    pk = HARNESS["plug_pocket"]                                  # W25d: the W24c plug pocket leaves the socket's front wall as 2 stubs
    stub = (60.6 / 2 - pk["y"]) * 2
    Fw = Mc / (2 / 3 * 0.040)                                    # mast moment as a bearing couple over the 40 mm socket depth
    row("coupling_wall", 0, f"printed socket front wall: 2 stubs {stub / 2:.1f} mm wide either side of the plug pocket (|y| ≤ {pk['y']:.0f})",
        f"mast moment {Mc:.0f} N·m as a {Fw:.0f} N couple over the socket depth, on the stubs' top third ({stub:.1f} × 13.3 mm)",
        Fw, C["bear"] * stub * 40.0 / 3, "printed bearing 30 MPa (ESTIMATE; the cam lever's clamp not counted)")
    Ms = L["snag"] * ((Z1 - DECK_T) - 10.0) / 1000
    row("caster_deck", 16, "M4 × 20 into DIN 562 square nuts", f"snag limit {L['snag']:.0f} N at the foot (real peak {L['snag_real']:.0f} N): M {Ms:.0f} N·m, pair 46 mm from the far edge",
        Ms / 0.046 / 2, C["comp"] * 50.0, "deck under the Ø9 washer (45 MPa × 50 mm²); square-nut shear-out ≈ 6.7 kN; M4 proof 5 kN")
    zt_, zr_ = Z1 - DECK_T, Z0 + BELLY_T                         # W25d: the guide is a post between the belly ring and the deck
    Hb = L["snag"] * (zt_ - 10.0) / (zt_ - zr_)
    row("caster_ring", 0, "printed ring on the belly round the guide's tube foot (r 34.3 … 36.5, 4 high; W25d)",
        f"snag {L['snag']:.0f} N at the glide: the belly ring takes {Hb:.0f} N, the deck {Hb - L['snag']:.0f} N (statics of the post z {zr_:.0f} … {zt_:.0f}), "
        "on a third of the ring's root", Hb, 12.0 * 2.2 * (2 * math.pi * 36.5 / 3), "ring root shear at 12 MPa across layers (ESTIMATE); the deck row above keeps the full moment (ring not counted)")
    Mf = L["snag"] * (CUP_Z0 + CUP_H - 2.0) / 1000
    nf = len(FOOT_SCREWS)
    row("caster_foot", 4 * nf, f"M4 × 12 into M4 inserts ({nf} per foot, at x 0, y ±8)",
        f"snag {L['snag']:.0f} N at the glide, {CUP_Z0 + CUP_H - 2:.0f} mm under the plate, worst along x: both screws {PLATE[0] / 2:.0f} mm from the plate edge (the tube takes it first)",
        Mf / (PLATE[0] / 2000) / nf, C["ins"][4], "insert pull-out (ESTIMATE)")
    row("caster_rod", 8, "M4 × 10 into tapped rod ends (3 N·m)", "rod end moment ≈ 220 N × 30 mm = 6.6 N·m vs preload 3.75 kN × r 4", 6.6, 3.75 * 4, "gapping moment (N·m), steel")
    row("solenoid", 8, "M3 × 6 into the solenoid frame", "solenoid 0.05 kg × 3 g + 10 N pull", 12.0, C["proof"][3] * 0.3, "thread in the frame (ESTIMATE)")
    Fb = 2.45 * G * L["shock"]
    nc = len(CRADLE["screws_x"])
    row("cradle", 2 * nc, "M3 × 10 into M3 inserts", f"ballast 2.45 kg × {L['shock']} g, 32 mm outboard of a 5.75 mm flange lever, {nc} screws",
        Fb * 0.032 / 0.00575 / nc + Fb / nc, C["ins"][3], "insert pull-out (ESTIMATE)")
    st = SKIRT_TABS
    row("rim", 16, "M3 × 20 countersunk (rim + deck) into M3 inserts in the skirt top tabs",
        f"200 N kick on a skirt quarter: ½ to its {len(st['az'])} top tabs, + a 100 N lift on one 45° rim arc (2 screws) on the same screws",
        100.0 / len(st["az"]) + 50.0, C["ins"][3], "insert pull-out")
    pa = math.pi * st["peg"][0] ** 2
    row("skirt_peg", 0, f"Ø{2 * st['peg'][0]:.0f} × {st['peg'][1]:.0f} printed peg on each bottom tab, into the belly ({len(st['az_bot'])} per quarter, no screw)",
        f"200 N kick on a skirt quarter: ½ to its {len(st['az_bot'])} bottom pegs, in shear", 100.0 / len(st["az_bot"]), 12.0 * pa,
        "peg shear across layers at 12 MPa (the rnd/fea.py allowable, ESTIMATE)")
    row("lidar", 3, "M3 × 8 button into M3 inserts", "lidar 0.15 kg × 5 g + 20 N cable pull", 0.15 * G * 5 + 20.0, C["ins"][3], "insert pull-out")
    row("clip", 8, "M3 × 6 button into M3 inserts", "100 N scrape on one clip (impacts press the ring onto the skirt)", 100.0, 3.0 * 2.0 * C["bear"] + 300.0, "bearing in the skirt + boss")
    Fseam = 2 * (Mc / (2 * 0.1475)) * 0.105 / 2 / 0.018 / len(SEAM["r"])
    row("seam", 2 * len(SEAM["r"]), f"M4 × 20 + nuts ({len(SEAM["r"])} per front seam)", f"mast moment {Mc:.0f} N·m as a couple on the w0 / w180 pods, half per front seam × 2 (indeterminate deck), 18 mm lever",
        Fseam, C["comp"] * 26.5, "printed lug under the nut (45 MPa × 26.5 mm²); lug bending 30 × 8 mm ≈ same margin (ESTIMATE)")
    nbt = len(BATTERY_TRAY["screws"])
    row("battery", nbt, "M3 × 8 countersunk into M3 inserts (2 diagonal; the lips sit in the rebates all round)", f"battery 1.1 kg + tray 0.1 kg × 3 g, {nbt} screws",
        1.2 * G * 3 / nbt, C["ins"][3], "insert pull-out")
    row("electronics", 2, "M3 × 8 into inserts in 2 of the 4 printed belly posts", "0.35 kg × 3 g, 2 screws", 0.35 * G * 3 / 2, C["ins"][3], "insert pull-out")
    ms = 0.30 + 0.06 + 0.012                                                    # W36c: the board stack (2 boards, bars, spacers; ESTIMATE)
    row("power_board", 5, "4 M3 M-F spacers (male end) + 1 M3 × 8 into M3 inserts in 5 printed belly posts", f"board stack {ms:.2f} kg × 3 g, 5 posts",
        ms * G * 3 / 5, C["ins"][3], "insert pull-out")
    row("logic_board", 4, "M3 × 6 into the spacers' female ends", "logic board 0.07 kg × 3 g + 30 N plug pull, 4 screws", (0.07 * G * 3 + 30.0) / 4,
        C["proof"][3] * 0.3, "M3 thread in a brass spacer (≈ 30 % of the screw's proof load, ESTIMATE)")
    row("k1", 2, "M4 × 12 into M4 inserts in 2 printed belly bosses", f"K1 {K1_MASS:.2f} kg × 3 g, 2 screws", K1_MASS * G * 3 / 2, C["ins"][4], "insert pull-out")
    row("power_bracket", 2, "M3 × 8 countersunk from below into M3 inserts in the bracket floor", "bracket + F1 + R5 0.2 kg × 3 g + 50 N lead pull, 2 screws",
        (0.2 * G * 3 + 50.0) / 2, C["ins"][3], "insert pull-out")
    row("clamp", 4, "M4 × 8 countersunk from below into the tapped 6061 foot (2 per plate)", f"plate + 2 NH-50 {0.10 + 2 * NH50_MASS:.2f} kg × 3 g + 50 N lead pull, 2 screws",
        ((0.10 + 2 * NH50_MASS) * G * 3 + 50.0) / 2, 3.0 * BELLY_T * C["bear"] * 4 / 3, "csk bearing in the 3 mm belly (M4)")
    return rows


# BOM (ESTIMATE: bulk-kit prices, 2026): per item $
FX_PRICE = {("insert", 3): 0.06, ("insert", 4): 0.09, ("insert", 5): 0.12, ("nut", 4): 0.03, "M3": 0.04, "M4": 0.06, "M5": 0.09, "long": 0.15}


def fastener_bom():
    """[(item, qty, $ each, $ total, g total, need)] grouped by size."""
    from collections import OrderedDict
    rows = OrderedDict()
    for e in fasteners():
        if e["kind"] == "insert":
            item, price = f"M{int(e['d'])} heat-set insert Ø{INS[int(e['d'])][0]} × {INS[int(e['d'])][1]}", FX_PRICE[("insert", int(e["d"]))]
        elif e["kind"] == "nut":
            item, price = e["size"], FX_PRICE[("nut", 4)]
        else:
            item = e["size"].split(" (")[0].replace(" + ISO 7089 washer", " + washer").replace(" + M3 × 8 F-F standoff", "")
            price = FX_PRICE["long"] if e["L"] >= 50 else FX_PRICE[f"M{int(e['d'])}"]
            if "washer" in e["kind"]:
                price += 0.01
        r = rows.setdefault(item, dict(qty=0, price=price, g=0.0, groups=set()))
        r["qty"] += 1
        r["g"] += _fx_mass(e)
        r["groups"].add(e["group"])
    out = [(k, v["qty"], v["price"], v["qty"] * v["price"], v["g"], ", ".join(sorted(v["groups"]))) for k, v in rows.items()]
    out.append(("25 mm hook-and-loop battery strap, 300 mm", 1, 1.00, 1.00, 15.0, "battery"))
    out.append(("M3 × 49.4 M-F hex spacer 5.5 AF (brass, W36c board stack)", len(PB_STACKS), 0.30, 0.30 * len(PB_STACKS), 3.0 * len(PB_STACKS), "power_board"))
    return out
