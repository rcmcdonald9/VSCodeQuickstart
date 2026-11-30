"""D23 covers v1 (owner, 2026-11-27: "exposed motors could pinch someone; make it consumer-facing and safe"; R17).

Printable covers that close the drive parts to a Ø12 mm finger probe and keep the gaps at the joints either ≤ 8 mm or
≥ 25 mm (checked by rnd/pinch.py over the joint sweeps). Every rigid piece is PETG (soft-touch finish), wall ≥ WALL,
≤ 256 mm on the P2S (assembly_check printability lists them via printed()), split where it has to go round a link,
and fixed with M3 screws into heat-set inserts (INSERT) or with snap lugs. Soft pieces (names with gaiter / boot /
bellows) are TPU 95A prints or sewn fabric: they close an opening across a joint and give under a finger.

Each cover is built in the frame of the body it rides on, so robot.build(covers=True) moves it with its joint. Sizes
come from the CAD of the parts they cover (bounding boxes and the module constants), so they follow arm/roll edits;
re-run rnd/pinch.py after any change.

Status (loop of 2026-11-27): elbow + forearm, wrist boot, lift (torso collars, spine pod, belt duct, mast cap; the
closed lift cover is upper.lift_cover, the head's TPU neck boot is upper.neck_boot) and base (belly pan, wheel-well
liners) are printable. The shoulder dome and
yaw sleeve (pitch_frame / roll_frame) are still the render-only concept (see the note there). The elbow dome's 4 M3
need heat-set inserts in the housing wall (rnd/parts/arm.py, next arm edit).

Wave 5 (shoulder roll + neck, R17): the inline-roll yaw hood now runs over the yaw can's front 10 mm (it was open there
and the probe reached the can's pigtail window and the motor through the hood's front corners). Compliant (TPU) covers
are judged by rnd/pinch.py's rule (compliant() below): the shoulder's inboard wedge (yaw block vs ferrule, ≈ 2 mm at
roll −15°, ≈ 135 mm at 100°) cannot be closed by any boot within ±40 % and the D22 neck boot's floor would have to
follow the riser hub ≈ 84 mm; both need a geometry or range decision (see compliant()).

Neck CAD pass (R17, 2026-11-27): the head's back is now round the tilt axis and the neck slot is closed by a rigid saddle
on the neck bar at a constant 4 mm (upper.py, neck v2), so the neck boot and its two compliant() rows are gone.

R17 W18 (2026-11-28): the elbow scissor is closed by geometry (arm.ELBOW_GAP: the forearm 25.5 mm off the housing), the
yaw row by a round skirt under the yaw plate (roll.yaw_skirt), two shoulder–torso rows by roll.FRONT_FRAME / roll.BAND_IN;
the hood's inboard wedge is still open (see the roll notes above roll_frame()).

R17 W20 (2026-11-28): the yaw can's rear-cap lugs at ±125° (cartridge_m.CAP_SITES) put the hood's inboard wall at y 20.5
(cover_yaw × torso_shell closed); PIP_WEDGE_GUARD=skirt adds the TPU comb skirt over the hood's upper inboard wedge
(wedge_skirt), reported by rnd/pinch.py as soft-guarded, not as a rigid pass. D31 (2026-11-28): the skirt is the default
and holds on by 12 integral TPU push-in pins through Ø3.2 holes in the hood (SKIRT_PIN, skirt_attachment();
python -m rnd.parts.covers → docs/rnd/skirt_attach.md).

R17 pass (2026-11-28): the elbow bay dome is redrawn round the GIM6010 can (its flange ears stood outside the concept box)
and the wrist boot is a round, closed boot (the can flange faced the hand): no exposed motor can left. The roll hard stop
moved inside the front collar (roll.FRONT_STOP) and the yaw hood's front is squared off the now flat rear plate.
"""
from __future__ import annotations

import math

from build123d import Align, Axis, Box, Cylinder, Pos, Rot

from .soft import soft_box, soft_shell

WALL = 2.2                       # rigid cover wall (≥ 2 mm rule)
TPU_WALL = 2.0                   # soft gaiters / boots
INSERT = dict(d=4.0, h=5.7)      # M3 heat-set insert hole (short M3 insert: Ø4.0 × 5.7 hole is the usual maker figure, ESTIMATE: check the datasheet)
M3_CLEAR = 3.4
SPLIT_GAP = 0.3                  # parting gap between cover halves
MIN = (Align.CENTER, Align.CENTER, Align.MIN)


# ---------------------------------------------------------------------------------------------- helpers
def _bb(p):
    b = p.bounding_box()
    return b.min.X, b.max.X, b.min.Y, b.max.Y, b.min.Z, b.max.Z


def _main(part):
    """The largest solid of a boolean result (drops slivers left between the cover and what it was cut round)."""
    sols = part.solids()
    return max(sols, key=lambda q: q.volume) if len(sols) > 1 else part


def _boss(x, y, z, axis="z", h=8.0, insert=True):
    """Ø9 boss with an M3 insert hole (or a clearance hole) along `axis`."""
    r = Rot(0, 90, 0) if axis == "x" else (Rot(90, 0, 0) if axis == "y" else Rot(0, 0, 0))
    hole = INSERT["d"] / 2 if insert else M3_CLEAR / 2
    return Pos(x, y, z) * r * (Cylinder(4.5, h) - Cylinder(hole, h))


def _halves(part, axis, at, gap=SPLIT_GAP):
    """Split a cover in two along the plane axis = at (parting gap `gap`)."""
    x0, x1, y0, y1, z0, z1 = _bb(part)
    big = 2 * max(x1 - x0, y1 - y0, z1 - z0) + 50
    if axis == "x":
        lo = Pos(at - gap / 2 - big / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(big, big, big)
        hi = Pos(at + gap / 2 + big / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(big, big, big)
    elif axis == "y":
        lo = Pos((x0 + x1) / 2, at - gap / 2 - big / 2, (z0 + z1) / 2) * Box(big, big, big)
        hi = Pos((x0 + x1) / 2, at + gap / 2 + big / 2, (z0 + z1) / 2) * Box(big, big, big)
    else:
        lo = Pos((x0 + x1) / 2, (y0 + y1) / 2, at - gap / 2 - big / 2) * Box(big, big, big)
        hi = Pos((x0 + x1) / 2, (y0 + y1) / 2, at + gap / 2 + big / 2) * Box(big, big, big)
    return part & lo, part & hi


def _split_bosses(axis, at, pts, h=8.0):
    """Insert bosses on the low side and clearance bosses on the high side of a split plane, at `pts` (the two
    coordinates in the plane)."""
    a, b = None, None
    for u, v in pts:
        if axis == "x":
            lo, hi = _boss(at - h / 2 - SPLIT_GAP / 2, u, v, "x", h, True), _boss(at + h / 2 + SPLIT_GAP / 2, u, v, "x", h, False)
        elif axis == "y":
            lo, hi = _boss(u, at - h / 2 - SPLIT_GAP / 2, v, "y", h, True), _boss(u, at + h / 2 + SPLIT_GAP / 2, v, "y", h, False)
        else:
            lo, hi = _boss(u, v, at - h / 2 - SPLIT_GAP / 2, "z", h, True), _boss(u, v, at + h / 2 + SPLIT_GAP / 2, "z", h, False)
        a = lo if a is None else a + lo
        b = hi if b is None else b + hi
    return a, b


def _split_cover(shell, axis, at, pts, h=8.0):
    """Two printable halves of `shell`, each with its half of the M3 bosses."""
    lo, hi = _halves(shell, axis, at)
    bl, bh = _split_bosses(axis, at, pts, h)
    return lo + bl, hi + bh


# ---------------------------------------------------------------------------------------------- shoulder (roll joint)
# Still the render-only concept (not in printed()). Over roll −15…100° the yaw block swings out to the horizontal
# and sweeps through most of the space this dome occupies: a static dome cannot enclose the roll joint here (a
# swept-clearance cut leaves ≈ 3 cm³ of it). Needs a smaller dome over the roll cartridge + a TPU boot across the
# joint, best drawn on the D24 inline-roll layout that is replacing this stage.
def pitch_frame():
    """Concept: rides on the pitch body (static w.r.t. roll): a dome over the roll link, the roll cartridge, the 80T
    pulley and its belt, down to just above the roll axis; open underneath where the yaw block swings out.
    Belt roll only: on the D24 inline roll (default) there is no roll belt, and this dome sat across the yaw cartridge
    (≈ 6 cm³ of overlap). Inline roll: the static front collar on the motor face (roll_front_collar, R17 2026-11-28)."""
    from . import roll
    if roll.INLINE:
        return [("cover_roll_front", roll_front_collar(), "white")]
    x0, x1, y0, y1, z0, z1 = -122.0, 62.0, 4.0, roll.ROLL_Y + 72, -30.0, roll.ROLL_C + 78
    d = Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * soft_shell(x1 - x0, y1 - y0, z1 - z0, 46, 34, 2.2)
    d -= Pos((x0 + x1) / 2, (y0 + y1) / 2, z0) * Box(x1 - x0 - 6, y1 - y0 - 6, 8)
    d -= Pos(0, roll.ROLL_Y, -30) * Box(x1 - x0 + 10, 120, 70)                         # the arm exits below the roll axis
    return [("cover_shoulder", d, "white")]


# R17 (2026-11-28): the inline roll's output face. Between the GIM8108's body front face (x 25, r 48) and the rotating
# Ø76 output adapter (x 41.5…48.5) and clevis boss (r 42, x 48.5…62.5) lies an open pocket round the motor's Ø60 / Ø42
# steps; the adapter's inboard face sat 6.8…8.3 mm from the steps (roll_outflange × roll_gim_housing failed on the 8 mm
# line) and the boss's rim faced the roll link's frame across 9–14 mm (yaw_block × roll_link). A static PETG collar on the
# body face, a surface of revolution about the roll axis, fills the pocket: its face runs 2 mm in front of the adapter
# (r 30.3…40) and its rim (r 40…46) runs on to 2 mm short of the boss, 2 mm outside the adapter's rim. Every rotating
# surface there then has static within 2 mm at every roll angle, the same at every angle.
# R17 (2026-11-28): the roll hard stop moved in here (roll.FRONT_STOP): the collar now stands on the 3 mm 7075 stop ring
# (x 25…28) and is hollow inside r 38 (the channel where the adapter's two dogs run between the ring's two blocks, whose
# tops make the collar's face there). Its outer faces are unchanged. Held by 2 × M3 × 10 (ISO 4762) radial through its
# outer wall (counterbored flush) into the blocks: the W14b 4 × M4 × 25 into the front-face holes were too long for
# the 3.5 mm-deep threads (7.5 mm past a 17.5 mm grip) and those holes now take the ring's countersunk M4.
FRONT_COLLAR = dict(bore=30.3, r_face=40.0, r_out=46.0, gap=2.0, r_chan=38.0, cb=(6.0, 3.3))


def roll_front_collar():
    """Static collar on the inline roll motor's front face (roll-module frame; covers.pitch_frame)."""
    from . import roll
    c, f = FRONT_COLLAR, roll.FRONT_STOP
    xb = roll.X_MOT[0] + roll.MOT36["body_h"] + f["base_t"]          # on the stop ring (body front face 25 + 3)
    xf = roll.X_ADAPT[0] - c["gap"]                                  # face, 2 mm in front of the adapter
    xr = roll.X_ARM_F[0] - c["gap"]                                  # rim end, 2 mm short of the clevis boss
    ax = lambda x, r, L: Pos(x, roll.ROLL_Y, 0) * Rot(0, 90, 0) * Cylinder(r, L, align=(Align.CENTER, Align.CENTER, Align.MIN))
    p = ax(xb, c["r_out"], xf - xb) + ax(xf, c["r_out"], xr - xf) - ax(xf, c["r_face"], xr - xf + 1)
    p -= ax(xb - 1, c["r_chan"], xr - xb + 2)                       # the stop channel + blocks (r ≤ 37.5) inside
    m3 = f["collar_m3"]
    for a0, a1 in roll.front_stop_angles()["block"]:
        am = (a0 + a1) / 2
        rot = Rot(am + 180.0, 0, 0)
        p -= Pos(m3["x"], *roll._ang(am, c["r_chan"] - 1)) * rot * Cylinder(1.7, c["r_out"] - c["r_chan"] + 2, align=(Align.CENTER, Align.CENTER, Align.MIN))
        p -= Pos(m3["x"], *roll._ang(am, c["r_out"] - c["cb"][1])) * rot * Cylinder(c["cb"][0] / 2, c["cb"][1] + 1, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return p


_HOOD = []
_FUZZ = 1e-5          # mm
# W33c (guide v5: the shoulder node's plugs had no room in the yaw band; the yaw pigtail lay in a closed duct on the hood top
# that the hood could not be lowered onto): the hood runs HOOD_BAY further back over a bay for the shoulder node (on the band's
# shelf, roll.NODE_SHELF; its three plugs go in from above before the hood) and its top stands HOOD_RAISE higher, so the yaw
# pigtail lies under it on the can's cap (no boss). The yaw encoder lead (L-YEN) passes the front wall's foot in a notch
# (HOOD_NOTCH: y, z centre, width, height; 2.2 × 3 mm, R17 ≤ 8). Every other face is where it was.
HOOD_BAY, HOOD_RAISE = 30.0, 4.5
HOOD_NOTCH = (114.8, -49.8, 3.0, 3.6)
HOOD_FRONT = 3.5      # R17 (2026-11-28): the hood's front face this far from the (now flat) rear plate (x −29.5; was the box
                      # end 5.2 mm past the can, x −33, cut back to x −35.5 round the W13 stop bushes' sweep). Tried 6 and 4:
                      # the same two rows fail, with higher maxima (rnd/pinch.py)


def _cut_main(h, q):
    """h − q as a fuzzy boolean (1e-5 mm), keeping only the largest solid. The ≈ 820 swept cuts of the yaw hood used to run
    as plain `h -= q`: one cut near roll −12° left an edge tolerance of ≈ 1e140, the ≈ 200 slivers were carried into
    every later cut, and the cuts after roll 0° doubled in time and memory until rnd.assembly_check ran out of memory
    (12 GB, D26). Fuzzy + main solid: ≈ 2 min, 0.6 GB, tolerance ≤ 1e-4, one solid (the slivers were dropped at the end
    anyway, _main)."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
    op = BRepAlgoAPI_Cut()
    op.SetFuzzyValue(_FUZZ)
    r = h._bool_op((h,), (q,), op)
    sols = r.solids()
    return max(sols, key=lambda x: x.volume) if len(sols) > 1 else r
_GROW = [(0, 0, 0)] + [tuple(s * 1.5 * (i == k) for i in range(3)) for k in range(3) for s in (1, -1)]   # ≈ 1.5 mm growth


def _hood_box():
    """(x0, x1, y0, y1, z0, z1) of the yaw hood's outer box (roll-module frame): WALL + 3 mm round the yaw can's bounding box
    (R17 2026-11-28: with the can's rear-cap lugs at ±125°, cartridge_m.CAP_SITES, its inboard side is the sleeve, so
    y0 = 69 − 43.3 − 5.2 = 20.5, 25.5 off the torso), its front squared HOOD_FRONT off the roll motor's rear plate."""
    if not _HOOD_BOX:
        from . import roll
        can = [p for n, p, _ in roll.module() if n == "yaw_can"][0].bounding_box()
        t, g = WALL, 3.0
        x1 = can.max.X + g + t if roll.YAW_DX else roll.X_PLATE[0] - HOOD_FRONT    # W42b (PIP_YAW_AFT=on): the hood hugs the can
        _HOOD_BOX.append((can.min.X - g - t - HOOD_BAY, x1, can.min.Y - g - t, can.max.Y + g + t, roll.ZF + 0.5,
                          can.max.Z + g + t + HOOD_RAISE))
    return _HOOD_BOX[0]


_HOOD_BOX = []
FRONT_EAR_Z, FRONT_EAR_RV = 9.0, 22.2   # W42b: the round front's lower box (flange plane + 9 = ear top + 3) and its outer corner
# radius: the inner corner (r 20) clears the ±50° ear bosses (r cartridge_m.ear_r 48 + 5.5) by 3.0 mm


def _round_front(h, box, t):
    """W42b (PIP_YAW_AFT=on): the hood's front half (ahead of the yaw can's axis) is round in plan, concentric with the can
    (r = the box's half-width, R_CAN + 3 + WALL), so its front-inboard corner does not stand ≈ 14 mm proud of the can toward
    the detach stack. The can's flange ears (±50°, r ≤ ear_r + boss 5.5 = 51.8, up to the flange plane + 6) stand outside
    that circle, so below FRONT_EAR_Z the front keeps the box with rv FRONT_EAR_RV corners (≥ 3 mm round the ears) and a
    WALL-thick ledge joins the two. The rear half (node bay, raised top) stays the box. Same wall and top rounds."""
    from . import roll
    x0, x1, y0, y1, z0, z1 = box
    cx, yc, w = -roll.YAW_C, (y0 + y1) / 2, y1 - y0
    zs = roll.ZF + FRONT_EAR_Z
    big = 400.0
    half = Pos(cx + big / 2, yc, (z0 + z1) / 2) * Box(big, big, big)                  # x ≥ the can's axis
    rear = h & Pos(cx - big / 2, yc, (z0 + z1) / 2) * Box(big, big, big)
    prism = lambda ww, z_a, z_b, rv, re: Pos(cx, yc, (z_a + z_b) / 2) * soft_box(ww, ww, z_b - z_a, rv, re)
    rv = FRONT_EAR_RV
    outer = prism(w, z0 - 1.0, zs + t, rv, 0.0) + (prism(w, zs - 10.0, z1, w / 2, 8.0) & Pos(cx, yc, (zs + z1) / 2) * Box(big, big, z1 - zs))
    inner = prism(w - 2 * t, z0 - 2.0, zs, rv - t, 0.0) + (prism(w - 2 * t, zs - 10.0, z1 - t, w / 2 - t, 8.0 - t)
                                                         & Pos(cx, yc, (zs + z1 - t) / 2) * Box(big, big, z1 - t - zs))
    front = (outer - inner) & half & Pos(cx, yc, (z0 + z1) / 2) * Box(big, big, z1 - z0)
    # the yaw encoder lead (L-YEN, y = HOOD_NOTCH y, z0 + 1.8) now leaves under the lower front's +Y corner, not the front wall
    ny, nz, nw, nh = HOOD_NOTCH
    front -= Pos(cx + 36.0, ny, z0 + nh / 2 - 0.5) * Box(12.0, nw, nh + 1)
    return _main(rear + front)


def _yaw_hood():
    """D24 inline roll (2026-11-27): rides on the roll output. A 2.2 mm hood 3 mm round the bolted yaw cartridge (can +
    rear cap), standing on the yaw block's top plate (the yaw belt is already inside the yaw band), its front squared
    HOOD_FRONT off the rear plate (R17). Cut clear of the static roll link, motor housing, ferrule and spring ring swept
    over the roll range (3° steps, ±1.5 mm on each axis), and 1.5 mm off the roll output's rear arm. Wave 5: it no longer stops at x −46.5 (that left the can's front 10 mm and the
    hood's front corners open); it runs over the can's front to its own box end (5.2 mm past the can), cut only by those
    swept parts. One PETG print (≈ 99 × 109 × 71 mm, in printed()); fixing still to draw: 4 × M3 tabs at its foot into
    heat-set inserts in the yaw block's top plate (inserts: next rnd/parts/roll.py edit; keep them ≥ 6 mm off the skirt's
    bottom pin row at z −40). The inboard wedge between the yaw block and the ferrule stays open (see compliant()).
    PIP_WEDGE_GUARD=skirt (D31): 12 × Ø3.2 holes for the skirt's push-in pins (SKIRT_PINS). Print top down, open foot up."""
    if not _HOOD:
        from . import roll
        from .. import swept
        mv, st, o, _, (lo, hi) = swept.joints()["roll"]
        t = WALL
        x0, x1, y0, y1, z0, z1 = _hood_box()
        h = Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * soft_shell(x1 - x0, y1 - y0, z1 - z0, 14, 8, t)
        if roll.YAW_DX:
            h = _round_front(h, (x0, x1, y0, y1, z0, z1), t)
        h -= Pos((x0 + x1) / 2, (y0 + y1) / 2, z0) * Box(x1 - x0 - 2 * t, y1 - y0 - 2 * t, 2 * t + 1)
        R = lambda a: Pos(0, o[1], o[2]) * Rot(a, 0, 0) * Pos(0, -o[1], -o[2])
        hx = h.bounding_box().max.X
        for a in range(int(lo) - 3, int(hi) + 4, 3):
            for _, p in st:
                for d in _GROW:
                    q = Pos(*d) * (R(-a) * p)
                    if q.bounding_box().min.X <= hx:
                        h = _cut_main(h, q)
        for n, p in mv:
            if n == "roll_arm_rear":
                for d in _GROW:
                    h = _cut_main(h, Pos(*d) * p)
        # R17 (2026-11-27, wave 5): the hood used to stop at x −46.5 (1.5 mm behind the roll link), which left its
        # front corners (box round a round can) open and the probe reached the can's pigtail window (12 × 16) and the
        # motor through them. It now runs on over the can's front 10 mm to 5.2 mm past the can (its own box end),
        # cut only by the static parts swept over the roll range (+1.5 mm) and the rear clevis arm (+1.5 mm).
        ny, nz, nw, nh = HOOD_NOTCH                                                  # W33c: L-YEN under the front wall's foot
        h = _cut_main(h, Pos(x1 - t / 2, ny, z0 + nh / 2 - 0.5) * Box(t + 2, nw, nh + 1))
        from ..params import WEDGE_GUARD
        if WEDGE_GUARD == "skirt":                                                   # D31: the skirt's push-in pin holes
            h = _pin_holes(h)
        _HOOD.append(_main(h))
    return _HOOD[0]



# (Retired by W33c: the hood stands HOOD_RAISE higher instead and the pigtail lies under its top; _yaw_lead_boss is unused.)
# W26a (docs/rnd/harness.md: "yaw hood: 8 mm raised boss over the yaw cartridge's rear-cap hole"). The yaw cartridge's
# pigtail (L-YAW, Ø3.7 bundle) leaves the rear cap upward, runs over the can's top toward +Y and down the hood's outboard
# side wall inside it (rnd/parts/harness_cad.py arm_routes; roll-module frame); the hood wall stood on it by 0.2 … 2.8 mm.
# Along that path the hood gets a raised channel: a Ø(lead + 1.6 + 2 × WALL) tube outside the hood's cavity is added and the
# Ø(lead + 1.6) channel is cut through it, so the lead lies in a closed duct 0.8 mm round it (it rides the roll output with
# the hood: no relative motion). Outboard of the hood only (y ≥ 70): ≥ 3 mm from the rear clevis arm and the static parts.
YAW_LEAD_PATH = [(-81.5, 70.0, 15.0), (-81.1, 70.6, 18.4), (-79.2, 73.3, 22.5), (-76.4, 77.4, 24.0), (-73.0, 82.3, 24.0), (-69.6, 87.2, 24.0),
                 (-66.2, 92.1, 24.0), (-62.9, 97.0, 24.0), (-59.6, 101.6, 23.9), (-56.1, 104.8, 22.0), (-52.4, 106.8, 18.4), (-48.6, 108.7, 14.6),
                 (-44.8, 110.6, 10.8), (-41.0, 112.5, 7.0), (-38.5, 113.8, 2.8), (-38.0, 114.0, -2.5), (-38.0, 114.0, -16.5), (-38.0, 114.0, -32.4),
                 (-38.0, 114.0, -42.4), (-36.8, 113.7, -47.2), (-34.4, 113.1, -51.8), (-33.5, 112.9, -53.4)]
YAW_LEAD_D = 5.4
# W33b (guide v5 checker 9.12, 5 CAD rows): the boss's lower end (down to z ≈ −58) stood in the yaw block's raised +Y wall and
# inner rib (W26a: x −40 … −26, y 106.7 … 116, up to z −52; 245 mm³ at the seated pose) and touched the band (y 118 … 119), and
# the hood's path (lowered 8 mm behind its seat, then slid 8 mm forward, web_steps 9.7) dragged it through them. The boss now
# stops 0.6 mm over that zone, swept over the slide (x + 8): the lead's last ≈ 7 mm before the block's channel run inside the
# hood's own cavity (no motion between them: both ride the roll output).
YAW_BOSS_KEEPOUT = (-40.3 - 0.6, -26.0 + 8.0 + 0.6, 106.1, 119.6, -70.0, -52.0 + 0.6)   # x0, x1, y0, y1, z0, z1 (roll-module frame)


def _yaw_lead_boss(h, box, t):
    from .shoulder import wire_channel
    x0, x1, y0, y1, z0, z1 = box
    inner = Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * soft_box(x1 - x0 - 2 * t, y1 - y0 - 2 * t, z1 - z0 - 2 * t, 14 - t, 8 - t)
    inner += Pos((x0 + x1) / 2, (y0 + y1) / 2, z0) * Box(x1 - x0 - 2 * t, y1 - y0 - 2 * t, 2 * t + 1)          # the open foot
    boss = wire_channel(YAW_LEAD_PATH, YAW_LEAD_D + 2 * t) - inner
    kx0, kx1, ky0, ky1, kz0, kz1 = YAW_BOSS_KEEPOUT
    boss -= Pos((kx0 + kx1) / 2, (ky0 + ky1) / 2, (kz0 + kz1) / 2) * Box(kx1 - kx0, ky1 - ky0, kz1 - kz0)   # W33b: the boss stops over the yaw block
    h = _cut_main(h + boss, wire_channel(YAW_LEAD_PATH, YAW_LEAD_D, ext=YAW_LEAD_D / 2 + WALL + 1.0))   # the channel runs out of the boss's ends
    return h


# PIP_WEDGE_GUARD=skirt (R17, 2026-11-28; owner call pending against ROLL_Y + 23–30 mm). The hood's upper inboard wedge:
# its inboard face (y 20.5, x ≤ −29.5) and the inboard part of its top beside the roll link's ferrule boss (a Ø90 disc
# about the pitch axis, outboard face y 12, x ≥ −45), the link above it and the ferrule rim. These are planes parallel to
# the roll axis, so the gap at each point of the hood runs from ≈ 1–9 mm to 6–38 mm over −15…100° (no rigid fix, see the
# notes below). The soft option keeps a finger off the hood there instead of holding a gap: a TPU 95A comb skirt held on
# the hood by its own push-in pins (SKIRT_PIN below, D31) over x WEDGE_SKIRT["x"] (inboard face, the rounded top-inboard edge and a top strip out to
# y0 + top_w), fins in planes normal to the roll axis (each fin turns in its own plane; where the boss, the link or the
# ferrule rim comes into a fin it is pushed sideways and lays over on its neighbour, it does not have to compress),
# WEDGE_SKIRT["pitch"] apart (the slots between fins ≤ 8 mm, closed to a finger), fin_h tall off a backing sheet. The fins
# are cut 1.5 mm clear of every static part at the reference pose (roll 0°) and of the rear clevis arm, and taken out
# (± 2 mm) wherever a static part comes closer to the hood than the folded stack at some angle, so the TPU is never the
# thing crushed. Inboard, fin_h ends the fins at y 12 (≥ 5.6 mm off the torso at roll −15°). It is not a pinch surface and
# not a rigid guard: rnd/pinch.py takes it out for the gate and reports the rows it closes as soft-guarded, with the force
# limit (D25 / R17) as the second barrier, and judges it by its rule (wedge_skirt_rule, skirt_roots, skirt_stack).
WEDGE_SKIRT = dict(wall=1.6, pitch=6.0, x=(-100.0, -31.0), fin_h=8.5, top_w=30.0, clear=1.5, sheet=1.6,
                   E_mpa=26.0)   # TPU 95A flexural modulus ≈ 26 MPa (typical filament datasheets: 20–40; ESTIMATE)
_SKIRT = []
SKIRT_FOOT_TRIM = 8.0            # W24a: height over the hood's foot (its bottom-edge round) where the skirt stops at the hood's inboard face


def _skirt_fin_x():
    """x of each fin's +X face (the front fin first)."""
    k = WEDGE_SKIRT
    out, x = [], k["x"][1]
    while x - k["wall"] >= k["x"][0] - 1e-6:
        out.append(x)
        x -= k["pitch"]
    return out


def wedge_skirt():
    """PIP_WEDGE_GUARD=skirt: the TPU 95A comb skirt on the yaw hood's inboard face and top edge (roll-module frame, rides
    on the roll output). One TPU print, ≈ 69 × 39 × 83 mm, with its 12 push-in pins (SKIRT_PINS, D31) on the hood side;
    printed on its inboard-face fin tips, hood side up."""
    if not _SKIRT:
        from .. import swept
        mv, st, o, _, _ = swept.joints()["roll"]
        k = WEDGE_SKIRT
        x0, x1, y0, y1, z0, z1 = _hood_box()
        xc, yc, zc = (x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2
        grow = lambda e: Pos(xc, yc, zc) * soft_box(x1 - x0 + 2 * e, y1 - y0 + 2 * e, z1 - z0 + 2 * e, 14 + e, 8 + e)
        env = grow(0.0)                                                                          # the hood's outer solid
        H, sh = k["fin_h"], k["sheet"]
        ya, yb, za, zb = y0 - H - 1, y0 + k["top_w"], z0, z1 + H + 1
        region = Pos((k["x"][0] + k["x"][1]) / 2, (ya + yb) / 2, (za + zb) / 2) * Box(k["x"][1] - k["x"][0], yb - ya, zb - za)
        sheet = (grow(sh) - env) & region
        shell = (grow(H) - env) & region
        fins = None
        for x in _skirt_fin_x():
            f = Pos(x - k["wall"] / 2, (ya + yb) / 2, (za + zb) / 2) * Box(k["wall"], yb - ya, zb - za)
            fins = f if fins is None else fins + f
        sk = (shell & fins) + sheet
        g = k["clear"]
        cut = [p for _, p in st] + [p for n, p in mv if n == "roll_arm_rear"]
        for p in cut:
            for d in [(0, 0, 0)] + [tuple(sg * g * (i == j) for i in range(3)) for j in range(3) for sg in (1, -1)]:
                sk = _cut_main(sk, Pos(*d) * p)
        for c, size in _skirt_crush_boxes(st, o):                                               # no TPU where it would be crushed
            sk = _cut_main(sk, Pos(*c) * Box(*size))
        sk = _main(sk)
        # W24a (build guide: the skirt sat ≈ 0.5 mm³ into the yaw can, 1.0–1.6 mm on the hood's way down): under the hood's
        # rounded foot (bottom edges r 8) the sheet and fins followed the hood inward, a 0.2 mm sliver of TPU at the foot reaching
        # y0 + 9 (inside the hood's footprint, on the top plate beside the can). Nothing of the skirt belongs inboard of the hood's
        # inboard face down there: it is trimmed at that face over the fillet's height (roots there go to "trimmed", never crushed).
        sk = _cut_main(sk, Pos(xc, y0 + 50.0, (z0 - 5.0 + z0 + SKIRT_FOOT_TRIM) / 2) * Box(400.0, 100.0, SKIRT_FOOT_TRIM + 5.0))
        for site in skirt_pin_sites():                                                          # D31 attachment: push-in pins (inside the hood)
            sk = sk + _pin_frame(site) * skirt_pin()
        _SKIRT.append(_main(sk))
    return _SKIRT[0]


# D31 attachment (2026-11-28): how the skirt is held on the PETG hood. TPU-to-PETG adhesion is poor (no fusion between
# the two; a glued joint would also make the skirt a hood-plus-skirt replacement), and anything rigid on the hood's
# outer face is ruled out: a stud or rail head on the inboard face stands inside the 25.5 mm hood-to-torso gap that
# closed cover_yaw × torso_shell (W20a), and on the top it eats the 0.2 mm the skirt's folded stack has left against the
# ferrule rim (pinch_skirt.md stack margin). So the skirt carries its own fasteners and nothing outside the hood changes:
# SKIRT_PINS integral TPU 95A push-in pins (Ø3 stem through the 2.2 mm wall, a barbed cone head Ø5.4 that snaps behind it)
# on the sheet's hood side, into Ø3.2 holes in the hood (the only hood change). The skirt is fitted and replaced from
# outside with the arm assembled: peel it off pin by pin and press a new one on (each pin pushed home through the slot
# between two fins, or at a fin root, with a blunt 3 mm tool). Inside, a head may sit only where the hood clears the yaw
# can by more than its height plus SKIRT_PIN["clear_min"]: the can stands 3.0 mm inside the wall over x −95…−64 above
# z −34 and under the whole top strip west of x −56, so the pins form a bottom row (z −40, where the can's lower body
# steps in, ≥ 3.6 mm), a rear column astride the last fin (x −96.8: the sheet runs out at x −100), a front column (x −58.8, −46.8) and two on the
# rounded edge at 45° (x −52.8, −46.8), every one in a slot centre except the rear pair; the 33 mm × 50 mm middle above
# the bottom row is held on three sides by the comb (fins 10 mm deep in the y–z plane stiffen the L section) and has no
# pin (ESTIMATE: it can lift a few mm under a finger pulling a fin, not come off). Loads (skirt_attachment()): the brief's
# ≈ 2 N per 10 mm of fin (pinch_skirt.md: 2.1 N), a finger 20 mm wide laying 4 fins over (shear and a fin-root moment
# reacted across the 12 mm pin row), a static part laying fins over (pushes the sheet onto the hood; its drag is shear) and
# a 20 N tug on a fin (two pins). Retention per pin is SKIRT_PIN["hold_n"] (ESTIMATE until a coupon: 6 pins in a 2.2 mm
# PETG plate, pull-out ≥ 20 N, push-in ≤ 40 N, 5 refits). Print: the skirt on its inboard-face fin tips, hood side up
# (inboard pins straight up, edge pins at 45°, the top strip and its fins standing as vertical walls; supports only under
# the 2 front-corner fins that do not reach the bed), the hood top down (open foot up; its Ø3.2 holes print horizontal
# and at 45°, ream to Ø3.2).
SKIRT_PIN = dict(stem=3.0, hole=3.2, head=5.4, tip=2.4, head_h=2.5, into_sheet=0.4, clear_min=2.0, re=8.0,
                 hold_n=20.0, push_n=40.0, tug_n=20.0, finger_w=20.0, row_pitch=12.0)
SKIRT_PINS = ([("face", x, -40.0) for x in (-94.8, -82.8, -70.8, -58.8, -46.8)]          # bottom row (slot centres)
              + [("face", -96.8, z) for z in (6.0, -16.0)]                                 # rear column, astride the last fin
              + [("face", -58.8, 6.0), ("face", -58.8, -16.0), ("face", -46.8, -16.0)]   # front columns
              + [("edge", x, 45.0) for x in (-52.8, -46.8)])                               # the r 8 top-inboard edge, at 45°


def skirt_pin_sites():
    """[(c, n, θ)]: each pin's root on the hood's outer surface (roll-module frame), the outward normal there and the
    rotation about X (deg) that turns +Z into −n (the pin's axis, pointing into the hood)."""
    x0, x1, y0, y1, z0, z1 = _hood_box()
    re = SKIRT_PIN["re"]
    out = []
    for kind, x, v in SKIRT_PINS:
        a = 0.0 if kind == "face" else v
        t = math.radians(a)
        c = (x, y0, v) if kind == "face" else (x, y0 + re - re * math.cos(t), z1 - re + re * math.sin(t))
        out.append((c, (0.0, -math.cos(t), math.sin(t)), -(90.0 + a)))
    return out


def _pin_frame(site):
    c, _, th = site
    return Pos(*c) * Rot(th, 0, 0)


def skirt_pin():
    """One push-in pin in its own frame (+Z into the hood, z 0 on the hood's outer face): the stem from 0.4 mm inside the
    sheet through the wall, the barbed cone head behind it."""
    from build123d import Cone
    k = SKIRT_PIN
    stem = Pos(0, 0, -k["into_sheet"]) * Cylinder(k["stem"] / 2, WALL + k["into_sheet"], align=MIN)
    return stem + Pos(0, 0, WALL) * Cone(k["head"] / 2, k["tip"] / 2, k["head_h"], align=MIN)


def _pin_holes(h):
    """The hood with the Ø3.2 holes the skirt's pins go through."""
    for site in skirt_pin_sites():
        h = _cut_main(h, _pin_frame(site) * Pos(0, 0, -1.0) * Cylinder(SKIRT_PIN["hole"] / 2, WALL + 2.0, align=MIN))
    return h


def skirt_attachment():
    """Check of the D31 attachment (python -m rnd.parts.covers → docs/rnd/skirt_attach.md): per pin, the hood wall and the
    skirt's sheet present round it, and the head's clearance to every part riding with the hood (the yaw cartridge, the
    yaw block, the rear clevis arm); then the pin loads against SKIRT_PIN["hold_n"]."""
    from build123d import Cone, Vector
    from . import roll
    k, W = SKIRT_PIN, WEDGE_SKIRT
    sk, hood = wedge_skirt(), _yaw_hood()
    ride = [(n, p) for n, p, _ in roll.module() if n in roll.ROLL_OUT or n.startswith("yaw_")]
    rows = []
    for site, (kind, x, v) in zip(skirt_pin_sites(), SKIRT_PINS):
        c, n, _ = site
        c, n = Vector(*c), Vector(*n)
        a = Vector(1, 0, 0)
        b = n.cross(a)
        ring = lambda r, s: [c + n * s + (a * math.cos(q) + b * math.sin(q)) * r for q in [2 * math.pi * i / 8 for i in range(8)]]
        sheet = all(sk.is_inside(p) for p in ring(k["hole"] / 2 + 1.0, W["sheet"] / 2))        # the sheet round the stem
        wall = all(hood.is_inside(p) for p in ring(k["hole"] / 2 + 1.0, -WALL / 2))            # the hood wall round the hole
        hole = not hood.is_inside(c - n * (WALL / 2))
        head = _pin_frame(site) * Pos(0, 0, WALL) * Cone(k["head"] / 2, k["tip"] / 2, k["head_h"], align=MIN)
        best = (99.0, "")
        for nm, p in ride:
            hb, pb = head.bounding_box(), p.bounding_box()
            if (hb.min.X > pb.max.X + 10 or pb.min.X > hb.max.X + 10 or hb.min.Y > pb.max.Y + 10 or pb.min.Y > hb.max.Y + 10
                    or hb.min.Z > pb.max.Z + 10 or pb.min.Z > hb.max.Z + 10):
                continue
            d = head.distance_to(p)
            if d < best[0]:
                best = (d, nm)
        rows.append(dict(kind=kind, x=x, at=v, sheet=bool(sheet), wall=bool(wall), hole=bool(hole), clear=float(best[0]), nearest=best[1],
                         ok=bool(sheet and wall and hole and best[0] >= k["clear_min"])))
    q = 0.2                                                       # N per mm of fin bent over (the brief's ≈ 2 N per 10 mm)
    nf = math.ceil(k["finger_w"] / W["pitch"])                    # fins under a finger
    f_lat = nf * q * k["finger_w"]                                # finger laying nf fins over along its width
    loads = dict(
        finger_shear=f_lat / 2,                                   # two pins within a row pitch of the patch
        finger_peel=f_lat * W["fin_h"] / k["row_pitch"],          # fin-root moment across the pin row, on one pin
        static_drag=1.0 * q * 30.0 * 3 / 3,                       # a static part laying 3 fins over 30 mm, μ 1.0, three pins (no peel: it pushes the sheet on)
        tug=k["tug_n"] / 2)
    worst = max(loads.values())
    mass = sum((_pin_frame(s) * skirt_pin()).volume for s in skirt_pin_sites()) * 1.21e-3
    return dict(pins=rows, n=len(rows), ok=all(r["ok"] for r in rows) and worst * 1.5 <= k["hold_n"], loads=loads, worst=worst,
                sf=k["hold_n"] / worst, mass_g=mass, rule=dict(k), fins_under_finger=nf,
                print={n: _print_stats(p, PRINT_UP[n], fins=n == "skirt") for n, p in (("skirt", sk), ("hood", hood))})


PRINT_UP = {"skirt": (0.0, 1.0, 0.0), "hood": (0.0, 0.0, -1.0)}   # build direction in the roll-module frame (skirt_attachment)


def _print_stats(part, up, fins=False):
    """Down-facing area steeper than 45° off the bed (bridges included), bed contact, and (fins=True) each fin's lift off
    the bed."""
    import numpy as np
    import trimesh
    v, t = part.tessellate(0.1, 0.2)
    m = trimesh.Trimesh(np.array([(q.X, q.Y, q.Z) for q in v]), np.array(t))
    u = np.asarray(up, float)
    h, c, dn = m.vertices @ u, m.triangles_center @ u, m.face_normals @ u
    bed = h.min()
    out = dict(up=list(up), overhang_mm2=float(m.area_faces[(dn < -math.cos(math.radians(45))) & (c > bed + 0.3)].sum()),
               bed_mm2=float(m.area_faces[(dn < -0.99) & (c <= bed + 0.3)].sum()), area_mm2=float(m.area))
    if fins:
        V, w = m.vertices, WEDGE_SKIRT["wall"]
        out["fins_off_bed"] = [(x, float((V[(V[:, 0] <= x + 0.01) & (V[:, 0] >= x - w - 0.01)] @ u).min() - bed)) for x in _skirt_fin_x()]
    return out


def skirt_attach_report(r=None):
    """docs/rnd/skirt_attach.md + .json from skirt_attachment()."""
    import json
    from pathlib import Path
    r = r or skirt_attachment()
    docs = Path(__file__).resolve().parents[2] / "docs" / "rnd"
    k = r["rule"]
    L = ["# Wedge skirt attachment, D31 (generated by `python -m rnd.parts.covers`)", "",
         "The TPU 95A comb skirt (covers.wedge_skirt, PIP_WEDGE_GUARD=skirt) is held on the PETG yaw hood by "
         f"**{r['n']} integral push-in pins**: Ø{k['stem']:g} stem through the {WALL:g} mm hood wall, a barbed cone head "
         f"Ø{k['head']:g} → Ø{k['tip']:g} × {k['head_h']:g} mm that snaps behind it, into Ø{k['hole']:g} holes in the hood "
         "(the only hood change). No bond (TPU-to-PETG adhesion is poor and a glued skirt is a hood-plus-skirt replacement), "
         "nothing rigid on the hood's outer face (it would stand inside the 25.5 mm hood-to-torso gap and the skirt's 0.2 mm "
         "stack margin). Fitted and replaced from outside with the arm assembled: peel off pin by pin, press the new one on "
         "(each pin through the slot between two fins, or astride the last fin, with a blunt 3 mm tool).", "",
         f"**Result: {'✅' if r['ok'] else '❌'}** every pin has the hood wall and the skirt's sheet round it and its head ≥ "
         f"{k['clear_min']:g} mm from every part riding with the hood (smallest {min(p['clear'] for p in r['pins']):.1f} mm); "
         f"worst pin load {r['worst']:.1f} N against {k['hold_n']:g} N retention (SF {r['sf']:.1f}, ≥ 1.5 asked; ESTIMATE until "
         f"the coupon below). Pins {r['mass_g']:.1f} g per skirt. The skirt's outer shape is unchanged, so its soft-guard rule "
         "(rnd/pinch.py item 7: wall, slots, no TPU crushed) and the probe sweep see the same skirt; the Ø3.2 holes are far "
         "below the Ø12 probe.", "",
         "| Pin | Where (roll-module frame) | Sheet round it | Hood wall round it | Head clearance (mm) | Nearest part | |",
         "|---|---|---|---|---|---|---|"]
    for i, p in enumerate(r["pins"], 1):
        where = f"inboard face x {p['x']:g}, z {p['at']:g}" if p["kind"] == "face" else f"top-inboard edge (r 8) x {p['x']:g}, {p['at']:g}°"
        L.append(f"| {i} | {where} | {'yes' if p['sheet'] else 'no'} | {'yes' if p['wall'] and p['hole'] else 'no'} | "
                 f"{p['clear']:.1f} | {p['nearest']} | {'✅' if p['ok'] else '❌'} |")
    ld, nf = r["loads"], r["fins_under_finger"]
    L += ["", "**Why there is no pin in the middle:** over x −95…−64 above z −34, and under the whole top strip west of x −56, "
          "the yaw can stands 3.0 mm inside the hood wall: no head fits there with 2 mm to spare. That ≈ 33 × 50 mm field is held "
          "on three sides (bottom row, rear and front columns) and the comb stiffens it (each fin is a 10 mm deep TPU plate in the "
          "y–z plane); a finger pulling a fin there lifts the sheet a few mm (ESTIMATE), it does not come off.", "",
          "## Loads (per pin, ESTIMATE)", "",
          "Basis: the brief's ≈ 2 N per 10 mm of fin bent over (rnd/pinch.py soft-guard row: 2.1 N), TPU 95A.", "",
          "| Case | Model | N per pin |", "|---|---|---|",
          f"| finger, sideways | a {k['finger_w']:g} mm finger lays {nf} fins over along its width: {nf * 0.2 * k['finger_w']:.0f} N, "
          f"shared by 2 pins | {ld['finger_shear']:.1f} shear |",
          f"| finger, fin-root moment | that force × the {WEDGE_SKIRT['fin_h']:g} mm fin height across the {k['row_pitch']:g} mm pin "
          f"row, on one pin | {ld['finger_peel']:.1f} tension |",
          f"| static part lays fins over | pushes the sheet onto the hood (no peel); drag μ 1.0 on 3 fins × 30 mm, 3 pins | {ld['static_drag']:.1f} shear |",
          f"| tug on a fin | {k['tug_n']:g} N outward, 2 pins | {ld['tug']:.1f} tension |", "",
          f"Capacity: pull-out ≥ {k['hold_n']:g} N, push-in ≤ {k['push_n']:g} N per pin (design targets, ESTIMATE: the head's "
          "1.1 mm undercut on Ø3.2 has to fold back to pass). Stem shear (Ø3 TPU, ≈ 15 MPa) ≈ 100 N and PETG bearing are not "
          "limiting. **Coupon (proposed):** 6 pins printed as below on a TPU strip, a 2.2 mm PETG plate with Ø3.2 holes printed "
          f"horizontal; push-in ≤ {k['push_n']:g} N, pull-out ≥ {k['hold_n']:g} N each, 5 refits without a pin tearing.", "",
          "## Print orientation", ""]
    ps, ph = r["print"]["skirt"], r["print"]["hood"]
    off = [f"x {x:g} (+{d:.1f} mm)" for x, d in ps["fins_off_bed"] if d > 0.2]
    L += [f"- **Skirt (TPU 95A):** on its inboard-face fin tips, hood side up (build +Y). The inboard-face pins print straight up, "
          "the two edge pins at 45°; the top strip and its fins stand as vertical walls; the sheet bridges the 4.4 mm slots. "
          f"Bed contact {ps['bed_mm2']:.0f} mm²; down-facing area past 45° {ps['overhang_mm2']:.0f} of {ps['area_mm2']:.0f} mm² "
          f"(mostly the slot bridges). Fins that do not reach the bed: {', '.join(off) or 'none'}; support those only.",
          f"- **Hood (PETG):** top down, open foot up (build −Z). Bed contact {ph['bed_mm2']:.0f} mm², down-facing area past 45° "
          f"{ph['overhang_mm2']:.0f} of {ph['area_mm2']:.0f} mm². The pin holes print horizontal (inboard face) and at 45° (edge): "
          "ream to Ø3.2.", "",
          "Spacing: the pins sit inside the hood, among parts that all ride on the roll output (no relative motion), so they add "
          "no swept or pinch row; the clearance column is to the yaw can, can cap, motor, tension ring, yaw block and rear clevis arm."]
    (docs / "skirt_attach.md").write_text("\n".join(L) + "\n")
    (docs / "skirt_attach.json").write_text(json.dumps(r, indent=1, default=float))
    return r


def skirt_roots():
    """[(x, y, z, (nx, ny, nz), kind)] root points of the comb skirt on the hood surface (roll-module frame) with the
    hood's outward normal there: kind "fin" at each fin's mid-plane, "sheet" half a pitch behind it; every ≈ 1 mm along the
    inboard face (−Y), the rounded top-inboard edge (r 8) and the top strip (+Z)."""
    k = WEDGE_SKIRT
    x0, x1, y0, y1, z0, z1 = _hood_box()
    re = 8.0
    path = [(y0, float(z), (0.0, -1.0, 0.0)) for z in range(int(math.ceil(z0)), int(z1 - re))]
    for a in range(0, 91, 8):
        t = math.radians(a)
        path.append((y0 + re - re * math.cos(t), z1 - re + re * math.sin(t), (0.0, -math.cos(t), math.sin(t))))
    path += [(float(y), z1, (0.0, 0.0, 1.0)) for y in range(int(y0 + re) + 1, int(y0 + k["top_w"]) + 1)]
    out = []
    for x in _skirt_fin_x():
        for xx, kind in ((x - k["wall"] / 2, "fin"), (x - k["wall"] - (k["pitch"] - k["wall"]) / 2, "sheet")):
            dy = 0.0 if xx <= x1 - 14 else 14 - math.sqrt(max(0.0, 14 ** 2 - (xx - (x1 - 14)) ** 2))   # the hood's front-inboard corner (r 14)
            out += [(xx, y + (dy if n[1] < -0.5 else 0.0), z, n, kind) for y, z, n in path]
    return out


def skirt_stack(kind="fin"):
    """Thickness (mm) the skirt needs between the hood and a static part where it is pushed flat: the backing sheet plus,
    at a fin, the fins laid over each other (fin height / pitch layers, ≥ 1)."""
    k = WEDGE_SKIRT
    if kind == "sheet":
        return k["sheet"] + 1.0
    return k["sheet"] + k["wall"] * max(1.0, k["fin_h"] / k["pitch"])


def _skirt_field(st, o, step=2.5):
    """Nearest static distance (mm) from each skirt root point over the roll range: (roots, array [root, angle], angles)."""
    import numpy as np
    import trimesh
    from scipy.spatial import cKDTree
    from ..twin import JR
    S = []
    for _, p in st:
        v, t = p.tessellate(0.4, 0.3)
        m = trimesh.Trimesh(np.array([(q.X, q.Y, q.Z) for q in v]), np.array(t), process=False)
        S.append(trimesh.sample.sample_surface(m, max(40, int(m.area * 1.0)), seed=11)[0])
    tree = cKDTree(np.concatenate(S))
    R = skirt_roots()
    P = np.array([r[:3] for r in R])
    c = np.asarray(o, float)
    ang = np.arange(JR["roll"][0], JR["roll"][1] + 1e-6, step)
    G = np.empty((len(P), len(ang)))
    for j, a in enumerate(ang):
        t = math.radians(a)
        M = np.array([[1, 0, 0], [0, math.cos(t), -math.sin(t)], [0, math.sin(t), math.cos(t)]])
        G[:, j] = tree.query((P - c) @ M.T + c)[0]
    return R, G, ang


def _skirt_crush_boxes(st, o):
    """[(centre, size)] boxes cut out of the skirt: a fin (or the sheet between two fins) wherever a static part comes
    closer to the hood than skirt_stack() at some roll angle (1° steps), ± 2 mm along the surface, through the fin's height
    (from the sheet's face up when the sheet alone still fits there)."""
    k = WEDGE_SKIRT
    R, G, _ = _skirt_field(st, o, step=1.0)
    gmin = G.min(1)
    boxes, prev = [], None
    for i, ((x, y, z, n, kind), g) in enumerate(zip(R, gmin)):
        if g >= skirt_stack(kind):
            continue
        h = (k["wall"] + 0.6 if kind == "fin" else k["pitch"] - k["wall"]) / 2
        L = k["fin_h"] + 2.0
        s0 = k["sheet"] + 0.05 if kind == "fin" and g >= skirt_stack("sheet") else -2.0   # keep the sheet under a fin if it fits
        ys, zs = (y + n[1] * s0, y + n[1] * L), (z + n[2] * s0, z + n[2] * L)
        b = [x - h, x + h, min(ys) - 2.0 * (abs(n[1]) < 0.9), max(ys) + 2.0 * (abs(n[1]) < 0.9), min(zs) - 2.0 * (abs(n[2]) < 0.9), max(zs) + 2.0 * (abs(n[2]) < 0.9)]
        if prev is not None and prev[0] == i - 1 and prev[1] == (x, kind, s0 > 0):            # merge along the surface
            c = boxes[-1]
            boxes[-1] = [min(c[0], b[0]), max(c[1], b[1]), min(c[2], b[2]), max(c[3], b[3]), min(c[4], b[4]), max(c[5], b[5])]
        else:
            boxes.append(b)
        prev = (i, (x, kind, s0 > 0))
    return [(((b[0] + b[1]) / 2, (b[2] + b[3]) / 2, (b[4] + b[5]) / 2), (b[1] - b[0], b[3] - b[2], b[5] - b[4])) for b in boxes]


def wedge_skirt_rule():
    """Declared for rnd/pinch.py (the soft-guard rule there): the skirt's part-name suffix, joint, wall, fin pitch, fin
    height and the fin bending stiffness input."""
    k = WEDGE_SKIRT
    return dict(part="cover_yaw_tpu_skirt", joint="roll", wall=k["wall"], pitch=k["pitch"], fin_h=k["fin_h"], E_mpa=k["E_mpa"])


# Roll nips (R17; 2026-11-28 pass, rnd/pinch.py):
# - Front, closed: roll_outflange × roll_gim_housing and yaw_block × roll_gim_housing by the static collar on the motor
#   face (roll_front_collar, above); yaw_block × roll_link and yaw_band × roll_link by raising the roll link's frame and
#   ferrule boss in front of the side block (roll.FRONT_FRAME) and turning its spring bar up (roll.SPR_BAR_ANG). The
#   lesson: a rotating cell passes only if static stays within 8 mm of it at every angle (a surface of revolution round
#   it) or never comes within 25 mm; a flat static wall beside a rotating round boss fails both ways.
# - Rear: cover_yaw × roll_gim_housing closed (R17, 2026-11-28). Root cause was the two W13 hard-stop bushes 8 mm proud of
#   the rear plate (the only non-round static feature in front of the hood; every hood cell within 25 mm saw them come
#   and go, and the hood had to be cut 9.5 mm back from the plate round their sweep). The stop moved inside the front
#   collar (roll.FRONT_STOP), the rear plate is flat and the hood's front is squared 3.5 mm off it (HOOD_FRONT): the row
#   now holds 3.5 mm at every angle. (A round-fronted hood, tried earlier, was worse: 10–18 mm walls.)
# - Rear, still open: cover_yaw × roll_link and cover_yaw × ferrule_m (people near too). The row minima shown in pinch.md
#   are the worst cell only: per cell (W18 diagnostic, 2026-11-28) the hood's inboard wall (y 14.3, x −131 … −29.5) has
#   cells running 1–2 → 11–23 mm and 7 → 26 mm over the roll range, not ones just over the 8 mm line. Cause: the static
#   faces within 25 mm of it (the ferrule's back face and rim, the boss, the frame) are planes parallel to the roll axis,
#   and a point that turns about the axis changes its distance to such a plane at every angle; only static faces normal
#   to the axis (the rear plate, the side block's −X face: the hood front's 3.5 mm row holds) or round about it keep a gap.
#   No rigid guard fixes it: a static guard round about the roll axis has to be a full ring (a sector has ends, and the
#   hood's sweep, 48 … 312° of the output frame plus the 115° roll range, covers every angle), and a full ring can only
#   live inside r 52 (the yaw block's top plate sweeps there), while the hood and the ferrule share the band r 51 … 73 in
#   x −45.5 … −29.5. A box study (the hood moved outboard by dy, gap to the ferrule + boss over −15 … 100°): dy 10 / 20 / 30
#   mm gives 4.9 / 12.1 / 18.2 mm (18.2 at +100°, where the hood's top passes over the roll link's top), so even a yaw
#   cartridge ≈ 30 mm outboard (≈ 21° about the yaw axis on the same 315-5M belt) does not reach 25 on its own. Options
#   for an owner call: ROLL_Y + ≈ 23–30 mm, or a soft (TPU) skirt plus the D23 (5) force limit. W20 (2026-11-28): the
#   skirt is built behind PIP_WEDGE_GUARD=skirt (wedge_skirt above; rnd/pinch.py item 7 lists both rows as soft-guarded,
#   the gate still counts them). ROLL_Y estimate (scratch study, hood + roll output + the link's far side moved out, the
#   ferrule and the link's boss kept; no CAD rebuild): + 23 mm takes the hood > 25 mm off the ferrule (that row closes) but
#   leaves cover_yaw × roll_link at 9.3 … 11.2 (the link's rear corner) and cells at 14 … 16 (near-shear, 1.2–1.9 mm swing);
#   + 30 mm: 3.8 … 10.2 at the link's lower rear corner. Neither closes the link row without reshaping the link; R5 door stow
#   W(45°) 560 → ≈ 577 (+ 23) / 583 (+ 30) mm by a twin re-search (≤ 570 allowed), W(0°) floor 644 → ≈ 690 / 704.
# - Inboard wedge (yaw block / band × ferrule, 2.6 / 2.7 mm at −15°): arm part against arm part, closed with people near
#   by the D25 soft limit (≥ +5°). Full-range fixes: a roll hard stop at ≥ +5° (R16 across-body 71 → 49 %) or ROLL_Y + 23
#   mm.
# - Shoulder–torso (pitch, W18 2026-11-28): roll_link × torso_shell closed by the front frame moved outboard (roll.FRONT_FRAME,
#   26 mm off the torso wall), yaw_band × torso_shell by the band's inboard face (roll.BAND_IN, 25.5 mm). W20 (2026-11-28):
#   cover_yaw × torso_shell (19.3 … 27.8) closed: the yaw can's rear-cap lugs turned from ±90° to ±125°
#   (cartridge_m.CAP_SITES["yaw"]), so the can's inboard side is the r 43.3 sleeve and the hood's inboard wall is at y 20.5,
#   25.5 off the torso (_hood_box). PIP_TORSO_RECESS was not needed. Side effect: the hood face now stands 8.5 mm (was 2.3)
#   off the roll link's ferrule boss at roll 0 (the wedge rows above: cover_yaw × ferrule_m 1.9 … 9.4 → 5.8 … 8.3,
#   cover_yaw × roll_link 0.8 … 9.1 → 3.1 … 19.1).
def roll_frame():
    """Concept: rides on the roll output: a sleeve round the whole yaw block (both plates, the belt, the yaw
    cartridge, its KX collar and torque fork), open at the top (the clevis arms) and the bottom (the yaw flange).
    Inline roll (default): the yaw-cartridge hood (_yaw_hood); the old sleeve's top followed ZF + ZC and it engulfed the
    roll link and motor (≈ 30 cm³ of overlap)."""
    from . import roll
    if roll.INLINE:
        from ..params import WEDGE_GUARD
        return [("cover_yaw", _yaw_hood(), "white")] + ([("cover_yaw_tpu_skirt", wedge_skirt(), "dark")] if WEDGE_GUARD == "skirt" else [])
    z0, z1 = roll.P2[0] - 4, roll.ZF + roll.ZC + 14
    c = Pos(-38, roll.ROLL_Y, (z0 + z1) / 2) * soft_shell(198, 122, z1 - z0, 46, 18, 2.2)
    c -= Pos(-38, roll.ROLL_Y, z0) * Box(194, 118, 6)
    c -= Pos(0, roll.ROLL_Y, z1) * Box(80, 70, 8)                                       # clevis arms rise through the top
    return [("cover_yaw", c, "white")]


# ---------------------------------------------------------------------------------------------- elbow + forearm
# R17 (2026-11-28, rnd/pinch.py: arm_e_can 343 mm², arm_e_can_cap 131 mm² exposed). The elbow bay dome was still the
# loop-23 concept box (104 × 40 × 104, soft corners r 19.6): it ran 0.3 mm³ into the can, the encoder bracket, the elbow
# shaft and the housing, and near the housing face its rounded corners pulled in to |x| ≈ 42 while the GIM6010 can's
# flange ears (r 49.7, horizontal) stand out to |x| 49.5, 0.5 mm wider than the housing: the probe reached the ears and
# the rear cap's rim through the four corners. Now a cylinder about the cartridge axis, 1.8 mm round the ears, closed
# 4 mm behind the rear cap, running on 14 mm past the housing's −Y face as a skirt beside its ±X faces (2.5 mm off them),
# cut by the housing envelope (+0.3), the upper bone itself, the encoder bracket and board (+1) and the elbow shaft's
# Ø44 end: the openings left are ≤ 2.5 mm. 4 × M3 bosses at r 47.6 between the ears (±45°, ±135°, where the can is r 43.3);
# their screws go into heat-set inserts in the housing's −Y wall, as the concept's (still to draw in arm.py).
ELBOW_DOME = dict(clear=1.8, end_gap=4.0, skirt=14.0, boss_r=47.6, boss_d=7.6, boss_ang=(45.0, 135.0, 225.0, 315.0), boss_y1=None)
# W37a (D20): at r 47.6 the 4 bosses ran through the Ø102.6 can, its rear cap and the motor (cover_elbow_bay × e_can 813 /
# × e_can_cap 326 / × e_motor 744 mm³; no check looked at a cover against the arm's own internals). They move out to r 56
# (0.9 mm off the can sleeve, r 51.3) at ±70° / ±110° from the bottom: 20° from the rear-cap lugs (±90°, r ≤ 57.5) and 30°
# from the flange ears (±40° / ±140°, r 56); there the housing's −Y face is its rounded vertical corner, so each boss runs on
# to y −40 and is cut to the housing envelope + 0.3, as the dome is.
from ..params import BASELINE as _BL
if _BL.arm.arm_motors == "d20":                                                     # = arm.D20
    ELBOW_DOME.update(boss_r=56.0, boss_ang=(70.0, 110.0, 250.0, 290.0), boss_y1=-40.0)
# W40a (D20, rnd.pinch R17): (1) at pitch 60 the dome's top rear corner (y −81.6, z −55.3) came 17.4 mm from the torso shell
# (tier 1; the torso lies along ≈ (0, −0.72, 0.69) in the arm frame there). The D20 dome (r 61.7, 6 mm further back than the
# GIM6010's) stood ≈ 9.5 mm proud of the W36a pod chamfer along that line. `rear_chamfer` cuts the dome's top rear corner on
# planes n·p = c (n unit, outer face; the inner face `wall` 2.0 behind it), each 1.0 mm (the static spacing target) off the
# can's rear top edge (y −75.4, r 51.3): one square to that line (edge n·p 8.96), one tilted 0.15 toward −x, where the torso
# is nearer (edge 9.67). The elbow leads behind the can (ELB / EEN at |x| 20…41, y −77, r ≤ 56) stay ≥ 0.6 mm inside it.
# Pitch 60 gap 17.4 → 25.9 mm (rnd.pinch; the cover can be no nearer the can, so ≈ 26 is the most this corner gives).
# (2) The elbow can was exposed (57 / 83 mm²) through the pocket over the housing top between the node fence (y −42), the
# neck gussets (±45°) and the neck socket: the can's top is 2.7 mm under the skin there, inside the Ø12 probe's reach
# through a thin wall. `lid` carries the pod's top on toward +Y over that pocket (and over the node lead in its groove), at
# the pod top's height (0.8 mm over the gussets, 0.3 over the fence, so the cover still slides on from −Y), cut round the
# neck socket outside the bone-tie clamp ring and its nuts (r 29.6; the lid stops at r 31).
    ELBOW_DOME.update(rear_chamfer=dict(wall=2.0, planes=[((0.0, -0.722, 0.692), 11.96), ((-0.15, -0.722, 0.692), 12.67)]))
    ELBOW_POD_LID = dict(x=(-44.0, 44.0), y1=-20.0, r_neck=31.0)
else:
    ELBOW_POD_LID = None
# W33c (guide v5: the elbow node's two plugs had no room in the neck tube, 77 interferences): the elbow node moves out of the
# neck onto the housing's top edge on the −Y side, and the bay cover grows a pod over it (ELBOW_POD, arm frame, outer box; the
# housing and the bone are cut out of it as from the dome; it is open on +Y and closes on a fence on the bone, arm.NODE_FENCE,
# because the cover slides on from −Y over the plugged node). The cartridge lead (L-ELB) and the encoder lead (L-EEN) come up the
# bay and plug into the node's two faces along ±X, with the bay open (guide 11.7); the pod closes over them with the cover
# (16.2). It stays inside the dome's own y span (the torso side), so it comes no nearer the torso than the dome did.
# W36a (rnd.pinch, R17): the pod's inner cut opens the dome's top down to z −96 for the leads, but its ±X walls stopped at z −78,
# so a Ø12 probe went in sideways between their bottom edge and the dome (|x| ≥ 49.8, z −96…−78; the can's top and the motor,
# 663/691 mm²). The ±X and −Y walls now run down to `wall_z0` (z −117, where the dome's outside reaches |x| 52) and close on
# the dome; the pocket between them and the dome's shoulders stays hollow. And the pod's top −Y edge came 17.9 mm from the
# torso shell at pitch 60 (a tier-1 nip): it is chamfered on the plane `chamfer` (y, z: from z −62.5 on the −Y face to y −59.5
# on the top), ≥ 27 mm from the torso at pitch 60 (the gap grows ≈ 0.85 mm per mm in +y and 0.6 per mm down); the node's
# plugs (y −60.5, z −62) and its leads stay inside.
ELBOW_POD = dict(x=(-52.0, 52.0), y=(-71.6, -44.3), z=(-78.0, -46.0), wall=2.2,   # open on +Y: it closes on the bone's fence (arm.NODE_FENCE)
                 cut_z0=-96.0, wall_z0=-117.0, chamfer=((-71.6, -62.5), (-59.5, -46.0)))


def _elbow_dome():
    from . import arm
    from .belt_stage import bolted_stage_v4
    from .encoder import elbow_parts
    c = ELBOW_DOME
    zS = -arm.ELBOW_Z + arm.BELT_C
    st = {n: p for n, p, _ in bolted_stage_v4(arm.STAGE, 20, "e_", arm.MOT, arm.EAR_SITE)}
    can = st["e_can"] + st["e_can_cap"]
    import numpy as np
    v = np.array([(q.X, q.Y, q.Z) for q in can.vertices()])
    r_can = float(np.hypot(v[:, 0], v[:, 2] - zS).max())                            # ears (49.7)
    y_can = float(v[:, 1].min())                                                   # rear cap face (−65.4)
    ri, ye = r_can + c["clear"], y_can - c["end_gap"]
    y_top = -arm.HOUSING["y"] / 2 + c["skirt"]                                     # skirt end beside the housing's ±X faces
    ax = lambda y0, r, L: Pos(0, y0, zS) * Rot(-90, 0, 0) * Cylinder(r, L, align=MIN)
    shell_o, shell_i = ax(ye - WALL, ri + WALL, y_top - ye + WALL), ax(ye, ri, y_top - ye + 1)
    if c.get("rear_chamfer"):                                                        # W40a: the top rear corner off the torso (pitch 60)
        rc = c["rear_chamfer"]
        for n_, co in rc["planes"]:
            u = np.array(n_, float) / np.linalg.norm(n_)
            # {u·p > off}: a 400 box whose +Z face lies on the plane (Rot turns +Z onto u)
            ry, rx = math.degrees(math.atan2(u[0], math.hypot(u[1], u[2]))), math.degrees(math.atan2(-u[1], u[2]))
            hs = lambda off: Pos(*(u * (off + 200))) * Rot(rx, 0, 0) * Rot(0, ry, 0) * Box(400, 400, 400)
            shell_o, shell_i = shell_o - hs(co), shell_i - hs(co - rc["wall"])
    d = shell_o - shell_i
    for a in c["boss_ang"]:
        t = math.radians(a)
        x, z = c["boss_r"] * math.sin(t), zS - c["boss_r"] * math.cos(t)
        y1 = c["boss_y1"] if c["boss_y1"] is not None else -arm.HOUSING["y"] / 2 - 0.3
        d += Pos(x, ye - 0.01, z) * Rot(-90, 0, 0) * Cylinder(c["boss_d"] / 2, y1 - ye, align=MIN)
        d -= Pos(x, ye - WALL - 1, z) * Rot(-90, 0, 0) * Cylinder(M3_CLEAR / 2, 40, align=MIN)
    k = ELBOW_POD                                                                    # W33c: the elbow-node pod
    (px0, px1), (py0, py1), (_, pz1), pw = k["x"], k["y"], k["z"], k["wall"]
    (ya, za), (yb, zb) = k["chamfer"]
    ang = math.degrees(math.atan2(yb - ya, zb - za))                                 # the chamfer's outward normal (0, −cos, sin) of its slope
    nrm = (0.0, -math.cos(math.radians(ang)), math.sin(math.radians(ang)))
    half = lambda off: Pos(0, ya + nrm[1] * (200 - off), za + nrm[2] * (200 - off)) * Rot(90 - ang, 0, 0) * Box(400, 400, 400)   # torso side of the plane
    box = lambda x0, x1, y0, y1, z0, z1: Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)
    inner = lambda z0: box(px0 + pw, px1 - pw, py0 + pw, py1 + 5, z0, pz1 - pw) - half(pw)
    pod = box(px0, px1, py0, py1, k["wall_z0"], pz1) - half(0.0) - inner(k["wall_z0"] - 1) - ax(ye, ri, y_top - ye + 1)   # walls only
    d = (d + pod) - inner(k["cut_z0"])                                               # the dome's top open for the leads above z −96
    if ELBOW_POD_LID:                                                                # W40a: the pod's top on over the neck pocket (R17 e_can)
        g = ELBOW_POD_LID
        d += box(g["x"][0], g["x"][1], py1 - 1.0, g["y1"], pz1 - pw, pz1) - Pos(0, 0, pz1 - pw - 1) * Cylinder(g["r_neck"], pw + 2, align=MIN)
    d -= arm._housing_solid(-0.3)
    d -= arm.upper_bone()
    for n, p in [(n, p) for n, p, _ in elbow_parts()[0]] + [(n, p) for n, p, _ in elbow_parts()[1]]:
        b = p.bounding_box()
        d -= Pos((b.min.X + b.max.X) / 2, (b.min.Y + b.max.Y) / 2, (b.min.Z + b.max.Z) / 2) * Box(b.max.X - b.min.X + 2, b.max.Y - b.min.Y + 2, b.max.Z - b.min.Z + 2)
    d -= Pos(0, -arm.HOUSING["y"] / 2 - 30, -arm.ELBOW_Z) * Rot(-90, 0, 0) * Cylinder(22.0, 40, align=MIN)   # elbow shaft end (r 20) + 2
    return _main(d)


def arm_frame():
    """Rides on the upper bone.
    - Elbow bay dome over the elbow cartridge where it leaves the housing's −Y bay (_elbow_dome).
    - Collar door over the KX collar twist window: 2.2 mm, two snap lugs at its ends, 0.5 mm off the collar lugs.
    (An elbow side shield on the bone cap was tried: the forearm's inner face is not flat (the CF socket stands 7 mm
    proud of the link), so a static plane there makes a closing gap. R17 W18 (2026-11-28): a static shield can't close the
    elbow scissor at all (the housing is not round about the elbow axis beyond r ≈ 40, and the forearm sweeps 150° over
    it), so the forearm now stands arm.ELBOW_GAP (25.5 mm) off the housing's +Y face with a flat inner side, and a static
    round sleeve (arm.elbow_sleeve) covers the elbow shaft across the gap.)
    """
    from . import arm
    zS = -arm.ELBOW_Z + arm.BELT_C
    d = _elbow_dome()
    door = Pos(arm.HOUSING["x"] / 2 + 3.9, -20.5, zS) * soft_box(WALL + 0.6, 27, 98, 1.5, 1.2)          # 0.5 mm off the collar lugs (they stand 2 mm out of the window)
    for sy in (1, -1):                                                               # snap lugs at the door's ends, clear of the collar
        door += Pos(arm.HOUSING["x"] / 2 + 1.6, -20.5 + sy * 14.5, zS) * Box(3.2, 2.0, 20)
    return [("cover_elbow_bay", d, "white"), ("cover_collar_door", door, "white")]


# R17 (2026-11-28, rnd/pinch.py: arm_wrist_can ≈ 4,000 mm² exposed on both arms). The wrist boot (an 80 × 75 × 80 soft box
# with r 30 corners) stopped at the forearm's rim face (y 43) and was open toward the hand, so the wrist cartridge's
# Ø80 × 4 can flange (y 39…43, r 28.8…40, with the 6 screw heads) faced the hand in the open; at y 43 its rounded front
# was narrower (|x| ≈ 29) than the rim (r 40), so no ring could be joined to it there. The boot is now a surface of
# revolution about the wrist axis: a Ø88.4 cylinder (r 42 inside, 2 mm off the rim; the probe test reaches through
# walls nearer than ≈ 3.5 mm to a part) from a 2.2 mm front face
# (y 33…35.2, 0.8 mm in front of the screw heads, Ø54 bore round the palm boss) to a back wall 2 mm behind the wrist
# housing (y 98…100.2), cut round the forearm (the link web and the CF socket pass through it). The palm boss (r 24)
# turns 3 mm inside the bore (the output flange, r 25, is behind the face) and no other hand part comes nearer than
# 3 mm (they all lie below y 30 outside r 27), so every gap between the hand and the boot is the same at every wrist
# angle: wrist range and dexterity are unchanged. Two halves split at x = 0, 4 × M3 (bosses at r 38); they come off
# sideways with the hand on; for a cartridge swap the hand comes off first as before (assembly_seq removes covers first).
# W26a (the wrist-pitch clock spring, arm.WRIST_CASS): the hand's cassette drum (r 50 … 51.5, y 29.5 … 76.5) now turns where
# the boot's face and wall were, so the boot is a plain tube r 53.5 … 55.7 (2 mm off the drum, constant at every wrist angle)
# from y 31 (1 mm behind the hand's parts, which all lie below y 30) to its back wall; the drum's face closes the front. The
# split bosses move behind the drum (y 79.5 / 91.5, under the axis).
WRIST_BOOT = dict(bore=27.0, r_in=53.0, face=(31.0, 31.0), back=100.2, boss_r=38.0, boss_y=(79.5, 91.5))


def _wrist_boot():
    from . import arm
    c = WRIST_BOOT
    ax = lambda y0, r, L: Pos(0, y0, -arm.FORE_L) * Rot(-90, 0, 0) * Cylinder(r, L, align=MIN)
    y0, y1 = c["face"]
    b = ax(y0, c["r_in"] + WALL, c["back"] - y0) - ax(y1, c["r_in"], c["back"] - WALL - y1)
    b -= ax(y0 - 1, c["bore"], y1 - y0 + 2)
    # W26a (harness.md: 3 mm relief over the DM-J4310's rear and the CSI bridge): the back wall steps out 3.2 mm over the
    # bridge board (25 × 25 at z −300, on a VHB pad on the wrist housing's rear face) and the motor's XT30 drop above it
    # (L-WRP stood 0.35 mm into the wall): a 28 × 62 pocket, its own 2.2 mm cap behind it.
    r = WRIST_RELIEF
    zc = -arm.FORE_L + (r["z"][0] + r["z"][1]) / 2
    zl = r["z"][1] - r["z"][0]
    b += Pos(0, c["back"] - 0.1 + (r["depth"] + 0.1) / 2, zc) * Box(r["w"] + 2 * WALL, r["depth"] + 0.1, zl + 2 * WALL)
    b -= Pos(0, c["back"] - WALL - 0.1 + (r["depth"] + 0.1) / 2, zc) * Box(r["w"], r["depth"] + 0.1, zl)
    # W33c: a second relief on the +X half for the forearm ribbon's DM-J4310 drop (arm.WRP_DROP_WAY), which runs behind the
    # wrist-pitch pigtail where the two cross on their way to the plug beside the can's +X side
    r = WRIST_RELIEF_D
    (x0, x1), (q0, q1) = r["x"], r["z"]
    zc, zl = -arm.FORE_L + (q0 + q1) / 2, q1 - q0
    b += Pos((x0 + x1) / 2, c["back"] - 0.1 + (r["depth"] + 0.1) / 2, zc) * Box(x1 - x0 + 2 * WALL, r["depth"] + 0.1, zl + 2 * WALL)
    b -= Pos((x0 + x1) / 2, c["back"] - WALL - 0.1 + (r["depth"] + 0.1) / 2, zc) * Box(x1 - x0, r["depth"] + 0.1, zl)
    # the second relief's walls stop at the first pocket (no shelf inside it: the drop crosses the second relief's top edge
    # inside the first pocket, and the +X half slides on along x over it, guide 16.3)
    r = WRIST_RELIEF
    b -= Pos(0, c["back"] - WALL - 0.1 + (r["depth"] + 0.1) / 2, -arm.FORE_L + (r["z"][0] + r["z"][1]) / 2) * Box(r["w"], r["depth"] + 0.1, r["z"][1] - r["z"][0])
    return b


WRIST_RELIEF = dict(w=28.0, z=(-35.0, 27.0), depth=3.6)     # wrist-axis-relative z span; pocket depth past the back wall's inner face (W33c: 3.2 → 3.6, the DM-J4310 drop crosses behind the pigtail in it)
WRIST_RELIEF_D = dict(x=(0.0, 58.0), z=(-27.0, 11.0), depth=4.4)   # W33c (+X half): x span from the split (no end wall the slide-on would drag over the drop), z, depth


def forearm_frame():
    """Rides on the forearm.
    - Forearm fairing: a C-section over the side link and its carbon tube, open toward the upper arm (the tube's inner
      face runs 3 mm past the housing face: a closed scissor gap, so no wall goes between). Two halves split at x = 0,
      M3 at both ends.
    - Elbow hub cap: Ø80 disc over the outer face of the forearm hub (closes the elbow-shaft end).
    - Wrist boot round the wrist cartridge, round about the wrist axis and closed toward the hand (_wrist_boot); two
      halves split at x = 0, 4 × M3.
    """
    from . import arm
    fo = arm.forearm()
    tube = arm.cf_fore()
    tx0, tx1, ty0, ty1, tz0, tz1 = _bb(tube)
    fy0, fy1 = ty0 - 1.0, max(ty1, arm.FORE_Y + 11) + 1.0 + WALL                       # inner edge 1 mm inboard of the tube face
    z0, z1 = tz0 - 6, tz1 + 6
    w = tx1 - tx0 + 2 + 2 * WALL
    fair = Pos(0, (fy0 + fy1) / 2, (z0 + z1) / 2) * soft_shell(w, fy1 - fy0, z1 - z0, 12, 4, WALL)
    fair -= Pos(0, fy0, (z0 + z1) / 2) * Box(w - 2 * WALL, 2 * WALL + 1, z1 - z0 - 2 * WALL)        # open toward the upper arm
    fair -= Pos(0, arm.FORE_Y, (z0 + z1) / 2) * Cylinder((tx1 - tx0) / 2 + 0.6, z1 - z0 + 2)         # the tube runs through
    fair -= fo
    fair = list(_halves(fair, "x", 0.0))
    for i, sx in enumerate((-1, 1)):                                                   # snap lugs at both ends
        for zz in (z0 + 4, z1 - 4):
            fair[i] = fair[i] + Pos(sx * 1.2, fy1 - WALL - 2, zz) * Box(2.0, 3.0, 5.0)
    hy = arm.FORE_Y + 11.0                                                             # forearm hub outer face (link 22 thick)
    hub_cap = Pos(0, hy + WALL / 2 + 0.2, 0) * Rot(-90, 0, 0) * (Cylinder(40, WALL) + Pos(0, 0, -WALL / 2 - 2) * (Cylinder(20.6, 4) - Cylinder(18.6, 4)))
    boot = _wrist_boot() - fo - arm.harness_cuts("forearm")                            # R17: round, closed toward the hand; W26a: the ribbon's way out of the CF tube
    c = WRIST_BOOT
    yb = (c["face"][0] + c["back"]) / 2
    boot = _split_cover(boot, "x", 0.0, [(y_, -arm.FORE_L - c["boss_r"]) for y_ in c["boss_y"]])   # W26a (D33): 2 × M3 under the axis (was 4) + 2 snap hooks over it (not drawn)
    return [("cover_forearm_f", _main(fair[1]), "white"), ("cover_forearm_r", _main(fair[0]), "white"), ("cover_elbow_cap", hub_cap, "white"),
            ("cover_wrist_f", _main(boot[1]), "white"), ("cover_wrist_r", _main(boot[0]), "white")]


# ---------------------------------------------------------------------------------------------- lift (mast, belt)
# The concept had bellows above and below the torso. Over the 0.70 m stroke the low one would need ≈ 150 mm of
# collapsed stack (≈ 25 % of its length, ESTIMATE) that does not exist at the bottom of travel. Instead: the mast is a
# smooth static tube (no hazard by itself); the torso slides along it behind collars with a 5 mm gap; the only moving
# drive part outside the torso, the belt, runs in a static duct whose clamp slot is ≤ 7 mm (closed to a finger).
SLOT = 7.0                       # belt-clamp slot in the duct (≤ 8 mm, R17)


def _belt_xy():
    from . import upper
    return upper.lift_belt_xy()      # strand centre x, y; size along x, size along y (lift v2: belt in the YZ plane, 15 mm along x)


def belt_duct():
    """Static rectangular duct (2.2 mm PETG) round the lift belt strand from the lift cover to the mast cap, 4 mm round
    the belt; a SLOT-wide slot on its mast side lets the carriage's belt clamp through. Printed in 5 lengths
    (≤ 200 mm), spigot joints, M3 into the mast's rear face. Returned whole (one solid) for the checks."""
    from . import upper
    xb, yb, tb, wb = _belt_xy()
    z0, z1 = upper.LIFT_COVER_TOP - upper.LIFT_COVER_FIT["duct_lap"], upper.Z_TOP - 30 + 4   # W24a: its foot runs duct_lap down into the lift cover's chimney (a sleeve 1 mm round it), so the cover comes down over it
    ix, iy = tb + 8, wb + 8
    d = Pos(xb, yb, (z0 + z1) / 2) * (Box(ix + 2 * WALL, iy + 2 * WALL, z1 - z0) - Box(ix, iy, z1 - z0 + 2))
    d -= Pos(xb + ix / 2 + WALL / 2, yb, (z0 + z1) / 2) * Box(WALL + 2, SLOT, z1 - z0 + 2)
    return [("belt_duct", d, "white")]   # W26a: no fold former (FOLD below): the collars and the pod ride past z 660


# W26a (harness.md: lift umbilical fold former) — NOT FITTED: the collars and the spine pod ride past z 660 and a former
# standing 12 mm off the duct made their duct-hole gap close from 14 to 3 mm (rnd/pinch.py lift rows). The fold is taped to
# the duct's +y face instead (static; its radius is the ribbon's own). fold_former() is kept for reference only.
# The umbilical's fixed run rises on the duct's +y face (ribbon centre y 8.1)
# to FOLD["z"], folds over a half-round and hangs as the rolling loop's fixed leg at y 20.1 (rnd/parts/harness_cad.py UMB).
# The former is a Ø8 bar between the two legs (centre y 14.1, top 1.5 mm under the fold's inner face), carried by two
# cheeks outside the ribbon's width that grip the duct's ±x faces (a U-clip, 0.2 mm interference a side, no fastener;
# printed separately, drawn with the duct as one entry). The legs keep ≥ 1 mm off it (R15 10 × OD fold radius is the ribbon's own: 19.4 mm loop).
FOLD = dict(z=660.0, y_c=14.1, r=4.0, cheek_t=2.0, grip=0.2)


def fold_former():
    xb, yb, tb, wb = _belt_xy()
    k = FOLD
    ix = tb + 8 + 2 * WALL
    y_face = yb + (wb + 8) / 2 + WALL                                                   # the duct's +y face (6.0)
    bar = Pos(xb, k["y_c"], k["z"]) * Rot(0, 90, 0) * Cylinder(k["r"], ix + 2 * k["cheek_t"])
    for sx in (1, -1):                                                                  # cheeks 6 mm down the duct's ±x faces (0.2 mm grip)
        xc = xb + sx * (ix / 2 + k["cheek_t"] / 2 - k["grip"])
        bar += Pos(xc, (y_face - 6.0 + k["y_c"]) / 2, k["z"]) * Box(k["cheek_t"], k["y_c"] - y_face + 6.0, 2 * k["r"])
    return bar


def _duct_hole_xy():
    """x0, x1, y0, y1 of the collars' / pod floor's duct passage (_duct_hole)."""
    xb, yb, tb, wb = _belt_xy()
    dm, dp = DUCT_HOLE_DY
    hx, hy = (tb + 8 + 2 * WALL + 6) / 2, (wb + 8 + 2 * WALL + 6) / 2
    return xb - hx, xb + hx, yb - hy - dm, yb + hy + dp


def _duct_hole(z):
    from . import upper
    xb, yb, tb, wb = _belt_xy()
    dm, dp = DUCT_HOLE_DY
    return Pos(xb, yb + (dp - dm) / 2, z) * Box(tb + 8 + 2 * WALL + 6, wb + 8 + 2 * WALL + 6 + dm + dp, 40)     # duct + 3 mm a side (W26a: + DUCT_HOLE_DY)


POD = dict(y_wall=63.0, slot_x=-135.0, slot_l=32.0, slot_y=(55.0, 61.0), clip_x=(-152.0,), clip=(3.0, 3.0, 6.0), clip_z=8.0)   # W33b: rear clips only (was −152, −118)
DUCT_HOLE_DY = (4.0, 14.0)       # W26a (−y, +y) beyond the duct + 3 mm: −y 7 mm off the duct face (closed to the probe, the head lead's
                                 # fixed leg at y −12.1); +y 17 mm (to y 22.8): the umbilical's fold (z 660 … 672, y 8.1 … 20.1 + the
                                 # ribbon) and its fixed leg (y 20.1) pass through the top collar and the pod floor at lift < 0.72 m
                                 # (rnd/parts/harness_cad.py UMB). That opening admits the Ø12 probe, so the pod walls it off: FOLD_WELL.
# W26a: the +y part of the duct passage is a closed well (two 2.2 mm walls on the pod, floor to top collar): +y wall at the
# opening's edge, +x wall from just above the clamp slot (y 2) to it. Inside the well the probe meets only the static duct
# face (17 mm, constant along the lift: a shear point, listed, not counted) and the ribbon; the pod interior (carriage,
# pawl, belt clamp) stays behind a ≤ 8 mm opening. ≈ 22 cm³ PETG on the lift (params W26A_DM torso).
FOLD_WELL = dict(x1=-117.8, y0=9.0)   # W33b: +x wall from y 9 (was 2: in the duct's path as the pod slides on; 3 mm past its +y face)
POD_MOUTH = (-15.0, 9.0)              # W33b: y span of the floor's opening forward of the duct passage (duct y −10 … 6 + 3 mm; on −y the head
                                      # lead's fixed leg on the duct face, y −13.5 … −10.7, + 1.5)
POD_TONGUE = dict(gap=0.3, lap=2.0)   # W33b: the back plate's tongue under the mouth: 0.3 under the pod floor, 2 mm past the mouth's sides
def _torso_box():
    from . import upper
    return _bb([p for n, p, _ in upper.torso(750.0) if n == "torso_shell"][0])


def torso_frame(lift_mm):
    """Rides on the lift (world frame at this lift height):
    - collars on the torso's top and bottom faces: close the mast passage (a 15 mm sliding gap round the mast) to
      5 mm round the mast and the ratchet strip, 3 mm round the belt duct. One plate each (≈ 120 × 110 mm), 4 × M3
      into the shell.
    - spine pod on the torso's back wall round the carriage's pawl box and belt clamp, from just under the pawl to the
      top collar; its floor closes 3 mm round the duct. One piece, 4 × M3 into the back wall.
    """
    from . import upper
    tx0, _, _, _, tz0, tz1 = _torso_box()
    xt = tx0                                                                            # torso back wall
    zb, zt = lift_mm + tz0 - 750.0, lift_mm + tz1 - 750.0
    pas = upper.W + 30
    xf = upper.MAST_X + pas / 2 + 10
    xb, yb, tb, wb = _belt_xy()
    xr = xb - (tb + 8) / 2 - WALL - 3 - WALL                                           # rear wall of the pod
    yw = max(pas + 20, wb + 8 + 2 * WALL + 2 * 3 + 2 * WALL + 40)
    out = []
    for n, z in (("collar_bot", zb - WALL), ("collar_top", zt)):
        xa = xr if n == "collar_top" else upper.MAST_X - pas / 2 - 10
        c = Pos((xa + xf) / 2, 0, z + WALL / 2) * soft_box(xf - xa, yw, WALL, 6, 0.6)
        c -= Pos(upper.MAST_X, 0, z) * Box(upper.W + 10, upper.W + 10, 20)
        c -= Pos(upper.MAST_X - upper.W / 2 - 5, upper.RACK["y"], z) * Box(20, upper.RACK["w"] + 10, 20)   # steel rack (A15) + 5 mm
        c -= _duct_hole(z)
        for sx, sy in ((xf - 8, yw / 2 - 8), (xt + 8, -yw / 2 + 8)):                   # W26a (D33): 2 × M3 on a diagonal (was 4); the other two corners
            c -= Pos(sx, sy, z) * Cylinder(M3_CLEAR / 2, 20)                             # are 2 printed locating pins into holes in the shell (not drawn)
        out.append((n, c, "white"))
    zp = lift_mm - 30 - 20 - 12                                                          # under the pawl (upper.carriage: pawl at lift − 30, 40 tall)
    yp = 2 * POD["y_wall"]                                                               # W26a: side walls out to |y| 63 (the rolling loops' moving runs)
    xfront = xt                                                                          # W33b: the pod stands ON the back wall's face (it ran 2 mm into the wall)
    pod = Pos((xr + xfront) / 2, 0, (zp + zt) / 2) * Box(xfront - xr, yp, zt - zp)
    pod -= Pos((xr + WALL + xfront) / 2, 0, (zp + WALL + zt) / 2 + 1) * Box(xfront - xr - WALL, yp - 2 * WALL, zt - zp - WALL + 2)
    pod -= _duct_hole(zp)
    hx0, hx1, hy0, hy1 = _duct_hole_xy()                                                 # W26a: fold well walls (FOLD_WELL)
    w = FOLD_WELL
    # W33b (guide v5 checker 16.1: the pod slides on along +x, behind the torso, over the static belt duct and the two ribbons'
    # moving runs, which stand up through its floor): its floor is open forward of the duct passage (POD_MOUTH: the duct + 3 mm
    # a side) and of each ribbon slot, so the duct and the runs come in through the floor as the pod goes on; the well's +x wall
    # starts past the duct's +y face (it stood in the duct's path, y 2 … 6) and the ribbon clips are only behind the runs (the
    # front ones met the runs).
    m = POD_MOUTH
    pod -= Pos((hx1 - 1.0 + xfront + 1.0) / 2, (m[0] + m[1]) / 2, zp) * Box(xfront - hx1 + 2.0, m[1] - m[0], 3 * WALL)
    pod += Pos((xr + hx1 + WALL) / 2, hy1 + WALL / 2, (zp + zt) / 2) * Box(hx1 + WALL - xr, WALL, zt - zp)
    pod += Pos(hx1 + WALL / 2, (w["y0"] + hy1 + WALL) / 2, (zp + zt) / 2) * Box(WALL, hy1 + WALL - w["y0"], zt - zp)
    k = POD
    for sy in (1, -1):                                                                   # W26a: floor slots where the moving runs come up (W33b: open to the front)
        x0s = k["slot_x"] - k["slot_l"] / 2
        pod -= Pos((x0s + xfront + 1.0) / 2, sy * sum(k["slot_y"]) / 2, zp) * Box(xfront + 1.0 - x0s, k["slot_y"][1] - k["slot_y"][0], 3 * WALL)
        for xx in k["clip_x"]:                                                           # ribbon clips on the inner side walls (the run's rear edge)
            pod += Pos(xx, sy * (k["y_wall"] - WALL - k["clip"][1] / 2 + 0.01), zp + WALL + k["clip_z"]) * Box(k["clip"][0], k["clip"][1], k["clip"][2])
    car = upper.carriage(lift_mm)
    rack = Pos(upper.MAST_X - upper.W / 2 - 5, upper.RACK["y"], (zb + zt) / 2) * Box(20, upper.RACK["w"] + 10, zt - zb + 40)   # rack + 5 mm
    out.append(("spine_pod", _main(pod - car - rack), "white"))
    # the mast passage also cuts the torso's back wall: close that slot below the pod
    ztop = zp - POD_TONGUE["gap"]                                                        # W33b: up to under the pod floor (it ran 2.2 mm into it: "fused")
    bp = Pos(xt - WALL / 2, 0, (zb + ztop) / 2) * Box(WALL, pas + 4, ztop - zb)
    # W33b: a tongue off the plate's top closes the pod floor's mouth from below once the pod is on (the plate goes on after it,
    # along +y, under the pod floor): with the mouth open the Ø12 probe reached the pitch cans through the back wall's ribbon slots
    tx0, ty0, ty1 = hx1 - 1.0, -(pas + 4) / 2, m[1] + POD_TONGUE["lap"]          # on −y it runs out to the plate's side strip (the carriage
    bp += Pos((tx0 + xt) / 2, (ty0 + ty1) / 2, zp - POD_TONGUE["gap"] - WALL / 2) * Box(xt - tx0, ty1 - ty0, WALL)   # cut leaves only those above z 680)
    out.append(("back_plate", _main(bp - car - rack), "white"))
    return out


# W24a (build guide finding: the mast cap is a closed sleeve round the head bracket and the belt idler; from above its top
# plate meets the bracket, idler and handle, from below its floor's duct and mast openings catch the idler and the rack, so
# it could not go on once the idler is fitted). It is now two halves split on the robot's centre plane (y = 0), which
# crosses both floor openings (mast ± 30, duct −10…6): each half comes in sideways (±Y) at its own height, its floor
# notches closing round the mast and the duct, its sleeve round the bracket (a box, the same section along y), the idler
# (whole in the −Y half, entering through the split face) and the handle's feet (on the top plate, y ± 12). Two M3 across
# the split (bosses Ø9 × 8 a side, MAST_CAP_SPLIT, heat-set inserts in the −Y half: behind and in front of the idler, clear
# of it and the belt) besides the 2 × M3 into the bracket (not drawn). + 2 × M3 × 16 and 2 inserts (≈ $0.30).
MAST_CAP_SPLIT = dict(pts=((-150.0, 10.0),))     # (x, z − Z_TOP) of the split bosses: the rear wall's (W26a, D33: the one under the top plate is a snap hook now)
# W26a (harness.md "mast cap: floor opening beside the duct (−y) + 6 × 24 ribbon slot in its top beside the head bracket"): the
# head lead's fixed run leaves the duct's −y face at z 1160, rises inside the cap's −Y half along its side wall and goes out
# through the top behind the head bracket to the pan loop (rnd/parts/harness_cad.py H-LIFT; world frame).
# (floor slot 6 wide, ≤ 8 for R17: a 13 mm opening let the Ø12 probe reach the belt idler)
MAST_CAP_RIBBON = dict(floor=(28.0, 6.0), floor_y=-34.0, slot=(24.0, 6.0), slot_x=-114.0, slot_y=-34.0,
                       path=[(-135.0, -24.0, 1170.0), (-134.9, -30.8, 1180.0), (-134.6, -33.6, 1184.9), (-134.0, -35.4, 1190.3), (-133.2, -36.0, 1195.9),
                             (-131.4, -36.0, 1207.1), (-129.6, -36.0, 1218.2), (-127.9, -35.9, 1223.4), (-124.9, -35.6, 1227.8), (-120.6, -35.2, 1231.2),
                             (-115.7, -34.6, 1233.6), (-112.0, -34.2, 1237.3), (-110.5, -34.1, 1240.5), (-110.0, -34.0, 1246.0)])


def mast_cap():
    """Static, on the head bracket: sleeve round the bracket and the belt idler (it was open), top plate behind the
    bracket round the handle's feet, open below only round the mast and the belt duct. Two halves split at y = 0
    (W24a, MAST_CAP_SPLIT), 2 × M3 across the split, 2 × M3 into the bracket."""
    from . import upper
    xb, yb, tb, wb = _belt_xy()
    hd = {n: p for n, p, _ in upper.head()}
    x0 = min(xb - (tb + 8) / 2 - WALL - 6, _bb(hd["belt_idler"])[0] - 6)               # 6 mm behind the idler
    x1 = upper.MAST_X + upper.W / 2 + 6
    y0, y1 = -upper.W / 2 - 10, upper.W / 2 + 10
    z0, z1 = upper.Z_TOP - 30, upper.Z_TOP + 24
    c = Pos((x0 + x1) / 2, 0, (z0 + z1) / 2) * soft_shell(x1 - x0 + 2 * WALL, y1 - y0 + 2 * WALL, z1 - z0, 8, 1, WALL)
    c -= Pos(upper.MAST_X, 0, z0) * Box(upper.W + 2, upper.W + 2, 2 * WALL + 1)        # mast (1 mm, static)
    # (lift v2: the steel rack ends at z 1095, below the cap, so its floor is closed there)
    c -= Pos(xb, yb, z0) * Box(tb + 8 + 2 * WALL, wb + 8 + 2 * WALL, 2 * WALL + 1)   # duct (W26a: line-to-line: the two halves' floor notches clamp its top end)
    c -= Pos(upper.MAST_X, 0, z1) * Box(upper.W + 16.8, upper.W + 16.8, 2 * WALL + 1)  # bracket top stays bare (pan sleeve)
    hd = {n: p for n, p, _ in upper.head()}
    c -= hd["handle"]
    c -= hd["head_bracket"]
    k = MAST_CAP_RIBBON                                                                  # W26a: the head lead's way through (H-LIFT)
    c -= Pos(xb, k["floor_y"], z0) * Box(k["floor"][0], k["floor"][1], 2 * WALL + 1)        # floor opening beside the duct (−y)
    c -= Pos(k["slot_x"], k["slot_y"], z1) * Box(k["slot"][0], k["slot"][1], 2 * WALL + 1)  # 24 × 6 slot in the top, beside the head bracket
    from .shoulder import wire_channel
    c -= wire_channel(k["path"], 4.4)
    lo, hi = _split_cover(c, "y", 0.0, [(x, upper.Z_TOP + dz) for x, dz in MAST_CAP_SPLIT["pts"]])
    return [("mast_cap_l", _main(hi), "white"), ("mast_cap_r", _main(lo), "white")]


def lift_covers(lift_mm):
    return torso_frame(lift_mm) + mast_cap() + belt_duct()


# ---------------------------------------------------------------------------------------------- base
def _csk_from_below(x, y, z0, t, d=3):
    """Countersunk M3 hole through a plate whose underside is at z0 (head flush with the underside)."""
    from build123d import Cone
    from . import base
    dk, k = base.CSK[d]
    return [Pos(x, y, z0) * Cylinder(base.CLR[d] / 2, t, align=MIN), Pos(x, y, z0) * Cone(dk / 2, base.CLR[d] / 2, k, align=MIN)]


CASTER_RING = (34.3, 36.5, 4.0)  # W25d: belly ring round each caster guide's tube foot (r in, r out, height; the tube is r 34; r 36.5 clears the ballast cradles by 1 mm)
CLIFF_AZ, CLIFF_R = (25.0, -25.0, 155.0, 205.0), 215.0   # W24c cliff ToFs (rnd/parts/harness_cad.py B-CLF1…4): the belly's windows


def base_frame():
    """Static: belly pan under the deck (closes the wheel cartridges to a finger through the 25 mm floor gap) and a
    liner round each wheel well (wheel + 6 mm), its inner wall with a hole for the wheel shaft (+3 mm). Sized from
    the wheel and pod CAD.

    W24b (base fasteners): the pan is 3 mm (base.BELLY_T) and is the base's build plate: the wheel pods stand on it (it is
    no longer cut round them, so the ≈ 1 mm lip that stopped it passing the pod plates is gone) on 4 × M3 countersunk
    each; its 4 quarters split on the wheel axes (each pod splices two), the skirt's bottom tabs, the electronics
    standoffs and the power board's clamp plate screw to it from below (all flush countersunk). The centre is a 5th
    piece, belly_4: the battery tray, which drops out downward on 4 × M3 countersunk (the battery service path; the rear
    wheel module blocks the old slide-out-the-back path). The liners stand 0.5 mm clear of the pan (they sat 0.8 mm into
    it) and hang on 2 × M3 each from the pod's outer plate.

    W25d (owner D33: fewer fasteners): the liners have no screws (captured by the pod bosses, skirt, belly and deck); the
    pods take 2 × M3 from below (was 4); the skirt's bottom tabs locate on Ø5 pegs in holes here (no screws); the
    electronics tray sits on 4 printed posts, 2 with inserts (was 4 brass standoffs on countersunk screws); the power
    board and the battery tray take 2 screws each (was 4)."""
    from . import base
    WALL = base.LINER_WALL                                                             # W31b: the liners' wall (2.0, was the covers' 2.2)
    parts = {n: p for n, p, _ in base.module()}
    zf = base.D.base.clearance * 1000
    bt = base.BELLY_T
    zl0 = zf + bt + 0.5                                                                # liner bottom: 0.5 mm over the pan
    pan = Cylinder(base.R_SHELL - 4, bt, align=MIN)
    out = []
    wells = []
    zd = base.Z1 - base.DECK_T                                                         # deck underside (W24b: its seam lugs hang lower)
    for n, p in parts.items():
        if n.endswith("_wheel"):
            x0, x1, y0, y1, z0, z1 = _bb(p)
            well = Pos((x0 + x1) / 2, (y0 + y1) / 2, zf + (zd - zf) / 2) * Box(x1 - x0 + 12, y1 - y0 + 12, zd - zf + 0.02)
            liner = Pos((x0 + x1) / 2, (y0 + y1) / 2, zl0 + (zd - zl0) / 2) * Box(x1 - x0 + 12 + 2 * WALL, y1 - y0 + 12 + 2 * WALL, zd - zl0) - well
            cx, cy = (x0 + x1) / 2, (y0 + y1) / 2                                         # side walls run on out to the skirt
            rr = math.hypot(cx, cy)
            ux, uy = cx / rr, cy / rr
            ext = base.R_SHELL - (rr + (x1 - x0 if abs(ux) > 0.5 else y1 - y0) / 2 + 6)
            for sgn in (1, -1):
                o = (y1 - y0 if abs(ux) > 0.5 else x1 - x0) / 2 + 6 + WALL / 2
                px, py = cx + ux * ((x1 - x0 if abs(ux) > 0.5 else y1 - y0) / 2 + 6 + ext / 2) - uy * sgn * o, cy + uy * ((x1 - x0 if abs(ux) > 0.5 else y1 - y0) / 2 + 6 + ext / 2) + ux * sgn * o
                sx_, sy_ = (ext, WALL) if abs(ux) > 0.5 else (WALL, ext)
                liner += Pos(px, py, zl0 + (zd - zl0) / 2) * Box(sx_, sy_, zd - zl0)
            sh = parts[n.replace("_wheel", "_shaft")]
            sx0, sx1, sy0, sy1, sz0, sz1 = _bb(sh)
            ax = "x" if abs(ux) > 0.5 else "y"                                          # the shaft is radial (its flange makes the box wider than long)
            r = (sz1 - sz0) / 2 + 3
            c = ((sx0 + sx1) / 2, (sy0 + sy1) / 2, (sz0 + sz1) / 2)
            liner -= Pos(*c) * (Rot(0, 90, 0) if ax == "x" else Rot(90, 0, 0)) * Cylinder(r, (sx1 - sx0 if ax == "x" else sy1 - sy0) + 40)   # R17: through the inner wall only (was 400 mm along the tangent: a Ø66 hole through both side walls and the inner wall, the probe's way into the base)
            ang = math.degrees(math.atan2((y0 + y1) / 2, (x0 + x1) / 2))
            wy = (y1 - y0) if ax == "x" else (x1 - x0)                                  # wheel diameter (tangential)
            liner -= Rot(0, 0, ang) * Pos(base.R_SHELL, 0, zf + (z1 - zf) / 2) * Box(40, wy + 12, z1 - zf)   # window where the wheel leaves the skirt
            # W25d: no liner screws: the pod's two bosses stop it inboard, the skirt outboard, the belly and the deck below / above
            for m, q in parts.items():
                if m.startswith(("skirt", "bumper", n[:-6] + "_pod")):
                    liner -= q
            wells.append(well)
            out.append((f"liner_{n[:-6]}", _main(liner), "white"))
    pan = Pos(0, 0, zf) * pan
    bt_ = base.BATTERY_TRAY
    ox, oy = bt_["opening"]
    lx, ly = bt_["lip"]
    rx, ry, rh = bt_["ring"]
    adds, cuts = [], list(wells) + list(base.caster_wells())                        # A10 v2 D18b casters: the cup passes the pan, 2 mm a side
    for s in (1, -1):                                                                  # battery tray: frame ring + screw pads round the opening
        adds.append(Pos(0, s * (oy + ry) / 2, zf + bt) * Box(2 * rx, ry - oy, rh, align=MIN))
    for x, y in bt_["pads"]:
        adds.append(Pos(x, y, zf + bt) * Cylinder(bt_["pad_r"], bt_["pad_z"] - zf - bt, align=MIN))
    for x, y in bt_["screws"]:                                                         # W25d: 2 of the 4 pads take the tray's screws
        cuts.append(Pos(x, y, bt_["pad_z"] - base.INS[3][1]) * Cylinder(base.INS[3][0] / 2, base.INS[3][1], align=MIN))
        cuts.append(Pos(x, y, zf) * Cylinder(base.CLR[3] / 2, bt_["pad_z"] - zf, align=MIN))
    for x, y in base.PB_POSTS:                                                         # W36c: the W31a board stack's 5 printed posts (M3 insert,
        adds.append(Pos(x, y, zf + bt) * Cylinder(base.PB_POST_R, base.PB_Z - zf - bt, align=MIN))   # top z 34 = the power board's underside)
        cuts.append(Pos(x, y, base.PB_Z - base.INS[3][1]) * Cylinder(base.INS[3][0] / 2, base.INS[3][1], align=MIN))
    kd, kh = base.K1["boss"]                                                           # W36c: K1's 2 bosses (M4 inserts)
    for fx_, fy_ in base.K1["feet"]:
        x, y = base.K1["c"][0] + fx_, base.K1["c"][1] + fy_
        adds.append(Pos(x, y, zf + bt) * Cylinder(kd / 2, kh, align=MIN))
        cuts.append(Pos(x, y, zf + bt + kh - base.INS[4][1]) * Cylinder(base.INS[4][0] / 2, base.INS[4][1], align=MIN))
    eb = base.EB                                                                       # W25d: printed posts for the electronics tray
    for k, (er, et) in enumerate(base.EB_SCREWS):                                     # (were brass standoffs on countersunk screws)
        x, y = base._rz(45.0, er, et)
        adds.append(Pos(x, y, zf + bt) * Cylinder(3.5, eb["z"][0] - zf - bt, align=MIN))
        if k < 2:
            cuts.append(Pos(x, y, eb["z"][0] - base.INS[3][1]) * Cylinder(base.INS[3][0] / 2, base.INS[3][1], align=MIN))
    for az in base.CASTER_AZ:                                                          # W25d (fea_deck.md): a locating ring round each caster
        r0, r1, h = CASTER_RING                                                        # guide's tube foot, so the snag is a couple between the
        adds.append(base._at(az) * Pos(0, 0, zf + bt) * (Cylinder(r1, h, align=MIN) - Cylinder(r0, h, align=MIN)))   # belly and the deck
    pr = base.POD_RIB                                                                  # W31b: a locating rib between each pod's two plate legs
    for a in (0, 90, 180, 270):                                                        # (the pods-as-posts FEA's foot reaction, fea_deck_posts.md)
        for s in (1, -1):
            adds.append(Rot(0, 0, a) * Pos(sum(pr["r"]) / 2, s * sum(pr["y"]) / 2, zf + bt)
                        * Box(pr["r"][1] - pr["r"][0], pr["y"][1] - pr["y"][0], pr["h"], align=MIN))
    for a in CLIFF_AZ:                                                                 # W25d (W24c): 10 × 10 windows under the cliff ToFs
        cuts.append(Rot(0, 0, a) * Pos(CLIFF_R, 0, zf - 1) * Box(10.0, 10.0, bt + 2, align=MIN))
    st = base.SKIRT_TABS                                                               # W25d: holes for the skirt's bottom-tab pegs
    for q in range(4):
        for a in st["az_bot"]:
            x, y = base._polar(st["screw_r"], 90 * q + a)
            cuts.append(Pos(x, y, zf) * Cylinder(st["peg"][0] + 0.15, bt, align=MIN))
    pan = pan + adds
    cuts.append(Pos(0, 0, zf) * Box(2 * ox, 2 * oy, 20, align=MIN))                    # the battery opening
    for s in (1, -1):                                                                  # rebate for the tray's lips (from below)
        cuts.append(Pos(0, s * (oy + ly + 0.3) / 2, zf) * Box(2 * lx + 0.6, ly + 0.3 - oy, bt, align=MIN))
    fx = base.fasteners()
    for e in fx:                                                                       # every countersunk screw driven up through the pan
        if e["kind"] == "csk" and e["axis"][2] < -0.9 and abs(e["head"][2] - zf) < 0.01 and e["group"] != "battery":
            cuts += _csk_from_below(e["head"][0], e["head"][1], zf, 12.0, int(e["d"]))
    pan = pan - cuts
    for q in range(4):                                                                 # W24b: quarters split on the wheel axes (each pod splices two)
        quarter = pan & (Rot(0, 0, 90 * q) * Pos(base.R_SHELL / 2 + 0.15, base.R_SHELL / 2 + 0.15, zf) * Box(base.R_SHELL, base.R_SHELL, 40))
        out.append((f"belly_{q}", _main(quarter), "white"))
    out.append(("belly_4", battery_tray(), "white"))
    return out


def battery_tray():
    """W24b belly_4: the battery tray, the belly's centre panel. Its floor sits flush in the pan's opening, two lips run under
    the quarters' frame ring (rebated from below), 3 ribs carry the pack 5 mm up (z 33, as before) and 20 mm walls (W31b; were 35) with
    0.5 mm play locate it; 4 × M3 × 8 countersunk from below into inserts in the quarters' pads. Service: lift the upper
    core off (cam lever), lift the two ballast blocks out, tip the base on its side, undo the 4 screws (2.5 mm key): the
    tray and the battery come out downward; unplug the XT90. A 25 mm hook-and-loop strap through two floor slots holds the
    pack down (slots not drawn)."""
    from build123d import Cone
    from . import base
    zf, bt = base.D.base.clearance * 1000, base.BELLY_T
    t = base.BATTERY_TRAY
    ox, oy = t["opening"]
    lx, ly = t["lip"]
    wx, wy, ww, wh = t["wall"]
    p = Pos(0, 0, zf) * Box(2 * ox - 0.6, 2 * oy - 0.6, bt, align=MIN)
    for s in (1, -1):
        p += Pos(0, s * (oy - 0.3 + ly) / 2, zf) * Box(2 * lx, ly - oy + 0.3, bt, align=MIN)
    zb = base.battery().bounding_box().min.Z
    for y in t["ribs"]:
        p += Pos(0, y, zf + bt) * Box(2 * wx - 4, 6, zb - zf - bt, align=MIN)
    p += Pos(0, 0, zf + bt) * (Box(2 * (wx + ww), 2 * (wy + ww), wh, align=MIN) - Box(2 * wx, 2 * wy, wh, align=MIN))
    cuts = []
    for x, y in t["screws"]:
        cuts += _csk_from_below(x, y, zf, bt)
    return p - cuts


# ---------------------------------------------------------------------------------------------- compliant (TPU) covers
def _roll_inboard_spans():
    """Design study, shoulder roll (R17 wave 5): a TPU 95A fan bellows across the inboard wedge between the static
    roll body (ferrule flange Ø91 / roll-link frame, lowest edge at φ_s) and the yaw block's inboard top edge (φ_b + roll),
    pleats radiating from the roll axis (φ: 0 = −Z, + toward +Y). Developed length at the block's edge radius; floor 2 mm
    (the closest approach, rnd/parts/roll.ferrule_sweep_gap ≥ 2). The wedge goes from ≈ 2 mm at −15° to ≈ 135 mm at
    100°, so no pleat pitch keeps it within ±40 % (a printed fan would stack solid at −15° and be the pinch itself)."""
    from . import roll
    from .shoulder import FERRULE
    r = math.hypot(46.0, -roll.P1[1])                                               # block inboard top edge (plates ±46, top at P1)
    phi_b = -math.degrees(math.atan2(46.0, -roll.P1[1]))                            # −41.5°
    phi_s = math.degrees(math.atan2(-(roll.ROLL_Y - 1.5), FERRULE["od"] / 2))        # ferrule flange's lowest edge, −55.4°
    f = lambda a: max(2.0, r * math.radians(a + phi_b - phi_s))
    lo, hi = roll.ROLL_MIN, 100.0
    L0 = (f(lo) + f(hi)) / 2                                                        # best case: as printed at mid-stroke
    return [("fan, block edge → ferrule (arc at r %.0f)" % r, L0, f)]


def compliant():
    """Compliant (TPU 95A) covers for rnd/pinch.py's rule: [{name, part (robot part-name suffix; None = design study),
    joint, wall (mm), spans: [(name, free length mm, length(joint deg) mm)], note}]."""
    return [dict(name="shoulder roll inboard fan bellows", part=None, joint="roll", wall=1.6, spans=_roll_inboard_spans(),
                 note="not buildable: needs the wedge ≥ 25 mm at −15° (or ROLL_Y ≈ +23 mm); closed instead by the D25 people-near "
                      "roll soft limit (twin.JR_PEOPLE_NEAR, sw/safety.py): ≥ 25 mm from ≈ +1°, limit +5°; "
                      "the outer sector is closed by the yaw hood (rigid)")]


# ---------------------------------------------------------------------------------------------- printable list
def printed():
    """{piece: solid} for the printability check (rigid pieces in PETG, gaiters in TPU 95A)."""
    from . import upper
    P = {}
    for f in (arm_frame, forearm_frame, mast_cap, base_frame):
        for n, p, _ in f():
            P[f"cover {n.removeprefix('cover_')}"] = p
    for n, p, _ in torso_frame(750.0):
        P[f"cover {n}"] = p
    from . import roll
    if roll.INLINE:
        P["cover yaw hood (inline roll)"] = _yaw_hood()
        P["cover roll front collar (inline roll)"] = roll_front_collar()
        from ..params import WEDGE_GUARD
        if WEDGE_GUARD == "skirt":
            P["cover yaw hood TPU skirt (PIP_WEDGE_GUARD=skirt, TPU 95A)"] = wedge_skirt()
    duct = belt_duct()[0][1]
    x0, x1, y0, y1, z0, z1 = _bb(duct)
    k = math.ceil((z1 - z0) / 200)
    for i in range(k):
        za, zb = z0 + (z1 - z0) * i / k, z0 + (z1 - z0) * (i + 1) / k
        P[f"cover belt_duct [{i + 1}/{k}]"] = duct & (Pos((x0 + x1) / 2, (y0 + y1) / 2, (za + zb) / 2) * Box(x1 - x0 + 2, y1 - y0 + 2, zb - za - 0.2))
    return P


if __name__ == "__main__":
    r = skirt_attach_report()
    print(f"skirt attachment: {r['n']} pins, ok={r['ok']}, min head clearance {min(p['clear'] for p in r['pins']):.1f} mm, "
          f"worst {r['worst']:.1f} N per pin (SF {r['sf']:.1f})")


# W26a fastener audit (rnd/fastener_audit.py; format in shoulder.JOINTS). Non-base covers only (base_frame's belly and liners
# are the base owner's).
JOINTS = [
    ("collar_*", "torso_shell", "screw", "4 × M3 × 8, 2 per collar on a diagonal into the shell's inserts + 2 locating pins (W26a, D33: was 4)"),
    ("collar_top", "spine_pod", "captured", "the pod's top edge under the top collar (it hooks under it)"),
    ("collar_bot", "back_plate", "captured", "the back plate's foot over the bottom collar"),
    ("spine_pod", "torso_shell", "screw", "2 × M3 × 8 into the back wall's inserts + 2 hooks under the top collar (W26a, D33: was 4 × M3; not drawn)"),
    ("spine_pod", "back_plate", "clip", "W33b: a separate print again (W26a had it fused with the pod): its floor tongue closes the pod's "
     "floor mouth from below, so it goes on after the pod (along +y, as the guide fits it); 2 snap hooks over the pod floor's edge (not drawn)"),
    ("spine_pod", "carriage", "clear", "cut round the carriage's pawl box (touching at the cut)"),
    ("back_plate", "carriage", "clear", "cut round the carriage"),
    ("mast_cap_l", "mast_cap_r", "screw", "1 × M3 × 16 across the split (rear boss) + 1 snap hook under the top plate (W26a, D33: was 2 × M3; hook not drawn)"),
    ("mast_cap_*", "head_bracket", "screw", "2 × M3 into the bracket (one per half; not drawn)"),
    ("mast_cap_*", "handle", "clear", "the cap's top plate is cut round the handle's feet"),
    ("belt_duct", "mast_cap_*", "captured", "W26a: its top end clamped line-to-line in the two cap halves' floor notches; the foot located in the lift "
     "cover's chimney (1 mm) (was 'M3 into the mast's rear face', impossible: the carriage and pod ride between them; ≈ 5 × M3)"),
    ("belt_duct", "lift_cover", "captured", "foot in the chimney"),
    ("roll_cover_*", "roll_cover_*", "clip", "(see roll.py)"),
]
