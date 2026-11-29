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
  the fingers hang 52 mm clear below the rods. Costs: a wider hand (≈ 188 mm along X when open; 104 today) and the
  servo lead flexes ±55 mm in a rolling loop in a guarded channel (the tactile pad, its lead, the hook and the camera
  stay static, as hand_study.md §5 wanted).
- rack2 (a): Robonine-style. The STS3215 is fixed, lying on its side over the grasp zone; an 18T pinion (Ø18) drives
  two racks (one above, one below the pinion), each on a finger carriage riding two Ø6 rods beside the servo; the
  finger carriages close under the servo. Narrower (≈ 160 mm) but the fingers hang only 28 mm below the carriages.
- pivot: today's jaw (hand.py _gripper_parts_pivot), kept for comparison.

Both rack variants keep the fingertips where today's fixed fingertip is (z −168), so l_hand stays 0.156 m
(grasp point = pad centre, 12 mm above the tip). Common finger spec (hand_study.md §5, Fable #1): PETG-CF, 10 mm
thick, 22 mm wide, the last 10 mm chamfered on the outer face to a 2 mm tip (38.7°), 1.5 mm silicone/EPDM pad flush
in a pocket starting 1 mm above the tip edge, 0.5° toe-in on the moving finger (tips touch first; 30 N bends each
finger ≈ 0.2 mm, check()), a 4 mm deep V-groove at the finger roots, a 3 mm pull lip on the back of the moving
finger, the basket hook (D21) as a 9 mm lip with a Ø3 steel pin on the back of the fixed finger (rack1; finger B in
rack2), 2 mm above the tip line so it never reaches below the tips or across the pinch face.
Print orientation: every finger is printed on its side (its Y face on the bed) so the 2 mm tip, the chamfer and the
gear/rack tooth profiles lie in the layer plane (bending of the tip and of the teeth is in-layer, no layer peel).
"""
from __future__ import annotations

import math

from build123d import Align, Box, Cylinder, Part, Polygon, Pos, Rot, extrude

MIN = (Align.CENTER, Align.CENTER, Align.MIN)
MOD = 1.0                                  # gear module (mm)
ADD, DED = 1.0 * MOD, 1.25 * MOD           # addendum, dedendum
FACE_B = 8.0                               # gear / rack face width (mm, along Y)
SERVO = dict(l=45.4, w=24.8, h=36.0)       # STS3215 case (cartridge_s.SERVO: l, w, case_h 32 + bottom 4)
SHAFT_OFF = 10.2                           # shaft from the case end (cartridge_s.SERVO shaft_off)
HORN_T = 1.6
FINGER = dict(t=10.0, w=22.0, chamfer=10.0, tip=2.0, pad_t=1.5, pad_gap=1.0, toe_deg=0.5,
              v_top=4.0, v_len=28.0, v_depth=4.0, pull_lip=3.0)
HOOK = dict(proud=9.0, h=8.0, above_tip=2.0, plate_t=4.0, pin_d=3.0)
ROD_D, BORE_D = 6.0, 6.6                    # Ø6 h6 steel rods; printed bores Ø6.6 in the CAD (0.3 running clearance, R15), reamed to a slide fit on the print; bushings only if B8 shows binding
Z_TIP = -168.0                              # fingertip edge (today's fixed fingertip), both rack variants
GRASP_ABOVE_TIP = 12.0                      # grasp point = pad centre, 12 mm above the tip (as today: pad_fixed −154)
STROKE = 110.0                              # max opening at the tips (≥ 110, hand_study.md §5 / Fable #2)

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


def hook(back_x, s=+1, z_tip=Z_TIP, z_top=-122.0, screws_z=None):
    """D21 basket hook as a lip on the back of a finger (PETG-CF, Ø3 steel pin along Y in the lip). back_x = the
    finger's back face; s = +1 if the back faces +X. The plate (4 mm) bolts to the finger back (2 × M3 into inserts);
    the lip stands HOOK proud 9 mm, 8 mm tall, its underside 2 mm above the tip line. A Ø4 groove on its inner face
    clears the tactile lead in the finger's back channel."""
    h = HOOK
    zl0 = z_tip + h["above_tip"]
    plate = B(back_x, back_x + s * h["plate_t"], -FINGER["w"] / 2, FINGER["w"] / 2, zl0, z_top)
    lip = B(back_x, back_x + s * h["proud"], -FINGER["w"] / 2, FINGER["w"] / 2, zl0, zl0 + h["h"])
    p = plate + lip
    p -= cyl_y(back_x + s * (h["proud"] - 3.0), zl0 + h["h"] / 2, h["pin_d"] / 2 + 0.1, -FINGER["w"] / 2 - 1, FINGER["w"] / 2 + 1)
    p -= B(back_x - s * 0.1, back_x + s * 1.6, -2.0, 2.0, zl0 - 1, z_top + 1)      # lead groove (matches the finger's)
    for z in (screws_z or HOOK_SCREW_Z):
        p -= cyl_x(0.0, z, 1.7, min(back_x, back_x + s * 10), max(back_x, back_x + s * 10))
    return p


HOOK_SCREW_Z = (-128.0, -148.0)
HOOK_SCREW_Z2 = (-151.0,)                                        # rack2: finger B is shorter (root at the bridge)


# ------------------------------------------------------------------------------------------------ rack1 (a′)
R1 = dict(F=30.0, plate_t=6.0, rod_y=(-12.0, 6.0), rack_back=4.0, n=36, gap_top=2.0, stop_gap=1.0, wall=4.0,
          garage=34.0, y_pin=(17.0, 17.0 + FACE_B))           # the pinion stands 2 mm off the horn on its hub (moving rack ≥ 2 mm from the horn)


def r1_geom():
    g = dict(R1)
    zb = _zb()
    g["zb"] = zb
    g["zp"] = zb - g["plate_t"]                                   # plate bottom (−106.4)
    g["z_pitch"] = g["zp"] - g["rack_back"] - DED                 # rack pitch line (teeth down)
    g["r_p"] = g["n"] * MOD / 2                                   # 18
    g["z_s"] = g["z_pitch"] - g["r_p"]                            # servo shaft height
    g["z_rod"] = g["zp"] - 6.5
    g["c_top"] = g["zp"] - g["gap_top"]                           # carriage top
    g["y_servo"] = (g["y_pin"][0] - 2.0 - HORN_T - SERVO["h"], g["y_pin"][0] - 2.0 - HORN_T)   # (−22.6, 13.4): shaft face at +Y
    g["c_y"] = (g["y_servo"][0] - 1.6, g["y_servo"][1])
    g["c_bot"] = g["z_s"] - SERVO["w"] / 2 - 1.6
    g["c_len"] = SERVO["l"] + 2 * 1.6 + 0.0                       # carriage outboard of the moving finger (48.6)
    g["x0"] = g["F"] - STROKE - FINGER["t"] - g["c_len"] - g["stop_gap"] - g["wall"]
    g["x1"] = g["F"] + FINGER["t"] + 4.0                          # end block over the fixed finger (+ the hook plate below)
    g["y_guard"] = (g["y_pin"][1] + 2.0, g["y_pin"][1] + 4.0)
    g["y_chan"] = (g["c_y"][0] - 6.3, g["c_y"][0] - 4.3)          # flex channel outer wall
    g["z_lip"] = g["z_s"] - g["r_p"] - ADD - 2.0                  # pinion guard lip top
    g["rod_x1"] = g["F"] + 8.0                                    # rods end 8 mm into the end block (the carriage never passes x F − 10)
    g["shaft_in"] = FINGER["t"] + 1.6 + SHAFT_OFF                 # shaft x = M − shaft_in
    g["rack_x"] = (g["F"] - STROKE - g["shaft_in"] - 6.0 * math.pi / 2, g["F"] - g["shaft_in"] + 6.0 * math.pi / 2)
    return g


def r1_parts(opening=STROKE, cam=True):
    g = r1_geom()
    F, zb, zp = g["F"], g["zb"], g["zp"]
    M = F - opening                                               # moving pad face
    y0c, y1c = g["c_y"]
    gy0, gy1 = g["y_guard"]
    ch0, ch1 = g["y_chan"]
    x0, x1 = g["x0"], g["x1"]
    zr = g["z_rod"]
    out = []
    # ---- grip_base: plate + −X end wall + garage floor + flex channel + pinion guard + end block + the fixed finger
    base = B(x0, x1, ch0, gy1, zp, zb)
    base += Pos(0, 0, zb) * (Cylinder(11.5, 2.3, align=MIN) - Cylinder(10.2, 10, align=MIN))     # spacer boss (lower inner race)
    base += B(x0, x0 + g["wall"], ch0, gy1, g["c_bot"] - 3.0, zp)                                   # −X end wall (rod ends)
    base += B(x0, x0 + g["garage"], ch0, g["y_pin"][0] - 2.0, g["c_bot"] - 3.0, g["c_bot"] - 1.0)     # garage floor (R17: encloses the open stop; the guard lip closes the pinion side)
    base += B(x0, F - 20.0, ch0, ch1, g["c_bot"] - 3.0, zp)                                         # flex-loop channel wall (−Y)
    base += B(x0, F - 20.0, ch0, y0c - 0.4, g["c_bot"] - 3.0, g["c_bot"] - 1.0)                     # its floor lip
    base += B(x0, x1, gy0, gy1, g["z_lip"] - 2.0, zp)                                               # pinion guard (+Y)
    base += B(x0, x1, g["y_pin"][0] - 2.6, gy1, g["z_lip"] - 2.0, g["z_lip"])                       # guard lip under the pinion
    base += B(F, x1, y0c, gy0, -118.0, zp)                                                          # end block over the fixed finger
    fb, fpad, (pz0, pz1) = finger(F, +1, -118.0)
    base += fb
    base -= B(F + FINGER["t"] - 1.5, F + FINGER["t"] + 0.1, -2.0, 2.0, pz0 - 2.0, -118.5)           # tactile lead channel up the back
    base -= cyl_z(F + 8.0, 0.0, 2.0, -120.0, zb + 1)                                                # … and up through the end block / plate
    base -= B(F + 1.5, F + 5.0, -6.5, 6.5, -163.5, -150.5)                                          # MLX90393 pocket behind the pad
    base -= B(F + 1.4, F + 8.6, -1.5, 1.5, -151.0, -146.0)                                          # its lead to the back channel
    for z in HOOK_SCREW_Z:
        base -= cyl_x(0.0, z, 2.0, F + 4.0, F + FINGER["t"] + 0.1)                                  # hook screw inserts (M3 heat-set)
    for y in g["rod_y"]:
        base -= cyl_x(y, zr, BORE_D / 2 - 0.2, x0 - 1, g["rod_x1"] + 0.5)                           # rod seats (press fit), blind in the end block
    base -= cyl_z(0, 0, 4.0, zp - 1, zb + 3)                                                        # Ø8 wire pass (spindle bore)
    for px0, px1 in ((-135.0, -100.0), (-90.0, -75.0), (-55.0, -32.0)):                             # lightening pockets from the top (2 mm floor)
        base -= B(px0, px1, -20.0, 12.0, zp + 2.0, zb + 0.01)
    for k in range(4):                                                                              # 4 × DIN 7984 M3 × 8 into the 6061 spindle
        a = math.pi / 2 * k + math.pi / 4
        base -= cyl_z(7.0 * math.cos(a), 7.0 * math.sin(a), 1.7, zp - 1, zb + 1)
        base -= cyl_z(7.0 * math.cos(a), 7.0 * math.sin(a), 3.25, zp - 1, zp + 2.6)
    for xr in RACK_SCREW_X:                                                                         # rack screws from the plate top
        base -= cyl_z(xr, (g["y_pin"][0] + g["y_pin"][1]) / 2, 1.7, zp - 1, zb + 1)
        base -= cyl_z(xr, (g["y_pin"][0] + g["y_pin"][1]) / 2, 2.9, zb - 2.0, zb + 1)
    for y in g["rod_y"]:                                                                            # rod retaining set screws in the end wall (−X)
        base -= cyl_z(x0 + g["wall"] / 2, y, 1.25, zr, zb + 0.01)
    base -= B(-70.0, -60.0, ch1 + 0.01, y0c, zp - 0.01, zb + 0.01)                                  # flex lead slot through the plate (fixed end)
    base -= B(-70.0, 0.0, -27.0, -22.0, zb - 2.0, zb + 0.01)                                        # … plate-top groove to the wire pass (static under the cap)
    base -= B(-6.0, 0.0, -24.0, -2.0, zb - 2.0, zb + 0.01)
    base -= B(0.0, F + 8.0, -1.5, 1.5, zb - 2.0, zb + 0.01)                                         # tactile + ToF lead groove on the plate top
    base -= B(F + 2.0, F + 13.0, -22.0, -16.0, -118.5, -116.4)                                      # ToF board pocket in the end block (flush)
    base -= B(F + 6.0, F + 8.0, -16.0, 1.0, -118.5, -116.5)                                         # ToF lead groove to the tactile channel
    out.append(("grip_base", base, "white"))
    # ---- fixed rack (printed on its side, 4 × M3 from the plate top into heat-set inserts)
    rk = rack(g["rack_x"][0], g["rack_x"][1], g["z_pitch"], True, g["y_pin"][0], g["y_pin"][1], back=g["rack_back"], phase=0.0)
    for xr in RACK_SCREW_X:
        rk -= cyl_z(xr, (g["y_pin"][0] + g["y_pin"][1]) / 2, 2.0, zp - 4.0, zp + 0.1)
    out.append(("grip_rack", rk, "dark"))
    out += [(f"grip_rod_{k}", cyl_x(y, zr, ROD_D / 2, x0 + 0.5, g["rod_x1"]), "steel") for k, y in enumerate(g["rod_y"])]
    # ---- moving: carriage + finger (one print), STS3215, 36T pinion
    cx0, cx1 = M - FINGER["t"] - g["c_len"], M - FINGER["t"]
    car = B(cx0, cx1, y0c, y1c, g["c_bot"], g["c_top"])
    sx0, sx1 = cx1 - 1.6 - SERVO["l"], cx1 - 1.6
    ys0, ys1 = g["y_servo"]
    car -= B(sx0 - 0.3, sx1 + 0.3, ys0 - 0.3, ys1 + 1.0, g["z_s"] - SERVO["w"] / 2 - 0.3, g["z_s"] + SERVO["w"] / 2 + 0.3)  # servo pocket (open +Y)
    for y in g["rod_y"]:
        car -= cyl_x(y, zr, BORE_D / 2, cx0 - 1, cx1 + 1)
    car -= B(cx0 + 4.0, cx0 + 12.0, y0c - 0.1, ys0, g["c_bot"] + 3.0, g["z_s"] + 4.0)              # servo lead exit (−Y, connector end)
    fm, mpad, _ = finger(M, -1, g["c_top"], toe=FINGER["toe_deg"], pull_lip=True, z_v=-118.0 - FINGER["v_top"])
    root = B(M - FINGER["t"], M, y0c, y1c, -118.0, g["c_top"])                  # full-width root block: the jaw's root closes flush on the end block
    root = Pos(M, 0, Z_TIP) * Rot(0, -FINGER["toe_deg"], 0) * Pos(-M, 0, -Z_TIP) * root
    jaw = car + fm + root
    out.append(("jaw_moving", jaw, "white"))
    xs = M - g["shaft_in"]
    out.append(("grip_servo", B(sx0, sx1, ys0, ys1, g["z_s"] - SERVO["w"] / 2, g["z_s"] + SERVO["w"] / 2)
                + cyl_y(xs, g["z_s"], 10.0, ys1, ys1 + HORN_T), "dark"))
    theta = -(opening / g["r_p"])                                  # rolls on the fixed rack (phase from the closed pose)
    out.append(("grip_pinion", pinion(g["n"], xs, g["z_s"], g["y_pin"][0], g["y_pin"][1], theta + PIN_PHASE[g["n"]]), "dark"))
    out += [("finray_fixed", fpad, "orange"), ("pad_moving", mpad, "orange"),
            ("pad_fixed", B(F + 1.6, F + 4.4, -6.0, 6.0, -163.0, -151.0), "dark"),
            ("finger_hook", hook(F + FINGER["t"], +1), "dark"),
            ("palm_tof", B(F + 2.5, F + 12.5, -21.5, -16.5, -118.0, -116.5), "dark")]
    if cam:
        out[0] = ("grip_base", out[0][1] + camera("rack1")[1], "white")
        out.append(("wrist_cam", camera("rack1")[0], "dark"))
    return out


RACK_SCREW_X = (-95.0, -45.0, 5.0)
PIN_PHASE = {36: math.pi / 36, 18: math.pi / 18}               # tooth phase that meshes the rack at the closed pose (visual)


# ------------------------------------------------------------------------------------------------ rack2 (a)
R2 = dict(plate_t=6.0, n=18, rod_y=(-31.5, 30.5), blk=20.0, wall=4.0, stop_gap=1.0, y_pin=(17.0, 17.0 + FACE_B),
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
        car += B(bx0, bx1, py1 + 2.0, yh - 0.5, g["bridge"][1] - 0.01, -116.0)
        for y in (ry0, ry1):
            car -= cyl_x(y, zr, BORE_D / 2, bx0 - 1, bx1 + 1)
        fb, pad, (pz0, pz1) = finger(face, sgn, g["bridge"][1], toe=FINGER["toe_deg"] if nm == "A" else 0.0, pull_lip=(nm == "A"))
        out.append((f"jaw_{'moving' if nm == 'A' else 'b'}", car + fb, "white"))
        rx0, rx1 = (bx0, bx0 + L) if sgn < 0 else (bx1 - L, bx1)
        shift = (-(opening / 2)) if nm == "A" else (opening / 2)
        web = B(rx0, rx1, py1 - 0.01, py1 + 2.01, zp_ + DED, zp_ + DED + 4.0) if down else B(rx0, rx1, py1 - 0.01, py1 + 2.01, zp_ - DED - 4.0, zp_ - DED)
        out.append((f"grip_rack_{nm.lower()}", rack(rx0, rx1, zp_, down, py0, py1, back=4.0, phase=shift) + web, "dark"))   # web to the +Y rod block
        if nm == "B":
            out += [("finray_fixed", pad, "orange"), ("finger_hook", hook(face + FINGER["t"], +1, z_top=g["bridge"][1] - 1.0, screws_z=HOOK_SCREW_Z2), "dark"),
                    ("pad_fixed", B(face + 1.6, face + 4.4, -6.0, 6.0, -163.0, -151.0), "dark")]
        else:
            out.append(("pad_moving", pad, "orange"))
    out += [(f"grip_rod_{k}", cyl_x(y, zr, ROD_D / 2, x0 + 0.5, x1 - 0.5), "steel") for k, y in enumerate((ry0, ry1))]
    out.append(("palm_tof", B(-24.0, -14.0, -21.0, -16.0, g["sl_bot"] + 0.05, g["sl_bot"] + 1.55), "dark"))   # in a pocket in the sleeve floor
    if cam:
        out[0] = ("grip_base", out[0][1] + camera("rack2")[1], "white")
        out.append(("wrist_cam", camera("rack2")[0], "dark"))
    return out


# ------------------------------------------------------------------------------------------------ shared
MOVING = {"rack1": ("jaw_moving", "grip_servo", "grip_pinion", "pad_moving"),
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
CAMS = {"rack1": dict(c=(32.0, -44.0, -124.0), target=(15.0, 0.0, -160.0)),
        "rack2": dict(c=(48.0, -56.0, -118.0), target=(20.0, 0.0, -160.0))}
CAM = dict(size=(25.0, 25.0, 16.0))                                # OV9281 USB board + lens (ESTIMATE)


def camera(variant):
    """(camera part, bracket part) in the hand frame, at roll 0. The bracket is part of grip_base."""
    c, t = CAMS[variant]["c"], CAMS[variant]["target"]
    d = [t[i] - c[i] for i in range(3)]
    ry = math.degrees(math.atan2(-d[0], -d[2]))
    rx = math.degrees(math.atan2(d[1], math.hypot(d[0], d[2])))
    cam = Pos(*c) * Rot(rx, -ry, 0) * Box(*CAM["size"])
    if variant == "rack1":
        br = B(32.0, 40.0, -38.0, -24.2, -112.0, -106.39) + B(26.0, 38.0, -40.0, -30.0, -119.0, -111.9)   # arm under the plate off the end block −Y face; the camera seats on its foot
    else:
        br = B(36.0, 60.0, -50.0, -36.5, -106.4, -100.4) + B(40.0, 56.0, -50.0, -44.0, -108.0, -106.39)   # ear on the plate −Y edge
    return cam, br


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
                "ISO 4762 M3 × 8 on the horn's 9.9 mm square (as the KX44 horn adapter)", removed=("grip_base",))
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
    add("hook pin Ø3 × 22", "pin", 3.0, 22.0, (hb - HOOK["plate_t"] + HOOK["proud"] - 3.0, FINGER["w"] / 2, Z_TIP + HOOK["above_tip"] + HOOK["h"] / 2),
        (0, 1, 0), "ISO 2338 Ø3 m6 × 22 steel dowel along the lip (D21)", removed=())
    cc = CAMS[variant]["c"]
    for dx in (-6.0, 6.0):
        add(f"camera M2 x {cc[0] + dx:+.0f}", "shcs", 2.0, 8.0, (cc[0] + dx, cc[1] - 13.0, cc[2] + 4.0), (0, -1, 0),
            "M2 × 8 through the camera board into the bracket (ESTIMATE)", removed=("wrist_cam",))
    return out


def masses(variant, density=1.30):
    """kg, FROM CAD volumes: printed PETG-CF at 70 % effective density (as hand.masses), steel 7.85, silicone 1.2."""
    P = dict((n, p) for n, p, _ in parts(variant))
    pr = sum(P[n].volume for n in P if n in ("grip_base", "jaw_moving", "jaw_b", "grip_rack", "grip_rack_a", "grip_rack_b", "grip_pinion",
                                                  "grip_servo_sleeve")) / 1e6 * density * 0.7
    out = {"printed (base, carriage(s) + fingers, rack(s), pinion)": pr,
           "Ø6 steel rods": sum(P[n].volume for n in P if n.startswith("grip_rod")) * 7.85e-6,
           "hook (PETG-CF 80 %) + Ø3 pin": P["finger_hook"].volume / 1e6 * density * 0.8 + 0.0012,
           "silicone pads": (P["finray_fixed"].volume + P["pad_moving"].volume) * 1.2e-6,
           "screws, inserts, set screws (ESTIMATE)": 0.006 + 0.0004 * len(fasteners(variant)),
           "tactile board + ToF board (ESTIMATE, as today)": 0.006}
    cam, br = camera(variant)
    out["camera bracket (PETG-CF, 70 %)"] = br.volume / 1e6 * density * 0.7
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
    "rack1": [
        ("grip_base", "Ø8 wire pass (spindle bore) through the plate", (0, 0, -103), "L/R-TRK-W"),
        ("grip_base", "plate-top groove 5 × 2 from the flex slot to the wire pass (static under the palm cap)", (-35, -24.5, -101.4), "L/R-GRP"),
        ("grip_base", "flex-lead slot through the plate at x −70…−60 (the rolling loop's fixed end)", (-65, -27, -103), "L/R-GRP"),
        ("grip_base", "flex-loop channel y −30.5…−24.6 under the plate, floor lip (guarded rolling loop, R 15, ±55 mm)", (-60, -27, -126), "L/R-GRP"),
        ("jaw_moving", "servo lead exit window in the carriage's −Y wall at the connector end", (-131, -23.4, -134), "L/R-GRP"),
        ("grip_base", "tactile lead channel 1.5 × 4 up the fixed finger's back + Ø4 up through the end block and the plate", (39, 0, -135), "L/R-TAC"),
        ("grip_base", "MLX90393 pocket behind the fixed pad + lead slot to the back channel", (33, 0, -157), "L/R-TAC"),
        ("finger_hook", "matching 4 × 1.6 groove in the hook plate over the finger's back channel", (40.8, 0, -140), "L/R-TAC"),
        ("grip_base", "ToF seat under the end block + lead groove to the tactile channel; plate-top groove to the wire pass", (37, -19, -118), "L/R-TOF"),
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
    jaw = {"jaw_moving", "pad_moving", "grip_base", "finray_fixed", "jaw_b", "finger_hook", "pad_fixed"}
    return s <= jaw and ("jaw_moving" in s or "pad_moving" in s)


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
    for L, what in ((52.0, "rack1 finger (52 mm free, root at the rod layer)"), (31.0, "rack2 finger (31 mm free, root at the bridge)")):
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
    h = HOOK
    Fh = 100.0
    M = Fh * h["proud"] / 2
    sig = 6 * M / (b * h["h"] ** 2)
    rows.append(dict(case="hook lip: 100 N static (B7), at mid-reach, root section 22 × 8", M_Nmm=round(M), sigma_MPa=round(sig, 2), SF=round(S_y / sig, 1),
                     deflection_mm=None, note="the Ø3 pin is not counted (it carries most of it, D21)"))
    e = FINGER["t"] / 2 + h["plate_t"] + h["proud"] / 2
    sig = 6 * Fh * e / (b * t ** 2) + Fh / (b * t)
    rows.append(dict(case="fixed finger root (rack1) under the 100 N hook load: bending at e = 13.5 mm + axial", M_Nmm=round(Fh * e), sigma_MPa=round(sig, 2),
                     SF=round(S_y / sig, 1), deflection_mm=None, note="load path hook → finger → end block → plate → spindle; the rack, rods and carriage carry none of it"))
    tau = Fh / 2 / (math.pi * 2.5 ** 2 / 4 * 0.85)
    rows.append(dict(case="hook screws 2 × M3 in shear (100 N), and the heat-set inserts", M_Nmm=None, sigma_MPa=round(tau, 1), SF=round(0.6 * 640 / tau, 0),
                     deflection_mm=None, note="8.8 steel τ_allow ≈ 0.6 × 640; the inserts see 50 N each (pull-out ≈ 700 N, ESTIMATE)"))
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
              "finger_hook": "on its side (lip and pin bore in-layer), PETG-CF", "grip_servo_sleeve": "flat, open face up"}
    rows = []
    for n, p, _ in parts(variant):
        if n not in orient:
            continue
        bb = p.bounding_box()
        dims = sorted([bb.max.X - bb.min.X, bb.max.Y - bb.min.Y, bb.max.Z - bb.min.Z], reverse=True)
        rows.append(dict(part=n, dims=[round(x, 1) for x in dims], fits=dims[0] <= 256.0, orientation=orient[n]))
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
        res[v] = r
    res["pivot"] = dict(envelope=pivot_envelope(), masses=pivot_gripper_mass())
    res["pivot"]["mass_kg"] = round(sum(res["pivot"]["masses"].values()), 4)
    res["calcs"] = hand_calcs()
    (docs / "gripper_rack.json").write_text(json.dumps(res, indent=1, default=str))
    return res


if __name__ == "__main__":
    import sys
    r = run(quick="--quick" in sys.argv)
    for v in VARIANTS:
        e = r[v]["envelope"]
        print(v, "mass", r[v]["mass_kg"], e, r[v]["mesh"])
        for s in r[v]["sweep"]:
            print("  ", s)
        print("  pinch", [(p["moving"], p["static"], p["verdict"]) for p in r[v]["pinch"] if p["verdict"] != "ok (always ≤ 8 or ≥ 25)"])
        print("  tools", [(t["label"], t["blocked_by"]) for t in r[v]["tools"] if not t["ok"]])
    print("pivot", r["pivot"])
