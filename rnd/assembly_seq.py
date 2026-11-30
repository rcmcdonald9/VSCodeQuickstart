"""Assembly-sequence check (external review #1, finding 1 → queue A1).  python -m rnd.assembly_seq

The clash checks prove that parts don't overlap; they don't prove that the parts can be put together. This checks two
things for every drive shaft:

1. **Loose-part slide-on.** Each bearing (bore d) **and each separate pulley or hub** (its smallest bore: a hex or
   double-D counts by its across-flats) must reach its seat from at least one end of the *same printed piece* without
   passing a section wider than d/2 (radius profile sampled every 0.5 mm along the shaft axis). Astra review #2b found
   that loop 40's split pulleys failed this (a Ø40 round tube can't pass a 34.4 mm hex bore); the pulley rows were added.
2. **Shaft insertion.** A one-piece shaft carrying an element wider than the bearing seats of the walls it passes
   through (an integral pulley, flange or ferrule between or beyond two walls of a one-piece link) can't be put in.
   The shaft must be split (bolted pulley / flange), or the link must be split.
3. **Tool access (R14 (c), Fable review C3; probe = the requirement since Astra #3 major 13).** Every drive-train fastener
   (cartridge flange ears, rear caps, seat caps, pinch clamps, pitch hub, yaw flange, the inline roll's motor and clevis
   bolts) must have R14 (c)'s Ø12 clear along its axis for ≥ 50 mm on the assembled robot (a 7 mm socket on a 1/4" bit
   holder, or a hex driver's shank, both ≤ Ø12; inside a counterbore the hex key itself, Ø3.5 across corners for M4, to
   the mouth). A ball-end at ≤ 25° is reported but is not a pass: R14 (c) asks for access along the axis.
4. **Cartridge swap (R14 (d)).** Each bolted cartridge must come out with the shaft in place and its BELT IN THE CHECK: a
   closed belt loop encircles the stub, so the stub must leave the loop along its axis (its lowest point above the belt's
   top edge) before any sideways move; the pinion may slide through the belt only during that axial move.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from build123d import Box, Pos, Rot

DOCS = Path(__file__).resolve().parent.parent / "docs" / "rnd"


def profile(part, z0, z1, step=0.5):
    """Max radius about the local Z axis for slabs z ∈ [z0, z1] (part already in its axis frame)."""
    zs, rs = [], []
    for z in np.arange(z0, z1 + 1e-9, step):
        sl = part & Pos(0, 0, z) * Box(400, 400, step)
        try:
            v = sl.volume
        except Exception:
            v = 0
        if v <= 1e-6:
            r = 0.0
        else:
            bb = sl.bounding_box()
            r = max(abs(bb.min.X), abs(bb.max.X), abs(bb.min.Y), abs(bb.max.Y))
        zs.append(z); rs.append(r)
    return np.array(zs), np.array(rs)


def slide_on(part, j0, j1, d, tol=0.15):
    """Can a bearing of bore d reach the journal z ∈ [j0, j1] from either end of the part? Returns (ok, side)."""
    bb = part.bounding_box()
    zb, rb = profile(part, bb.min.Z, j0)
    zt, rt = profile(part, j1, bb.max.Z)
    lim = d / 2 + tol
    below = bool(np.all(rb[:-1] <= lim)) if len(rb) > 1 else True
    above = bool(np.all(rt[1:] <= lim)) if len(rt) > 1 else True
    return below or above, ("−Z end" if below else "+Z end" if above else "blocked both ways")


def cases():
    """(name, part in its axis frame (axis = Z), [(journal z0, z1, bore d)], insertion note or None)."""
    from .parts import arm, base, roll, shoulder
    from .parts import belt_stage as bs
    C = []
    # D19 (2026-11-27): pitch and elbow are one-piece tube + pulley (like yaw, loop 44); roll is still split (roll.py)
    ps = Rot(90, 0, 0) * shoulder.pitch_shaft()           # z = y: the outboard end (double-D, bolted pitch hub) at +Z
    C.append(("pitch shaft (D19: 60T one piece; pitch hub bolted on the outboard double-D, outer wall bolted on after the shaft)", ps,
              [(shoulder.W_IN - 3.0, shoulder.W_IN + 3.0, 40.0), (shoulder.W_OUT - 3.0, shoulder.W_OUT + 3.0, 40.0)], None))
    if roll.INLINE:
        # D24 inline roll: no roll shaft or pulley. The 61806 (in roll_arm_rear) slides onto the roll link's Ø30 stub from −X;
        # only roll-link material inside the bearing's path (r ≤ 25 about the roll axis) can block it.
        from build123d import Cylinder
        st = Rot(0, -90, 0) * Pos(0, -roll.ROLL_Y, 0) * (roll.roll_link() & Pos(0, roll.ROLL_Y, 0) * Rot(0, 90, 0) * Cylinder(25, 400))
        C.append(("roll stage, D24 inline GIM8108-36 (no shaft or pulley; 61806 onto the roll link's stub from −X, clevis bolted to the output flange)", st,
                  [(roll.W1[0], roll.W1[1], roll.BRG_R["d"])], None))
    else:
        rs = Rot(0, -90, 0) * Pos(0, -roll.ROLL_Y, 0) * roll.roll_shaft()   # +X → +Z
        C.append(("roll shaft (D19: 80T printed on the tube; bearings from both ends, into the walls' capped U-slots from below; clevis caps on top)", rs,
                  [(roll.W1[0], roll.W1[1], 40.0), (roll.W2[0], roll.W2[1], 40.0)], None))
    ys = Pos(0, -roll.ROLL_Y, 0) * roll.yaw_shaft()
    C.append(("yaw shaft (D19, loop 44: 40T + spring hub one piece; up into the top plate, bottom plate bolted on, flange last)", ys,
              [(roll.P1[0], roll.P1[1], 40.0), (roll.YAW_BRG_B[0], roll.YAW_BRG_B[1], 40.0)], None))
    eh = Rot(90, 0, 0) * arm.elbow_pulley_hub()           # z = y (loop 40 used Rot(-90): z = −y, which mirrored the journals)
    C.append((f"elbow shaft (D19: {arm.E_TEETH}T one piece; 2 × 61808 in capped U-seats + 2 × 6708; the cassette goes in from below)", eh,
              [(arm.CAS_A[0], arm.CAS_A[1], 40.0), (arm.CAS_B[0], arm.CAS_B[1], 40.0), (-54 - 3.5, -54 + 3.5, 40.0), (54 - 3.5, 54 + 3.5, 40.0)], None))
    st = dict((n, p) for n, p, _ in bs.small_stage_v4(20))
    C.append(("D26 direct stage, stub v5 (Astra #3 m7: C45+QT integral pinion shaft = Ø42 flange on the motor output + neck + hobbed 20T + Ø12 seat, one piece; the 6001 slides on from its free end) at pitch, yaw, elbow",
              st["kx_hub_v2"] + st["shaft_12"] + st["al_pulley"],
              [(bs.V4["jB"][0], bs.V4["jB"][1], bs.BRG_B["d"])], None))
    from .parts import hand
    sp = dict((n, p) for n, p, _ in hand.wrist_roll_parts())["wr_spindle"]
    zf = hand.wrist_roll_face_z()
    C.append(("D16 wrist-roll spindle (loop 43: from above, shoulder on the upper bearing; bearings from below, end cap)", sp,
              [(zf - 10.0, zf - 3.0, hand.BRG_WR["d"]), (zf - 17.0, zf - 10.0, hand.BRG_WR["d"])], None))
    ws = base.wheel_shaft()
    C.append(("wheel shaft + flange (×4; W24b: plates 4 mm inboard, tied to the hub by 2 × M4 (W25d, was 4))", ws,
              [(z0 + 0.5, z0 + 7.5, 40.0) for z0 in base.POD_PLATES], None))
    return C



# ---------------------------------------------------------------------------------------------------------------------
# R14 (c) tool access and (d) cartridge swap (Fable review C3, 2026-11-27). Both run on the whole robot (robot.build) at a
# service pose, left arm, covers off (they are not built), plus the parts listed in REMOVED for the step.
#
# (c) Astra #3 major 13 (2026-11-28): the probe is R14 (c) itself, Ø12 straight along the screw axis for 50 mm from the
#     head (inside a counterbore the hex key, Ø3.5, to the counterbore mouth); it was a Ø6 × 80 shank with a ball-end
#     fallback. Ball-end (Ø6, 8 azimuths at 15° / 25°) is still tried and reported, as a deviation, not a pass. Blocked =
#     the probe overlaps another part by > 0.5 mm³.
# (d) A cartridge swap passes when, with its flange screws out (they pass (c)), the cartridge (sleeve + cap + motor +
#     motor-side Oldham adapter + disc) slides out along its axis, sampled every 2.5 mm, without touching anything that
#     stays (belt, pulley, shaft, bearings, shaft-side Oldham hub, walls): first until it is disengaged (spigot lip and
#     Oldham tongue clear, 6 mm), then either straight on until it has cleared its own length, or sideways (stage ±X/±Y,
#     150 mm) from any disengaged position. The belt and the shaft never move.
SERVICE_POSE = dict(lift=0.75, pitch=0.0, elbow=-90.0, wrist=0.0)   # arm down, forearm level (hand clear of the base)
REMOVED_ALWAYS = ("cover", "boot", "duct")         # D23 covers / boots / ducts come off first for any drive service
REMOVED_AT = {"pitch": ("torso_shell", "bracket_slot")}   # the pitch cartridges sit inside the torso: its half-shell comes off; D26: + the exit-slot key and strap
DRIVER = dict(r=6.0, L=50.0, key_r=1.75, tilts=(15.0, 25.0), az=8, tol=0.5, ball_r=3.0, ball_L=80.0)   # R14 (c): Ø12 × 50
# R14 (d) with the belt (Astra #3 m13): the closed loops (pitch, elbow, yaw) are built here in each stage frame and stay put.
# Where the stub cannot leave the loop along its axis (the pitch: 12.6 mm behind the rear cap, the stub needs ≈ 34 mm), the
# swap sequence takes the loop off first: arm detached, pitch hub (4 tie nuts) and the outer wall (3 × M4; it carries the
# 6001 bushing) off, the belt off the flangeless 60T and the pinion's free end, then the cartridge goes 8.5 mm up and out
# through wall A's U-slot. The outer wall must then go back to ≤ 0.05 mm (2 dowels, belts.STUB_MISALIGN bond) or the
# bushing re-bonded.
BELT_LOOPS = ("pitch", "elbow", "yaw")
SWAP_BELT_OFF = {"pitch": ("bracket_wall", "pitch_hub", "l_roll_", "l_arm_")}


def _frames(pose=SERVICE_POSE):
    """Location of each module frame in the robot frame (left arm), as robot.build places them."""
    from build123d import Pos, Rot
    from .params import BASELINE as D
    from .parts import arm, roll, shoulder
    a = D.arm
    sh = Pos(a.shoulder_x * 1000, a.shoulder_y * 1000, pose["lift"] * 1000)
    piv = sh * Rot(0, pose["pitch"], 0)
    up = piv * Pos(0, roll.ROLL_Y, -roll.YAW_DROP)
    fe = up * Pos(0, 0, -arm.ELBOW_Z) * Rot(0, pose["elbow"], 0)
    return dict(shoulder=sh * Pos(0, -(shoulder.Y_FER + 18), 0), roll=piv, arm=up, forearm=fe,
                hand=fe * Pos(0, 0, -arm.FORE_L) * Rot(0, pose["wrist"], 0), world=Pos(0, 0, 0))


def _robot(pose=SERVICE_POSE):
    from .parts import robot
    poses = {s: dict(pitch=pose["pitch"], elbow=pose["elbow"], wrist=pose["wrist"]) for s in ("l", "r")}
    parts = [(n, p) for n, p, _ in robot.build(pose["lift"], poses) if not n.startswith("r_")]
    return [(n, p, p.bounding_box()) for n, p in parts]


def _overlap(bb, cb, pad=0.0):
    return (bb.min.X - pad < cb.max.X and bb.max.X + pad > cb.min.X and bb.min.Y - pad < cb.max.Y and bb.max.Y + pad > cb.min.Y
            and bb.min.Z - pad < cb.max.Z and bb.max.Z + pad > cb.min.Z)


def _hits(probe, parts, skip=()):
    bb = probe.bounding_box()
    out = []
    for n, p, pb in parts:
        if any(k in n for k in skip) or not _overlap(bb, pb):
            continue
        try:
            v = (probe & p).volume
        except Exception:
            v = 0.0
        if v > DRIVER["tol"]:
            out.append(n)
    return out


def _driver(T, pt, ax, cb=0.0, tilt=0.0, az=0.0):
    """Driver probe in the robot frame: hex key (r key_r) through cb mm of counterbore, then the Ø6 shank, total L,
    along ax tilted by tilt° toward azimuth az (about the head point)."""
    import math as _m
    import numpy as _np
    from build123d import Align, Cylinder, Plane
    u = _np.array(ax, float) / _np.linalg.norm(ax)
    if tilt:
        x = _np.cross(u, [0, 0, 1] if abs(u[2]) < 0.9 else [1, 0, 0]); x /= _np.linalg.norm(x)
        y = _np.cross(u, x)
        t, f = _m.radians(tilt), _m.radians(az)
        u = _m.cos(t) * u + _m.sin(t) * (_m.cos(f) * x + _m.sin(f) * y)
    MINZ = (Align.CENTER, Align.CENTER, Align.MIN)
    p0 = _np.array(pt, float) + 0.3 * u
    pr = None
    if cb > 0.3:
        pr = Plane(origin=tuple(p0), z_dir=tuple(u)).location * Cylinder(DRIVER["key_r"], cb, align=MINZ)
    p1 = p0 + max(cb, 0.0) * u
    r, L = (DRIVER["ball_r"], DRIVER["ball_L"]) if tilt else (DRIVER["r"], DRIVER["L"])
    sh = Plane(origin=tuple(p1), z_dir=tuple(u)).location * Cylinder(r, max(L - max(cb, 0.0), 1.0), align=MINZ)
    return T * (sh if pr is None else pr + sh)


def drives():
    """joint → "direct" (D26 stage v4: the pulley, stub and 6001 leave with the cartridge) or "oldham" (D24 v3), from each
    module's DRIVE (default "oldham")."""
    from .parts import arm, roll, shoulder, upper
    d = lambda mod: getattr(mod, "DRIVE", "oldham")
    return {"pitch": d(shoulder), "elbow": d(arm), "yaw": d(roll), "lift": d(upper), "roll (belt)": d(roll)}


def ear_sites(fr=None):
    """(joint, stage→robot Location, motor, ear site) of every bolted cartridge. The site is the module's EAR_SITE (the
    pattern its CAD passes to belt_stage), "default" when the module names none."""
    from .parts import arm, cartridge_m as cm, roll, shoulder, upper
    fr = fr or _frames()
    s = lambda mod: getattr(mod, "EAR_SITE", "default")
    out = [("pitch", fr["shoulder"] * shoulder._ST, shoulder.MOT, s(shoulder)), ("elbow", fr["arm"] * arm.STAGE, arm.MOT, s(arm)),
           ("yaw", fr["roll"] * roll.YAW_T, cm.MOTOR, s(roll)), ("lift", upper.lift_stage_T(), cm.MOTOR, s(upper))]
    if not roll.INLINE:
        out.append(("roll (belt)", fr["roll"] * roll.ROLL_T, cm.MOTOR, s(roll)))
    return out


def fasteners(fr=None):
    """(joint, label, frame Location, point, axis, counterbore depth, removed-for-this-step name keys, kind) for every drive
    train fastener R14 (c) covers. kind 'swap' = undone for a cartridge swap; 'service' = other drive-train service."""
    import math as _m
    from build123d import Pos, Rot
    from .parts import arm, cartridge_m as cm, hand, roll, shoulder, upper
    fr = fr or _frames()
    out = []
    # bolted cartridge ears (D24 v2): pitch, elbow, yaw, lift (+ the belt roll when PIP_ROLL_DRIVE=belt)
    for j, T, m, site in ear_sites(fr):
        for lab, pt, ax in cm.ear_fasteners(m, site):
            out.append((j, f"flange {lab} (M4, site {site})", T, pt, ax, 0.0, (), "swap"))
    # D26: the exit-slot strap's 4 × M4 (key and strap come off for a pitch swap)
    for lab, pt, ax in getattr(shoulder, "slot_key_fasteners", lambda: [])():
        out.append(("pitch", lab, fr["shoulder"], pt, ax, 0.0, (), "swap"))
    # D26: the pitch idler's M5 axle bolt, head on the outer wall's outboard face (loosened to release the belt for a swap)
    if hasattr(shoulder, "idler"):
        g = shoulder.idler()
        x, y = g["centre"]
        out.append(("pitch", "idler axle M5 (head on the outer wall)", fr["shoulder"] * shoulder._ST, (x, y, g["wall_b_out"] - 5.0), (0.0, 0.0, -1.0),
                    0.0, (), "swap"))
    # pitch (C1): the 4 HUB_TIE nuts on the clamp ring in the detach-face recess (arm detached; the studs are Loctited into
    # the crank, nothing to undo inboard), outer wall (3 × M4 into the web)
    ht = shoulder.HUB_TIE
    for a in shoulder._tie_angles():
        x, z = ht["r"] * _m.cos(a), ht["r"] * _m.sin(a)
        out.append(("pitch", f"pitch hub tie nut M4 {_m.degrees(a):.0f}° (arm detached)", fr["shoulder"], (x, shoulder.Y_FER + 18 - ht["face_gap"], z), (0, 1, 0),
                    0.0, ("l_roll_", "l_arm_"), "service"))
    for z in shoulder.WEB_INSERTS_Z:
        out.append(("pitch", f"outer wall M4 z {z:.0f}", fr["shoulder"], (shoulder.WEB_X, shoulder.W_OUT + shoulder.WALL_T / 2 + 4.0, z), (0, 1, 0), 0.0, (), "service"))
    # elbow: bolted seat caps from below (bone cap off), forearm pinch clamp (2 × M5, head on either side)
    for side, sc in arm.SEAT_SCREW.items():
        head_h = 4.0 if side == "-" else 3.0
        z_head = arm.CAP_Z + 4.5 + sc["head_z"] - head_h
        for x in (-sc["x"], sc["x"]):
            out.append(("elbow", f"seat cap {side}Y M{4 if side == '-' else 3} x {x:+.0f} (bone cap off)", fr["arm"], (x, sc["y"], z_head), (0, 0, -1),
                        z_head - (arm.CAP_Z + 0.2), ("bone_cap",), "service"))
    for yy in (arm.FORE_Y - 5.5, arm.FORE_Y + 5.5):
        xs = _m.sqrt(40.0 ** 2 - 29.0 ** 2)
        out.append(("elbow", f"forearm pinch M5 y {yy:.1f}", fr["forearm"], (xs + 5.0, yy, 29.0), (1, 0, 0), 0.0, (), "service"))
        out.append(("elbow", f"forearm pinch M5 y {yy:.1f} (head −X)", fr["forearm"], (-xs - 5.0, yy, 29.0), (-1, 0, 0), 0.0, (), "service"))
    # yaw (C1): flange → tube tie, 6 × M3 from the tube's top end (heads on the clamp ring in the counterbore). Tightened on
    # the bench before the yaw block goes onto the roll output (roll.py YAW_TIE), so probed on the yaw block alone ("only:"),
    # before its AS5048A board (2 × M2) goes on over the tube end.
    lv = roll.yaw_tie_levels()
    for a in roll._yaw_tie_angles():
        r = roll.YAW_TIE["r"]
        out.append(("yaw", f"yaw tie M3 {_m.degrees(a):.0f}° (bench: yaw block off the roll output)", fr["roll"],
                    (r * _m.cos(a), roll.ROLL_Y + r * _m.sin(a), lv["head"] + roll.YAW_TIE["head_h"]), (0, 0, 1), 0.0, ("only:l_roll_yaw_", "l_roll_yaw_enc_pcb"), "service"))   # the AS5048A board goes on after
    # wrist: hand off (6 × M3 palm screws from the palm's −Y face), then the can flange (6 × M3 from the hand side)
    for k in range(6):
        a = _m.pi / 3 * k
        out.append(("wrist", f"palm M3 {60 * k}°", fr["hand"], (hand.PALM_SCREW_R * _m.cos(a), -19.5, hand.PALM_SCREW_R * _m.sin(a)), (0, -1, 0), 1.0, (), "swap"))
    for k in range(6):
        a = _m.pi / 3 * k + _m.pi / 6
        r = hand.CAN_FL["bolt_r"]
        out.append(("wrist", f"can flange M3 {_m.degrees(a):.0f}° (hand off)", fr["forearm"], (r * _m.cos(a), arm.WRIST_Y0 - hand.CAN_FL["t"] - 3.0, -arm.FORE_L + r * _m.sin(a)), (0, -1, 0), 0.0,
                    ("l_arm_hand_",), "swap"))
    # inline roll (roll.py, read-only here): 8 × M4 motor → roll link floor, 8 × M5 output adapter → clevis arm
    if roll.INLINE:
        m36 = roll.MOT36
        for k in range(m36["rear_n"]):
            a = 2 * _m.pi * k / m36["rear_n"] + roll.REAR_ANG0
            y, z = roll.ROLL_Y + m36["rear_pcd"] / 2 * _m.cos(a), m36["rear_pcd"] / 2 * _m.sin(a)
            out.append(("roll (inline)", f"motor {roll.REAR_SCREW['size'].split(' ISO')[0]} {_m.degrees(a):.0f}° (yaw block + rear arm off)", fr["roll"], (roll.X_FLOOR[0], y, z), (-1, 0, 0), 0.0,
                        ("l_roll_yaw_", "l_roll_roll_arm_rear", "l_arm_"), "service"))      # M1: head flush in its counterbore
        for k in range(roll.ADAPT["n"]):
            a = 2 * _m.pi * k / roll.ADAPT["n"] + _m.pi / roll.ADAPT["n"]
            y, z = roll.ROLL_Y + roll.ADAPT["pcd"] / 2 * _m.cos(a), roll.ADAPT["pcd"] / 2 * _m.sin(a)
            out.append(("roll (inline)", f"clevis M5 {_m.degrees(a):.0f}° (spring ring + hub off)", fr["roll"], (roll.X_ARM_F[1], y, z), (1, 0, 0), 0.0,
                        ("l_roll_roll_spring_",), "service"))
    return out


def w26a_fasteners(fr=None):
    """W26a structural fasteners for R14 (c), same rows as fasteners() (kept out of it so web_export_cad's guide list, which
    every guide step must place, is unchanged until the guide owner adds them): the shoulder ties' M5, the head bracket's
    M5 and the electronics deck's M3."""
    from .parts import shoulder, upper
    fr = fr or _frames()
    out = []
    # W26a: the shoulder tie's 2 × M5 into the carriage's top end (module frame; heads on the 6 mm flange), torso top collar off
    tie = getattr(shoulder, "SHOULDER_TIE", None)
    if tie:
        zt = tie["z"][1] + tie["flange"][0] + 4.0
        for mx, my in tie["m5"]:
            out.append(("pitch", f"shoulder tie M5 x {mx:.0f} (torso shell + top collar off)", fr["shoulder"], (mx, my, zt), (0, 0, 1), 0.0, ("collar_top",), "service"))
    # W26a: the head bracket's M5 into the mast's rivet nut (−Y side, mast cap off) and the electronics deck's 2 × M3 (from the
    # front); robot-frame rows go under "lift" (the joint web_export_cad places in the robot frame)
    if hasattr(upper, "HEAD_SOCKET"):
        out.append(("lift", "head bracket → mast M5 (mast cap off)", fr["world"], (upper.MAST_X, -upper.W / 2 - 8.0 - 4.0, upper.Z_TOP - upper.HEAD_SOCKET["depth"] / 2), (0, -1, 0),
                    0.0, ("mast_cap",), "service"))
    if hasattr(upper, "HUB_TRAY"):
        k = upper.HUB_TRAY
        for xx, yy in k["screws"]:
            out.append(("lift", f"electronics deck M3 y {yy:+.0f} (boards off)", fr["world"], (k["flange"][1] + 3.0, yy, 750.0 + k["screw_z"]), (1, 0, 0), 0.0, (), "service"))
    return out


def tool_access(parts=None, fr=None):
    """R14 (c): one row per fastener: (joint, label, kind, ok, how, blockers)."""
    parts = parts if parts is not None else _robot()
    rows = []
    for j, lab, T, pt, ax, cb, removed, kind in fasteners(fr) + w26a_fasteners(fr):
        only = [k[5:] for k in removed if k.startswith("only:")]        # bench step: probe on that sub-assembly alone
        removed = tuple(k for k in removed if not k.startswith("only:")) + REMOVED_ALWAYS + REMOVED_AT.get(j, ())
        P = [q for q in parts if not any(k in q[0] for k in removed) and (not only or any(q[0].startswith(k) for k in only))]
        hit = _hits(_driver(T, pt, ax, cb), P)
        if not hit:
            rows.append((j, lab, kind, True, f"straight Ø{2 * DRIVER['r']:.0f} × {DRIVER['L']:.0f}", []))
            continue
        how = None
        for tilt in DRIVER["tilts"]:
            for k in range(DRIVER["az"]):
                if not _hits(_driver(T, pt, ax, cb, tilt, 360.0 * k / DRIVER["az"]), P):
                    how = f"ball-end {tilt:.0f}° (az {360 * k // DRIVER['az']}°)"
                    break
            if how:
                break
        rows.append((j, lab, kind, False, (how + " only (not R14 (c))") if how else "blocked", sorted(set(hit))))
    return rows


# W22a (W21a queue): the bone ↔ yaw flange tie's 6 M3 nuts (roll.BONE_TIE) sit under the C45 ring round the neck socket,
# with the upper bone's housing 33 mm below them: no straight Ø12 along the stud axis (−Z) fits, by design. They are
# tightened from the side with a 5.5 mm open-end spanner (DIN 894 class: head 13 wide, 2.3 thick at the nut, handle 8 wide)
# in the free annulus between the ring and the housing top. The probe: the jaw along the nut's 5.5 mm flats (tips 1.6 mm wide,
# as long as the flats: a DIN 894 jaw does not reach past the nut's corners, which stand 0.3 mm off the neck sleeve), the head
# behind it and a 100 mm handle, at the nut's height, in the service pose with covers off; a nut passes when for some handle
# direction (radial, or ± 45° from it) the spanner is clear over ± 15° of swing about it (a 15°-offset open-end spanner,
# flipped each stroke, turns a hex nut 30° a stroke).
SPANNER = dict(s=5.5, head_w=13.0, head_L=8.0, tip_w=1.6, t=2.3, handle_w=8.0, handle_L=100.0, swing=15.0, bases=(0.0, 45.0, -45.0))


def _spanner(T, c, theta):
    """The spanner probe in the robot frame: nut centre c (arm frame, mm), handle direction theta (rad, in the arm's x–y plane)."""
    import math as _m
    from build123d import Align, Box, Pos, Rot
    k = SPANNER
    a = k["s"] / 2
    MINX = (Align.MIN, Align.CENTER, Align.CENTER)
    sp = Pos(a, 0, 0) * Box(k["head_L"], k["head_w"], k["t"], align=MINX)                                    # head behind the flats
    fl = k["s"] / 3 ** 0.5                                                                              # flat length (3.2 mm)
    for sy in (-1, 1):                                                                                   # jaw tips along the flats
        sp += Pos(-fl / 2, sy * (a + k["tip_w"] / 2), 0) * Box(a + fl / 2, k["tip_w"], k["t"], align=MINX)
    sp += Pos(a + k["head_L"], 0, 0) * Box(k["handle_L"], k["handle_w"], k["t"], align=MINX)
    return T * Pos(*c) * Rot(0, 0, _m.degrees(theta)) * sp


def bone_tie_spanner(parts=None, fr=None):
    """[(nut label, ok, how, blockers)] for the 6 bone-tie nuts (SPANNER above)."""
    import math as _m
    from .parts import roll
    parts = parts if parts is not None else _robot()
    fr = fr or _frames()
    P = [q for q in parts if not any(k in q[0] for k in REMOVED_ALWAYS)]
    t, lv = roll.BONE_TIE, roll.bone_tie_levels()
    z = (lv["nut"] + lv["nut_bot"]) / 2
    rows = []
    for a in roll._bone_tie_angles():
        c = (t["r"] * _m.cos(a), t["r"] * _m.sin(a), z)
        how, hit0 = None, None
        for b in SPANNER["bases"]:
            hits = set()
            for sw in (-SPANNER["swing"], 0.0, SPANNER["swing"]):
                hits |= set(_hits(_spanner(fr["arm"], c, a + _m.radians(b + sw)), P))
            if not hits:
                how = f"5.5 mm open-end spanner from the side, handle {'radial' if b == 0 else f'{b:+.0f}° off radial'}, ± {SPANNER['swing']:.0f}° swing"
                break
            hit0 = hit0 or sorted(hits)
        rows.append((f"bone-tie nut M3 {_m.degrees(a):.0f}°", how is not None, how or "blocked", [] if how else hit0))
    return rows


# ---------------------------------------------------------------------------------------------------------------------
# W24b: the base fasteners (rnd/parts/base.py fasteners(): every base joint, positions and axes from the CAD). Exposed in
# the build guide's fasteners.json format (base_fasteners()) and probed for tool access on the whole robot with covers, both
# arms in the service pose (base_tool_access()): the same Ø12 × 50 straight probe as R14 (c); screws driven from below are
# probed with the base lifted (the floor is not a part); bench steps ("only:") on their sub-assembly alone; the wheel
# bolts may be brought round by turning the wheel; the electronics tray screws with the upper core and the deck off.
BASE_FX_KEYS = ("side", "joint", "label", "kind", "d", "L", "head", "axis", "src", "key", "name", "size")


def base_fasteners():
    """The base's fasteners, inserts and nuts as web_export_cad.fasteners() entries (world mm, axis toward the driver)."""
    from .parts import base
    out = []
    for e in base.fasteners():
        r = {k: e[k] for k in BASE_FX_KEYS if k in e}
        r["side"] = ""
        r["src"] = f"{e['src']}: {e['size']}; {e['retain']}"
        out.append(r)
    return out


def _base_robot():
    from .parts import robot
    pose = SERVICE_POSE
    poses = {s: dict(pitch=pose["pitch"], elbow=pose["elbow"], wrist=pose["wrist"]) for s in ("l", "r")}
    return [(n, p, p.bounding_box()) for n, p, _ in robot.build(pose["lift"], poses, covers=True)
            if not n.startswith(("screw_cap_", "top_cover_"))]     # W31b: the deck-top cover / caps come off by hand before any base screw


def base_tool_access(parts=None):
    """[(group, joint, label, ok, how, blockers)] for every base screw (inserts and nuts are set on the bench: not probed).
    Order of attempts: as assembled (covers on, both arms in the service pose); if only upper-core parts block it, again with
    the upper core lifted off the base (R3: cam lever + blind-mate plug, the base's normal service state). "@construction" =
    a bench step whose sub-parts are one solid in the CAD (the caster unit): open by construction, not probed."""
    from build123d import Pos as _P
    from .parts import base
    parts = parts if parts is not None else _base_robot()
    is_base = lambda n: n.startswith(BASE_BELOW_DECK + base.DECK_OFF)
    I = _P(0, 0, 0)
    rows = []
    fx = [e for e in base.fasteners() if e["kind"] not in ("insert", "nut")]
    wheel_heads = {}
    for e in fx:
        if e["turn"]:
            wheel_heads.setdefault(e["label"].split(" ")[0], []).append(e)
    for e in fx:
        rem = e["removed"]
        only = [k[5:] for k in rem if k.startswith("only:")]
        keep = [k for k in rem if not k.startswith(("only:", "@"))]
        if "@construction" in rem:
            rows.append((e["group"], e["joint"], e["label"], True, "bench, before the foot goes on: the plate's underside is open (unit drawn as one solid, not probed)", []))
            continue
        P = [q for q in parts if not q[0].startswith(tuple(keep) or ("\0",)) and not any(k in q[0] for k in REMOVED_ALWAYS)
             and (not only or q[0].startswith(tuple(only)))]
        if "@deck_off" in rem:
            P = [q for q in P if is_base(q[0]) and not q[0].startswith(base.DECK_OFF)]
        probe = lambda o, P: _hits(_driver(I, o["head"], o["axis"], o["cb"]), P)
        hit = probe(e, P)
        how = f"straight Ø{2 * DRIVER['r']:.0f} × {DRIVER['L']:.0f}"
        note = (" (bench: " + ", ".join(only) + ")") if only else (" (upper core and deck off)" if "@deck_off" in rem else
                                                                    (" (" + ", ".join(keep) + " off)" if keep else ""))
        if hit and e["turn"]:                                    # the wheel turns: any of its bolt positions will do
            for o in wheel_heads[e["label"].split(" ")[0]]:
                if not probe(o, P):
                    hit, note = [], f" after turning the wheel to the {o['label'].split()[-1]} position"
                    break
        if hit and not only and all(not is_base(h) for h in hit):   # upper-core parts in the way: the core lifts off for base service
            P2 = [q for q in P if is_base(q[0])]
            if not probe(e, P2):
                hit, note = [], note + " (upper core lifted off)"
        rows.append((e["group"], e["joint"], e["label"], not hit, how + note if not hit else "blocked", sorted(set(hit))))
    return rows


BASE_BELOW_DECK = ("w0_", "w90_", "w180_", "w270_", "skirt", "battery", "bumper_light", "base_electronics", "caster", "ballast", "power_",
                   "logic_board", "belly_", "liner_")   # W36c: "power_" = the board stack (power_board*) + the chassis power parts      # the base's parts under the deck (the deck-off probe keeps only these)


BASE_GUIDE_CHANGES = [
    "Exporter (rnd/video/web_export_cad.py fasteners()): append `rnd.assembly_seq.base_fasteners()` (already in its output format, world coordinates, "
    "`side` \"\", names `fx_base_<group>_NNN`), and add the step patterns below so `web_assembly.resolve` places them.",
    "Step 1 (pods, belly, battery): the belly now goes in FIRST as the build plate (1.1: `belly_*` from below, incl. the new `belly_4` battery tray); then the "
    "pods are set on it (W31b: its two bearing plates straddle 2 printed locating ribs on the belly, one under each pair of legs) and screwed from below (`fx_base_pod_belly_*`, `fx_base_pod_deck_*` inserts are pre-set: show `insert` entries in the pod sub-step); "
    "the hubs (`w*_hub`) move to step 2 with the motors (they are bolted to the GIM output on the bench: `fx_base_hub_motor_*`), and the shafts go into the "
    "pod bearings from outboard (radial, as now); W25d: 2 × M3 per pod from below (was 4). Electronics tray on 4 printed belly posts, 2 × M3 × 8 from "
    "the tray top (`fx_base_electronics_*`; no standoffs); power board (`fx_base_power_board_*`, 2 × M3 from below, was 4).",
    "Step 1.4 battery: lowered into the tray from above as now (initial build); add a caption/note for the service path: base tipped on its side, 2 × M3 "
    "countersunk (`fx_base_battery_*`, W25d: was 4), tray + pack out downward. Replace the note that the battery cannot come out with this procedure.",
    "Step 2 (motors, casters): 2.1 bench: motor into its can (`fx_base_motor_can_*`, 3 × DIN 7984 M3 × 8, drawn now), hub onto the output "
    "(`fx_base_hub_motor_*`, W25d: 2 × M3 × 12 through the boss counterbores, was 4; web_steps_build's \"Hub adapter: 4 screws\" → 2); 2.2: cartridge "
    "(can + motor + hub + hanger) lowered in, the hub meets the shaft (W38a, the real path: down 22 mm inboard of the seat to 24 mm above it, "
    "out 22 mm, down 24 mm: the hub boss (r 148) passes inboard of the pod bridge's inner edge (r 128) while above its underside (z 137), and the "
    "can's underside (z 56.9 at 24 mm up) clears the power board strip's studs (z 53.6); the hub / shaft joint is a face joint, 0 mm engagement, "
    "so the bridge sets the slide, not the 32 mm the animation used; service is the same path reversed with the deck off, for w270 the J20 / J21 lugs off first); then the 2 shaft ties from the wheel side (`fx_base_tie_*`, M4 × 55, along the "
    "axis, inward; was 4). Caster units: bench foot (2 × M4 × 12, was 4) + rods (`fx_base_caster_foot_*`, `fx_base_caster_rod_*`), solenoid on the "
    "guide (`fx_base_solenoid_*`; W31b: the solenoid sits inside the guide block's cavity, its 2 × M3 through the inboard pad from outside, as now); guides now stand on the belly.",
    "Step 3 (liners, wheels, skirt, deck): liners slid in as now, no screws (W25d: captured by the pod bosses, skirt, belly and deck; the old "
    "`fx_base_liner_*` are gone); wheels (`fx_base_wheel_*`, 3 × M5 × 55, was 6); skirt quarters lowered as now, their bottom-tab pegs drop into the "
    "belly holes (no screws: `fx_base_skirt_bot_*` gone); W30a: the CHASSIS PLATE (`deck_plate`, 3 mm aluminium) is laid on the pod "
    "bridges (W31b default `PIP_DECK_PLATE=full`: w0, w90, w270; `w30a`: w90, w270) and the hanger flanges, its holes over theirs; the DECK is a bench sub-assembly: the 4 quarters joined upside down (`fx_base_seam_*`, "
    "M4 × 20 + nuts, horizontal), then lowered as one piece over the plate (its underside pocket locates it); then from the deck top: pods (`fx_base_pod_deck_*`, 3 per pod: w0's outer one before the "
    "lidar), hangers (`fx_base_hanger_*`, except w180's two, which are coupling bolts in step 5.1), caster guides (`fx_base_caster_deck_*` + square "
    "nuts), cradles (`fx_base_cradle_*`); then the rim, and its 16 × M3 × 20 (`fx_base_rim_*`) clamp rim + deck + skirt top tabs (the "
    "`fx_base_skirt_top_*` are gone).",
    "Step 4: ballast caption: the D26 ballast is one saw-cut steel bar per side, not a bolted stack (\"Bolt up the two removable steel ballast stacks\" is "
    "stale): it drops into the cradle, no fastener; lid snaps. Lidar on its adapter (`fx_base_lidar_*`, 3 × M3 button); bumper ring clips "
    "(`fx_base_clip_*`, 8 × M3 button, radial).",
    "Step 5.1 coupling: from the coupling top, straight down: W30a: 4 × M5 × 50 into the chassis plate's tapped holes (`fx_base_coupling_*`, were "
    "M5 × 60 into inserts: the 4 coupling `insert` entries are gone) + the two M5 × 60 `fx_base_hanger_*` at w180. In web_steps_v4.py step 3: "
    "drop `fx_base_coupling_ins_*` from the parts and the two deck moves, and \"{n:base_coupling_ins} × M5 (coupling)\" from the bench sub-step's "
    "inserts line (W30a). The same file still names W24b fasteners W25d removed (the guide checker stops on them before any sweep): "
    "`base_electronics_standoff` (step 1.5 caption, fasteners line, move), `base_liner` / `base_liner_ins`, `base_skirt_bot`, `base_skirt_top` "
    "(step 3), and step 1 never moves `fx_base_electronics_ins_*`.",
    "W30a captions: step 3 \"Lay the four ribbed deck quarters on top …\" → \"Lay the aluminium chassis plate on the pods, then lower the joined deck over it "
    "and fit the rim …\"; `deck_plate` already matches the step-3 `deck*` patterns (it moves with the deck in the animation; colour it as metal).",
    "Findings to drop from web_steps.json: belly × pod plates (fixed: the pods stand on the belly), liner × belly (0.5 mm clear now), and the battery "
    "note (service path through belly_4).",
    "W31b (owner: hide the deck-top screws; D35: the snap-on cover is the default): last sub-step of step 4, after the lidar and the "
    "clips: the 5 cosmetic cover pieces `top_cover_deck_q0`, `q1`, `q1a`, `q2`, `q3` (base.deck_cover_quarter, PIP_DECK_COVER=shell) are lowered straight "
    "down inside the rim, each between the coupling and the rim, and pressed until their 3 lip bumps click into the rim's groove (no tool, "
    "no screw); caption \"Snap the top-cover pieces in place inside the rim\". Service: lift each one at its inner edge by the coupling. "
    "The name contains `deck` but does not start with it, so the step-3 `deck*` pattern does not take it; it needs its own pattern / move "
    "(appear above, move −z 60): guide v5's web_steps has no pattern for it (the checker stops on \"parts in no step\"): add "
    "`top_cover_deck_*` to step 4 (Ballast, lidar and light ring) and a move from +z in its last sub-step. "
    "(`PIP_DECK_COVER=caps`: 37 `screw_cap_*` pushed onto the heads at the same point instead.)",
    "W31b harness (guide v5 finger probes, rnd/parts/harness_cad.py base routes): B-BMS runs over the pack to its +y side and rises straight into a "
    "drop moved θ −40° → 70° (z 133); B-W180's drop moves θ 205° → 200° and is met from below, heading up and +y (rnd/harness.py's mate texts still say "
    "−40° and 205°: for its owner); the B-PLUG housing (base half) sits 4 mm higher (z 144 … 164); B-LDR's SM4 4 mm lower (z 134); B-LIFT's "
    "XT30 meets the drop's 11 mm over the deck top heading +y (the deck cover is open over its run, plug and finger room).",
    "W25d caption text: step 2b \"Slide a liner into each wheel well\" (no screw); \"Fit the four skirt quarters around the sides\" → \"… their bottom pegs "
    "drop into the belly\"; \"Lay the four ribbed deck quarters on top and fit the rim around them\" → \"… the rim's 16 screws also hold the skirt\".",
]

# W24b → W25d per-joint counts (owner D33, 2026-11-29: as few fasteners as possible): (screws, inserts / nuts) in W24b
W24B_COUNTS = dict(pod_deck=(16, 16), pod_belly=(16, 16), liner=(8, 8), motor_can=(12, 0), hub_motor=(16, 0), tie=(16, 16), wheel=(24, 24),
                   hanger=(8, 8), coupling=(4, 4), caster_deck=(16, 16), caster_foot=(16, 16), caster_rod=(8, 0), solenoid=(8, 0), cradle=(4, 4),
                   rim=(24, 24), skirt_bot=(8, 8), lidar=(3, 3), clip=(8, 8), seam=(6, 6), battery=(4, 4), electronics=(8, 0), power_board=(4, 0),
                   logic_board=(0, 0), k1=(0, 0), power_bracket=(0, 0), clamp=(0, 0), bracket_bench=(0, 0), clamp_bench=(0, 0))   # W36c (W38a: the bench screws in their own groups): new joints (the W31a board pair, the chassis power parts)
PRINTED_ROWS = dict(skirt_peg=("skirt bottom tab → belly pan", "— (pegs drop in with the skirt)"),
                    coupling_wall=("mast coupling socket, front wall (W24c plug pocket)", "—"),
                    caster_ring=("caster guide → belly (locating ring)", "— (the guide drops into it)"),
                    pod_rib=("wheel pod feet → belly (locating ribs, W31b)", "— (the plates straddle them)"))
W24B_NOTE = dict(power_board="placeholder's Al plate; W36c: + 4 M3 M-F spacers", rim="rim 16 + skirt top tabs 8", electronics="+ 4 brass standoffs", skirt_bot="bottom tabs on Ø5 printed pegs",
                 liner="captured by the pod bosses, skirt, belly, deck")


def write_base_report(ba=None):
    """docs/rnd/base_fasteners.md + .json: the W24b fastener table (joint, fastener, load and margin, tool access), BOM, mass."""
    from .parts import base
    ba = ba if ba is not None else base_tool_access()
    fx = base.fasteners()
    loads = base.fastener_loads()
    bom = base.fastener_bom()
    screws = [e for e in fx if e["kind"] not in ("insert", "nut")]
    import re
    from collections import Counter
    acc = {}
    for g, j, lab, ok, how, b in ba:
        a = acc.setdefault(g, dict(ok=0, n=0, how=Counter(), bad=[]))
        a["n"] += 1
        a["ok"] += ok
        h = re.sub(r"(w|caster)\d+_", r"\1*_", how)
        h = re.sub(r"(the )[^ ]+ (position)", r"\1next bolt \2", h)
        a["how"][h.replace("straight Ø12 × 50", "straight").replace("bench: w*_can, w*_motor, w*_hub", "bench: cartridge")] += 1
        if not ok:
            a["bad"].append(f"{lab} ({', '.join(b[:3])})")
    first, sizes = {}, {}
    for e in screws:
        first.setdefault(e["group"], e)
        sizes.setdefault(e["group"], Counter())[e["size"].split(" (")[0]] += 1
    nfx = {g: " + ".join(f"{n} × {s}" for s, n in sizes[g].items()) for g in first}
    from collections import Counter as _C
    n_s = _C(e["group"] for e in screws)
    n_i = _C(e["group"] for e in fx if e["kind"] in ("insert", "nut"))
    L = ["# Base fasteners, W24b + W25d + W30a + W31b (generated by `python -m rnd.assembly_seq`; data in rnd/parts/base.py)", "",
         "**W25d (owner D33, 2026-11-29: \"the fewer things I have to screw in, the easier it will be to assemble\"; base ≤ 10 kg):** "
         f"{sum(v[0] for v in W24B_COUNTS.values())} → **{len(screws)} screws**, {sum(v[1] for v in W24B_COUNTS.values())} → "
         f"**{len(fx) - len(screws)} inserts / nuts** (and the 4 brass standoffs gone), every margin at its target (≥ 2 printed / insert, ≥ 1.5 steel; "
         "table below). How: fewer screws where the hand calc had room (wheel 6 → 3, shaft ties 4 → 2, hub 4 → 2, pod → deck 4 → 3, pod → belly 4 → 2, "
         "caster foot 4 → 2, power board / battery tray 4 → 2); parts that clamp each other (the 16 rim screws now pass the deck into the skirt's top tabs: "
         "the 8 skirt-top screws go); printed locating features where the load is low (skirt bottom tabs on pegs, the liners captured, the electronics "
         "tray on printed posts). The joined-deck FEA ([fea_deck.md](fea_deck.md)) checked the deck splices under the mast, bump and snag cases.", "",
         f"**W30a (the deck's load path, fea_deck.md):** W25d's FEA found the 6 mm PETG deck, not the bolts, failing the mast case. The A11 chassis "
         f"plate the BOM already carried ($40, 3 mm 6061, laser-cut; not in the CAD since W24b) is now drawn: {base.chassis_mass(base.CHASSIS_W30A):.2f} kg "
         f"(base.chassis_plate), in a 3 mm pocket on the deck's underside, clamped by bolts that were already there ({_plate_bolts(base, base.CHASSIS_W30A)}); "
         "**no fastener added**: the coupling's 4 bolts now thread into the plate (M5 × 60 into inserts in printed bosses → M5 × 50 into tapped M5, so 4 inserts "
         "and 4 bosses go). Every other stack keeps its height and screw length (the plate replaces 3 mm of the deck).", "",
         f"**W31b (`PIP_DECK_PLATE`, this build: `{base.DECK_PLATE}`):** with W30a's plate the deck passed every case but the 15 mm threshold bump under "
         "w0 (pods-as-posts FEA 14.7 MPa vs 12: the w0 quarter was not on the plate). `full` (default) adds a w0 arm, a frame from the band through the w0 "
         f"hanger's 2 bolts to the w0 pod's 2 inner bolts: plate {base.chassis_mass(base.CHASSIS_FULL):.3f} kg (W30a {base.chassis_mass(base.CHASSIS_W30A):.3f}), "
         f"clamped by {_plate_bolts(base, base.CHASSIS_FULL)}; **no fastener added**, no stack or screw length changes. `w30a` keeps W30a's plate. The pod "
         "feet → belly joint (W30a open item) is sized from the posts FEA's foot reaction: a printed locating rib between each pod's plate legs takes the "
         "radial force, the 2 × M3 keep the tangential one (rows below). Base trims kept (W31b_PROGRESS.md; D35 lifted the 10 kg ceiling to 12): liner wall 2.2 → 2.0, the "
         "caster-guide blocks hollow (the lock and solenoid pocket), the battery tray's walls 35 → 20. The deck-top screw heads are hidden by "
         "a snap-on cosmetic cover (4 segments inside the rim, `PIP_DECK_COVER=shell`, default; `caps`: a push-on cap per head): no screw, "
         "off by hand, it comes off before any deck-top screw (left out of the tool-access probe).", "",
         "| Joint | W24b screws / inserts+nuts | now (W25d; W30a) | Governing margin |", "|---|---|---|---|"]
    mrg = {}
    for r in loads:
        mrg[r["group"]] = min(mrg.get(r["group"], 1e9), r["margin"])
    for g, (s0, i0) in W24B_COUNTS.items():
        g2 = "skirt_peg" if g == "skirt_bot" else g
        jn = first[g]["joint"] if g in first else {"liner": "wheel-well liner → pod", "skirt_bot": "skirt bottom tab → belly pan"}.get(g, g)
        m = mrg.get(g2)
        L.append(f"| {jn} | {s0} / {i0}{(' (' + W24B_NOTE[g] + ')') if g in W24B_NOTE and g != 'liner' and g != 'skirt_bot' else ''} | {n_s.get(g, 0)} / {n_i.get(g, 0)}"
                 f"{(' (' + W24B_NOTE[g] + ')') if g in ('liner', 'skirt_bot') else ''} | {f"{m}×" if m is not None else "— (captured, no load on a fastener)"} |")
    L += [f"| **total** | **{sum(v[0] for v in W24B_COUNTS.values())} / {sum(v[1] for v in W24B_COUNTS.values())}** | **{len(screws)} / {len(fx) - len(screws)}** | |", "",
          "**W24c harness features, cut in the same pass** (docs/rnd/harness.md \"Harness as built\"; `python -m rnd.parts.harness_cad`: every base "
          "crossing now clear, 0 static fails): deck holes Ø12 (lift pigtail), Ø10 (base e-stop), Ø10 (lidar lead, W24c's Ø8 grazed; the lidar's rear "
          "ear moved 180° → 160° off that hole); a 15 × 4 tie tab with 2 slots on each torque hanger, r 56 … 73 at z 145 … 149 (the base ring at r 60, "
          "z 140); the plug pocket through the coupling's front wall (x −30 … −10, |y| ≤ 22: the upper plug half and the umbilical's exit; 14-pin pogo); "
          "the lidar lead notch; Ø5 light-ring lead hole through skirt0 and 3.5 mm into the ring; 4 belly windows 10 × 10 under the cliff ToFs (r 215 at "
          "±25°, 155°, 205°); and two W24b-vs-W24c clashes the merge left: the r 45 seam lugs stood in the ring trunk (that bolt pair is gone, D33) and "
          "the lidar lead passed through the w0 pod bridge (Ø10 hole + a 4 mm groove under the bridge, cut in all 4 pods).", "",
          "## W24b fastener design (as updated by W25d)", "",
         "RND_PLAN §4 item 10a / §1 rule 7a: the base had no fastener design (the build guide's base steps showed no screws). Every base joint now has "
         "a real fastener at a defined position and axis, in the CAD (holes, bosses, insert bores, nut pockets, counterbores) and in "
         "`rnd.assembly_seq.base_fasteners()` (the build guide's fasteners.json format). Structure, bottom up: the 3 mm belly pan is the build plate (pods "
         "stand on it, screwed from below); the deck is joined on the bench and goes on as one piece; everything below it hangs on screws driven from the "
         "deck top into inserts set from below, so each screw pulls its insert into its own shoulder; the wheel train is hub → GIM output (bench), shaft → hub "
         "(2 ties from the wheel side; W24b had 4), wheel → flange.", "",
         "**Load cases** (hand calcs, `base.fastener_loads()`): robot " + f"{base.LOADS['m_robot']} kg + the {base.LOADS['m_basket']} kg basket; worst wheel "
         f"{base.LOADS['wheel_share']:.3f} of the weight (COM 86 mm toward it, tip.md) × {base.LOADS['bump']:.0f} for the 15 mm threshold (planner speed: no free "
         f"fall off the edge below ≈ 0.86 m/s); GIM peak {base.LOADS['tau']} N·m at every wheel joint and its {base.LOADS['tau'] / base.LOADS['r_wheel']:.0f} N at the rim, "
         "taken both tangential (drive) and radial (a threshold edge at the D2b 45° heading); loose masses at 0.6 g braking (beyond the e-stop decelerations "
         f"in tip.md: the base tips first) and {base.LOADS['shock']:.0f} g vertical shock (ESTIMATE); caster snag at the {base.LOADS['snag']:.0f} N per-foot limit "
         f"(tip.md W17: ½ the rod yield; real peak {base.LOADS['snag_real']:.0f} N); the mast coupling with the basket at the load-box face plus a "
         f"{base.LOADS['a_mast']} m/s² stop. Capacities: heat-set insert pull-out in PETG M3 / M4 / M5 = 0.8 / 1.2 / 1.6 kN (ESTIMATE: maker test figures; a "
         "C-coupon pull test settles it), printed bearing 30 MPa / compression 45 MPa (ESTIMATE), ISO 898 8.8 proof. Target margin ≥ 2 on printed or insert "
         "capacities (they are estimates), ≥ 1.5 on steel.", "",
         f"**{len(screws)} screws** ({len(fx) - len(screws)} inserts and nuts), **{sum(r[1] for r in bom)} items, ≈ ${sum(r[3] for r in bom):.0f}**, "
         f"**{base.fastener_mass():.2f} kg**; tool access **{sum(r[3] for r in ba)}/{len(ba)}** (assembly_seq.md, W24b section).", "",
         "| Joint | Fastener | Retained by | Governing case | Load / capacity (N) | Margin | Tool access |", "|---|---|---|---|---|---|---|"]
    seen = set()
    for r in loads:
        g = r["group"]
        e = first.get(g)
        if e is None and g in PRINTED_ROWS:                     # W25d: printed features, no fastener
            L.append(f"| {PRINTED_ROWS[g][0]} | {r['fastener']} | printed | {r['case']} | {r['load']} / {r['cap']} ({r['basis']}) | "
                     f"{r['margin']}× {'✅' if r['margin'] >= 2.0 else '⚠️'} | {PRINTED_ROWS[g][1]} |")
            continue
        if e is None:
            continue
        a = acc.get(g, dict(ok=0, n=0, how=set(), bad=[]))
        access = f"{a['ok']}/{a['n']} {'✅' if a['ok'] == a['n'] else '❌'}: " + "; ".join(f"{n} {h}" for h, n in a["how"].most_common()) + (("; blocked: " + "; ".join(a["bad"][:2])) if a["bad"] else "")
        joint = e["joint"] if g not in seen else "″"
        fast = nfx[g] if g not in seen else r["fastener"]
        L.append(f"| {joint} | {fast} | {e['retain']} | {r['case']} | {r['load']} / {r['cap']} ({r['basis']}) | "
                 f"{r['margin']}× {'✅' if r['margin'] >= (1.5 if 'steel' in r['basis'] else 2.0) else '⚠️'} | {access if g not in seen else '″'} |")
        seen.add(g)
    L += ["", "Not fasteners: the 61808 pairs are pressed into the pod seats; the torque pins pressed into the can floors (Loctite 638); the PTFE glides "
          "self-adhesive; the ballast (D26: one saw-cut bar per side) drops into its cradle under a snap lid; the mast is clamped by the coupling's cam "
          "lever; the battery pack sits in the tray under one hook-and-loop strap. W25d: the wheel-well liners are captured (pod bosses inboard, the "
          "skirt outboard, belly and deck below / above, the shaft hole tangentially, ≤ 3 mm play); the skirt's bottom tabs locate on Ø5 printed pegs in "
          "the belly; the electronics tray sits on 4 printed belly posts (2 with inserts).", "",
          "## BOM (owner cost rule: the base had no fastener line; ESTIMATE prices, bulk kits)", "",
          "Need: RND_PLAN §4 item 10a (base fasteners) / rule 7a, every row above. $0 alternatives tried first: snap fits and press fits where the load "
          "allows (above), the D26 ballast with no bolts, the deck splice by parts already there (coupling, caster guides). Nothing here waits on a bench "
          "test except the insert pull-out figures (C-coupon).", "",
          "| Item | Qty | $ each | $ | g | Used by |", "|---|---|---|---|---|---|"]
    L += [f"| {it} | {q} | {p:.2f} | {t:.2f} | {gm:.0f} | {u} |" for it, q, p, t, gm, u in bom]
    L += [f"| **total** | **{sum(r[1] for r in bom)}** | | **{sum(r[3] for r in bom):.2f}** | **{sum(r[4] for r in bom):.0f}** | |", "",
          f"Mass: {base.fastener_mass():.2f} kg of fasteners (W24b 0.84; W25d −{0.836 - base.fastener_mass():.2f} kg) against the 0.12 kg \"screws, inserts, cam, connector\" line base.masses() carried "
          f"(now 0.05 for the cam and connector). W24b: with the redrawn printed parts (base.masses() 2.51 → 3.39 kg in all: pods, shafts, deck lugs and bosses up, hubs down) and the 3 mm belly + battery tray (base covers 0.71 → 0.92 kg) the base gained ≈ 1.1 kg. W25d: base.masses() {sum(base.masses().values()):.2f} kg (params Base.struct_mass is the lead's to update; see W25d_PROGRESS.md for the sliced mass audit).", "",
          "## Base findings (build guide check, docs/video/assembly_check.md)", "",
          "- **Belly pan × wheel-pod plates (≈ 1 mm lip):** fixed by structure, not by a clearance cut: the plates stop on the pan's top face and are screwed "
          "to it from below, so the pan never has to pass them. The pan is split on the wheel axes, so each pod splices two quarters.",
          "- **Wheel liner × belly (0.26 mm over a 0.8 mm modelled overlap):** the liners start 0.5 mm above the pan and hang on 2 × M3 from the pod's "
          "outer plate (bosses on the plate), so there is no contact to read.",
          "- **Battery can't slide out the back** (the 180° motor can is in the way along its whole height; the hangers overhang the bay by ≈ 2 mm): "
          "a new service path, $0: the belly's centre is the battery tray (belly_4), which drops out downward on 4 × M3 countersunk. Procedure: lift the "
          "upper core off (cam lever, plug), lift the ballast blocks out, tip the base (≈ 8 kg) on its side on a mat, undo 4 screws (2.5 mm key), lower "
          "the tray with the pack, unplug the XT90. No wheel module, hanger or deck comes off.",
          "- Found on the way and fixed: the caster top plate was drawn across its rods (56 × 20, rods off the plate) → 36 × 48; the ballast cradle floor "
          "stood 1 mm off its wall (two solids) → joined; the rim cannot print as the 4 arcs its note said (310 mm chords) → 8 arcs.", "",
          "## Build guide changes needed (rnd/video is not this track's: for the guide's owner)", ""]
    L += [f"{k + 1}. {t}" for k, t in enumerate(BASE_GUIDE_CHANGES)]
    L += ["", "## Open (ESTIMATE until measured)", "",
          "- GIM6010-8 output pattern (PCD 34, 8 holes, 4 used) and rear pattern (PCD 57): read them with cartridge_m.coupon_motor() when the motor arrives.",
          "- DuraOmni hub web width (the M5 × 55 length) and hole size (#10 clearance taken as Ø5.5).",
          "- Heat-set insert pull-out in PETG / PETG-CF (sets the pod, wheel, tie and caster-foot margins, 2.1× each on the estimate since W25d: the "
          "C-coupon pull test is now the one bench number the reduced counts lean on; if it comes in under the estimate, the wheel goes back to 6 bolts "
          "and the ties to 4, nothing else changes).",
          "- **The deck as a plate (W25d → W30a, fea_deck.md):** W25d found the 6 mm PETG deck failing the mast case (29 MPa vs 12, 8.6 mm sag); W30a's "
          "A11 chassis plate carries the coupling's moment to the pods (case table in fea_deck.md). ESTIMATE until measured: the M5 thread in "
          "3 mm 6061 (3.1 kN taken, half the full-engagement figure: a tapped coupon on the C-coupon pull rig settles it) and the plate's grip under "
          "the pod bolts (bonded in the FEA). W31b: the threshold bump under w0 passes with the default plate's w0 arm (fea_deck_posts.md); with `PIP_DECK_PLATE=w30a` it stays at 0.8× and wants the threshold bench test.",
          "- JF-1264B solenoid mounting thread (2 × M3 taken).",
          "- Lidar adapter: the lidar's own bottom pattern (M2.5 ×4 typical) is not drawn."]
    (DOCS / "base_fasteners.md").write_text("\n".join(L) + "\n")
    (DOCS / "base_fasteners.json").write_text(json.dumps({
        "screws": len(screws), "items": sum(r[1] for r in bom), "cost": round(sum(r[3] for r in bom), 2), "mass_kg": round(base.fastener_mass(), 3),
        "tool_ok": sum(r[3] for r in ba), "tool_n": len(ba), "min_margin": min(r["margin"] for r in loads),
        "rows": [{k: r[k] for k in ("group", "n", "fastener", "load", "cap", "margin")} for r in loads]}, indent=1))


def _plate_bolts(base, spec=None):
    """W30a: which deck-top screws clamp the chassis plate (from its outline), as text."""
    from collections import Counter
    from build123d import Vector
    o = base.chassis_outline(spec)
    n = Counter(g.split(" (")[0] for x, y, d, g in base.chassis_holes(spec) if o.is_inside(Vector(x, y, 0)))
    return ", ".join(f"{k} {v}" for k, v in sorted(n.items()))


def _shift(T, d, x=0.0, y=0.0):
    """Location that moves stage-frame parts d along stage +Z (and x, y sideways), expressed in the robot frame."""
    from build123d import Pos
    return T * Pos(x, y, d) * T.inverse()


def stage_belts(fr=None):
    """The closed belt loops in each stage frame, mapped to the robot (the module CAD draws only the elbow's): joint → solid."""
    from build123d import Pos
    from .parts import arm, roll, shoulder
    from .parts import belt_stage as bs
    from . import belts as _b
    fr = fr or _frames()
    T = {j: t for j, t, _, _ in ear_sites(fr)}
    z0 = bs.V3["belt_c"] - 7.5
    g = shoulder.idler()
    out = {"pitch": T["pitch"] * bs.belt_band(g["circles"], z0),
           "elbow": T["elbow"] * Pos(0, 0, z0) * bs.belt_loop(_b.pd(20), _b.pd(arm.E_TEETH), arm.BELT_C, exact=True),
           "yaw": T["yaw"] * Pos(0, 0, z0) * bs.belt_loop(_b.pd(20), _b.pd(40), roll.YAW_C, exact=True)}
    return out


def cartridge_swap(parts=None, fr=None, step=2.5):
    """R14 (d): (joint, ok, how, blockers) per cartridge: out with the belt on and the shaft in place. The moving set is the
    sleeve, rear cap, motor and the motor-side Oldham adapter; the Oldham disc stays on the shaft-side hub."""
    import math as _m
    from build123d import Pos, Rot
    from .parts import arm, cartridge_m as cm, hand
    parts = parts if parts is not None else _robot()
    fr = fr or _frames()
    jobs = [(j, {"pitch": "l_sh_", "elbow": "l_arm_e_", "yaw": "l_roll_yaw_", "lift": "lift_", "roll (belt)": "l_roll_roll_"}[j], T, m, site)
            for j, T, m, site in ear_sites(fr)]
    drv = drives()
    from .parts import belt_stage as bs
    wr = fr["forearm"] * Pos(0, 0, -arm.FORE_L) * Pos(0, hand.WRIST_HUB_Y + hand.KX56.gap + hand.cartridge_d_stack(), 0) * Rot(90, 0, 0)
    rows = []
    belts_ = stage_belts(fr)
    belt_note = {}
    for j, pre, T, m, site in jobs + [("wrist (hand off)", "l_arm_wrist_", wr, None, None)]:
        gone = REMOVED_ALWAYS + REMOVED_AT.get(j, ())
        loop = []
        if j.startswith("wrist"):                       # can local +Z → −Y: it comes out toward the hand side
            names = [pre + k for k in ("can", "motor", "adapter")]
            stay = [q for q in parts if q[0] not in names and not q[0].startswith("l_arm_hand_")]
            length, dis, exit_a, wall_exit = hand.cartridge_d_stack() + 10.0, 3.0, None, None
        elif drv.get(j) == "direct":                     # D26: stub, pinion and 6001 come out with it; Astra #3 m13: the
            # closed belt stays and is IN the check (the pinion slides through it only along the axis, belts.BELT_LOOPS)
            names = [pre + k for k in ("can", "can_cap", "motor", "kx_hub_v2", "shaft_12", "al_pulley", "brg_B_6001")]
            stay = [q for q in parts if q[0] not in names and not (q[0].startswith(pre) and "belt" in q[0])]
            length = cm.stack_height_bolted(m) - bs.V4["end"] + 1.5
            exit_a = None
            wall_exit = cm.WALL_EXIT.get(site)
            dis = cm.DIRECT_LIFT if wall_exit is not None else -bs.V4["end"] + 0.5
            if j in BELT_LOOPS:
                need = bs.V3["belt_c"] + 7.5 - bs.V4["end"] + 0.5           # stub's lowest point above the loop's top edge
                if wall_exit is not None and dis < need:                    # cannot leave the loop: the swap takes the loop off
                    gone = gone + SWAP_BELT_OFF.get(j, ())
                    belt_note[j] = (f"the stub needs {need:.1f} mm along its axis to leave the belt loop and has {dis:.1f}: "
                                    f"sequence with {', '.join(x.strip('_').replace('l_', '') for x in SWAP_BELT_OFF.get(j, ()))} + the belt off first")
                else:
                    bl = belts_[j]
                    loop = [(pre + "belt (stays)", bl, bl.bounding_box())]
                    belt_note[j] = f"belt loop on, stub leaves it after {need:.1f} mm along its axis"
        else:
            names = [pre + k for k in ("can", "can_cap", "motor", "kx_hub_v2")]
            stay = [q for q in parts if q[0] not in names]
            length, dis = cm.stack_height_bolted(m) + 1.5, cm.EXIT_LIFT
            exit_a = cm.EXIT_SITES.get(site)
            wall_exit = None
        stay = [q for q in stay if not any(k in q[0] for k in gone)]
        mov = [p for n, p, _ in parts if n in names]
        if not mov:
            rows.append((j, False, "cartridge parts not found", names))
            continue
        body = mov[0]
        for p in mov[1:]:
            body = body + p
        nonpin = [p for n, p, _ in parts if n in names and not n.endswith("al_pulley")]
        body_np = nonpin[0]
        for p in nonpin[1:]:
            body_np = body_np + p
        free, block, d = 0.0, [], 0.5
        while d <= length + 5.0:
            hit = _hits(_shift(T, d) * body, stay) + _hits(_shift(T, d) * body_np, loop)
            if hit:
                block = hit
                break
            free, d = d, d + step
        note = f" [{belt_note[j]}]" if j in belt_note else ""
        if free >= length:
            rows.append((j, True, f"straight out {length:.0f} mm along its axis{note}", []))
            continue
        if free < dis:
            rows.append((j, False, f"stuck after {free:.1f} mm (needs {dis:.1f} to disengage)", sorted(set(block))))
            continue
        dirs = ([(-_m.cos(_m.radians(exit_a)), -_m.sin(_m.radians(exit_a)), f"its side exit (slot at {exit_a:.0f}°)")] if exit_a is not None else [])
        if wall_exit is not None:                       # D26: the pulley and stub leave through wall A's U-slot
            dirs = [(_m.cos(_m.radians(wall_exit)), _m.sin(_m.radians(wall_exit)), f"wall A's exit slot ({wall_exit:.0f}°)")]
        dirs += [(1, 0, "stage +X"), (-1, 0, "stage −X"), (0, 1, "stage +Y"), (0, -1, "stage −Y")]
        how, side_block = None, []
        for dx, dy, lab in dirs:
            hit = []
            for s in range(10, 151, 10):
                hit = _hits(_shift(T, dis, dx * s, dy * s) * body, stay + loop)
                if hit:
                    break
            if not hit:
                how = f"{dis:.1f} mm along its axis, then 150 mm sideways through {lab}{note}"
                break
            side_block += hit
        rows.append((j, how is not None, how or f"blocked after {free:.1f} mm along its axis, no sideways exit{note}",
                     [] if how else sorted(set(block + side_block))))
    return rows

def run():
    rows = []
    for name, part, journals, ins in cases():
        res = [slide_on(part, j0, j1, d) for j0, j1, d in journals]
        ok_b = all(r[0] for r in res)
        rows.append(dict(name=name, bearings=[(round(j0, 1), round(j1, 1), d, ok, side) for (j0, j1, d), (ok, side) in zip(journals, res)],
                         ok_bearings=ok_b, insertion=ins, ok=ok_b and ins is None))
    return rows


def main():
    rows = run()
    n_ok = sum(r["ok"] for r in rows)
    L = ["# Assembly-sequence check (generated by `python -m rnd.assembly_seq`)", "", __doc__.split("\n\n", 1)[1].strip(), "",
         f"**{n_ok}/{len(rows)} drive shafts can be assembled as drawn.**", "",
         "| Shaft | Bearings and pulleys that can slide on (Ø = bore) | Insertion | Verdict |", "|---|---|---|---|"]
    for r in rows:
        bl = "; ".join(f"z {j0}…{j1} (Ø{d:.1f}): {'✅' if ok else '❌'} {side}" for j0, j1, d, ok, side in r["bearings"])
        L.append(f"| {r['name']} | {bl} | {r['insertion'] or '✅'} | {'✅' if r['ok'] else '❌'} |")
    parts = _robot()
    tc = tool_access(parts)
    bt = bone_tie_spanner(parts)
    sw = cartridge_swap(parts)
    pose = ", ".join(f"{k} {v:g}" for k, v in SERVICE_POSE.items())
    joints = list(dict.fromkeys(r[0] for r in tc))
    L += ["", "## R14 (c) tool access", "",
          f"Whole robot (rnd/parts/robot.py), left arm, service pose {pose}; covers, boots and ducts off"
          + "".join(f"; at {j}: {', '.join(v)} off" for j, v in REMOVED_AT.items()) + f". A fastener passes with R14 (c)'s Ø{2 * DRIVER['r']:.0f} clear straight along "
          f"its axis for {DRIVER['L']:.0f} mm from the head (the Ø{2 * DRIVER['key_r']:.1f} hex key inside a counterbore; was Ø6 × 80, Astra #3 m13). A Ø6 ball-end tilted "
          f"{' / '.join(f'{t:.0f}' for t in DRIVER['tilts'])}° at {DRIVER['az']} azimuths is tried where the straight probe is blocked and reported as a deviation (not a pass). 'swap' = undone for a cartridge swap.", "",
          "| Joint | Fasteners | Pass | Failures (blocked by) |", "|---|---|---|---|"]
    for j in joints:
        rs = [r for r in tc if r[0] == j]
        bad = [f"{r[1]} ({', '.join(x.replace('l_', '') for x in r[5][:3])})" for r in rs if not r[3]]
        ball = sum(1 for r in rs if r[4].startswith("ball"))
        L.append(f"| {j} | {len(rs)} | {sum(r[3] for r in rs)}/{len(rs)}{f' ({ball} only by ball-end)' if ball else ''} {'✅' if not bad else '❌'} | {'; '.join(bad) or '—'} |")
    bad_bt = [f"{lab} ({', '.join(x.replace('l_', '') for x in b[:3])})" for lab, ok, _, b in bt if not ok]
    L.append(f"| yaw: bone ↔ yaw flange tie nuts (W21a; spanner, not the straight probe) | {len(bt)} | {sum(r[1] for r in bt)}/{len(bt)} "
             f"{'✅' if not bad_bt else '❌'} | {'; '.join(bad_bt) or '—'} |")
    L += ["", f"Bone-tie nuts (roll.BONE_TIE, W21a): under the C45 ring round the neck socket, the housing {abs(-73.5 - (-39.9)):.0f} mm below them, so no Ø12 "
          f"fits along the stud; probed instead with a {SPANNER['s']} mm open-end spanner (head {SPANNER['head_w']:.0f} × {SPANNER['t']} mm, {SPANNER['handle_L']:.0f} mm handle) "
          f"at the nut's height, jaw along the flats, clear over ± {SPANNER['swing']:.0f}° of swing (a 15°-offset spanner flipped each stroke; assembly_seq.SPANNER)."]
    L += ["", "<details><summary>Every fastener</summary>", "", "| Joint | Fastener | Kind | Result | Blocked by (straight) |", "|---|---|---|---|---|"]
    L += [f"| {j} | {lab} | {k} | {'✅' if ok else '❌'} {how} | {', '.join(b) or '—'} |" for j, lab, k, ok, how, b in tc]
    L += [f"| yaw (bone tie) | {lab} | service | {'✅' if ok else '❌'} {how} | {', '.join(b) or '—'} |" for lab, ok, how, b in bt]
    from .parts import cartridge_m as cm
    er = [(j, site, cm.EAR_SITES[site], cm.ear_gaps(site)[0], cm.ear_rule_ok(site)) for j, _, _, site in ear_sites()]
    L += ["", "</details>", "", "## Flange-ear distribution (Neon #2 finding 2)", "",
          "A cartridge flange needs ≥ 3 ears with no gap > 120° between neighbours, or ≥ 4 with no gap > 180° "
          "(tipping and bolt loads: the cartridge flange table in belts.md, cartridge_m.flange_joint).", "",
          "| Joint | Site | Ears (deg from the stage +X) | Largest gap | Rule |", "|---|---|---|---|---|"]
    L += [f"| {j} | {s} | {', '.join(f'{a:+.0f}' + (' (rev)' if a in cm.EAR_REVERSED.get(s, ()) else '') for a in ang)} | {g:.0f}° | {'✅' if ok else '❌'} |"
          for j, s, ang, g, ok in er]
    L += ["", "## R14 (d) cartridge swap (belt on, shaft in place)", "",
          "Flange screws out (rows above), then the cartridge moves along its axis in 2.5 mm steps: straight out its own length, or, once "
          "disengaged, 150 mm sideways. **D26 direct stages (pitch, elbow, yaw):** the cartridge takes its integral pinion shaft and 6001 with it; Astra #3 m13: the closed belt loop is in the check (built per stage, rnd/assembly_seq.py stage_belts) and the stub must leave it along its axis before any sideways move — where it cannot (the pitch), the sequence removes the loop first (SWAP_BELT_OFF). Before: "
          "(its length grows by the 42 mm stub); the belt, released by the pitch idler "
          "or in mesh at the fixed centres, slides off the single-flange pulley toward wall B and stays (the belt part is left out of this "
          "step); disengaged = the stub end clear of wall A, or, at the pitch, 8.5 mm (the 6001 out of wall B) and then down through wall "
          "A's U-slot (cartridge_m.WALL_EXIT). Oldham stages (lift): 4.5 mm (adapter tongue and spigot lip clear), side-exit slot in the "
          "flange (cartridge_m.EXIT_SITES).", "",
          "| Joint | Swap | How / blocked by |", "|---|---|---|"]
    L += [f"| {j} | {'✅' if ok else '❌'} | {how}{(' (' + ', '.join(b) + ')') if b else ''} |" for j, ok, how, b in sw]
    ba = base_tool_access()                                    # W24b: the base fasteners (docs/rnd/base_fasteners.md)
    bgroups = list(dict.fromkeys(r[0] for r in ba))
    L += ["", "## W24b base fasteners: tool access", "",
          "Every base screw (rnd/parts/base.py fasteners(); loads, sizes and BOM in [base_fasteners.md](base_fasteners.md)) with the same Ø12 × 50 "
          "straight probe, on the whole robot with covers and both arms in the service pose; screws driven from below with the base lifted; bench steps "
          "on their sub-assembly; the wheel bolts after turning the wheel if needed. Inserts and nuts are set on the bench and not probed.", "",
          "| Group | Joint | Screws | Pass | Blocked (by) |", "|---|---|---|---|---|"]
    for g in bgroups:
        rs = [r for r in ba if r[0] == g]
        bad = [f"{r[2]} ({', '.join(r[5][:3])})" for r in rs if not r[3]]
        L.append(f"| {g} | {rs[0][1]} | {len(rs)} | {sum(r[3] for r in rs)}/{len(rs)} {'✅' if not bad else '❌'} | {'; '.join(bad) or '—'} |")
    write_base_report(ba)
    (DOCS / "assembly_seq.md").write_text("\n".join(L))
    per = {j: dict(ok=sum(r[3] for r in tc if r[0] == j), n=sum(1 for r in tc if r[0] == j)) for j in joints}
    (DOCS / "assembly_seq.json").write_text(json.dumps({"ok": n_ok, "n": len(rows),
                                                        "base_tool": {g: dict(ok=sum(r[3] for r in ba if r[0] == g), n=sum(1 for r in ba if r[0] == g)) for g in bgroups},
                                                        "base_tool_ok": all(r[3] for r in ba),
                                                        "tool_access": per, "tool_ok": all(r[3] for r in tc),
                                                        "bone_tie_spanner": dict(ok=sum(r[1] for r in bt), n=len(bt)), "bone_tie_ok": all(r[1] for r in bt),
                                                        "swap": {j: ok for j, ok, _, _ in sw}, "swap_ok": all(ok for _, ok, _, _ in sw),
                                                        "ear_rule": {j: ok for j, _, _, _, ok in er}, "ear_rule_ok": all(r[4] for r in er)}))
    print("\n".join(L[4:]))

if __name__ == "__main__":
    main()
