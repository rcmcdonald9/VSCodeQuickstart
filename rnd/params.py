"""Single source of truth for Pip v4 design parameters (SI units: m, kg, N·m, s).

Every analysis (budget, arm sizing, drivetrain, twin) and, later, the CAD reads
these values. Change a number here and re-run `python -m rnd.run_all`.
"""
from __future__ import annotations

import os
from copy import deepcopy
from dataclasses import dataclass, field, asdict, replace
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent
SPECS = yaml.safe_load((ROOT / "specs" / "actuators.yaml").read_text())
COMP = yaml.safe_load((ROOT / "specs" / "components.yaml").read_text())
G = 9.81


def act(name: str) -> dict:
    """Actuator spec in SI: mass kg, rated/peak N·m, speed rad/s."""
    s = SPECS[name]
    rpm = s.get("rated_speed_rpm") or 45
    return {
        "mass": s["mass_g"] / 1000 if not isinstance(s["mass_g"], list) else sum(s["mass_g"]) / 2000,
        "rated": s.get("rated_torque_nm"),
        "peak": s.get("peak_torque_nm") or s.get("stall_torque_nm"),
        "speed": rpm * 2 * 3.14159 / 60,
        "price": sum(s["price_usd"]) / 2,
    }


# Shoulder-roll drive (D24; the owner approved the inline roll on 2026-11-27): "inline" (default) = a GIM8108-36 on the roll
# axis, its output adapter bolted to the clevis (rnd/parts/roll.py); "belt" = GIM6010-8 cartridge + 18T:80T belt (loops
# 10–44), kept buildable. PIP_ROLL_DRIVE=belt selects it for a whole run (CAD, twin, checks):
# `PIP_ROLL_DRIVE=belt python -m rnd.roll_inline dome`. The numbers are the CAD's: roll.py warns if roll_offset_y /
# yaw_drop drift from the geometry it derives.
ROLL_DRIVE = os.environ.get("PIP_ROLL_DRIVE", "inline")   # owner approved the inline roll (2026-11-27); PIP_ROLL_DRIVE=belt keeps the belt variant
# R17 safe power-off (Astra review #3 finding 1; rnd/power_off.py options O0–O5): "none" (today: D25 soft limit only) or
# "latch" (O2: spring-applied, solenoid-retracted roll stop at +5°; CAD in rnd/parts/roll.py, supervisor in sw/safety.py).
# Default off: the owner chooses (power_off.md).
ROLL_GUARD = os.environ.get("PIP_ROLL_GUARD", "none")
# W42b yaw-aft study (R17 roll rows 3–4: the yaw can / hood against the detach stack; docs/rnd/yaw_aft_study.md). "off"
# (default = main): yaw cartridge 81.48 mm behind the yaw axis on a stock 315-5M (63T). "on": the cartridge moves aft on a
# stock 350-5M (70T): exact centre 98.71 + the D26 target stretch (0.55 × 350 / 315 = 0.61, rnd/belts.py tension_band
# scales it with the belt length) = 99.33 mm (+17.85); the yaw block, band, node shelf and the yaw / node leads move with it
# and the yaw hood hugs the can (its front half round in plan round the can, 5.2 mm off it, not squared to the rear plate;
# covers._round_front). With people near nothing is left for the D31 skirt to guard, so it is off under "on" (WEDGE_GUARD).
# PIP_YAW_AFT=on selects it for a whole run (CAD rnd/parts/roll.py + covers.py + harness_cad.py, belts, twin masses and its
# own collision hull set). dm: kg, FROM CAD (switch on − off).
YAW_AFT = os.environ.get("PIP_YAW_AFT", "off")
YAW_AFTS = {"off": dict(belt_teeth=63, centre=81.48, yaw_stage_dm=0.0, roll_stage_dm=0.0),
            "on": dict(belt_teeth=70, centre=99.33, yaw_stage_dm=0.0239, roll_stage_dm=0.0)}
# on, yaw_stage_dm FROM CAD: printed block + plates + posts (roll.masses, 60 % fill) 0.2356 → 0.2542 (+18.6 g), band 65.2 → 67.7
# cm³ solid (+3.2 g), belt + 35 mm at 60 g/m (+2.1 g). The hood / skirt / shelf changes are in ARM_COVERS (roll term, below).
assert YAW_AFT in YAW_AFTS, f"PIP_YAW_AFT must be one of {list(YAW_AFTS)}"
# R17 yaw hood's upper inboard wedge (cover_yaw × roll_link / ferrule_m; W18a: no rigid guard can close it): "none"
# or "skirt" (default, D31) (a TPU 95A comb skirt on the hood's inboard face, rnd/parts/covers.wedge_skirt; rnd/pinch.py counts the rows it
# closes as soft-guarded, not as rigid passes, with the D25 / R17 force limit as the second barrier). D31 (owner, 2026-11-28): the skirt is the default;
# ROLL_Y + 23–30 mm was rejected (the link row stays open, R5).
WEDGE_GUARD = os.environ.get("PIP_WEDGE_GUARD", "none" if YAW_AFT == "on" else "skirt")   # D31 (owner 2026-11-28): TPU comb skirt on by default; "none" for comparison
assert WEDGE_GUARD in ("none", "skirt"), "PIP_WEDGE_GUARD must be none | skirt"
assert not (YAW_AFT == "on" and WEDGE_GUARD == "skirt"), "W42b: the D31 skirt is drawn for main's box hood only (PIP_YAW_AFT=on has none)"
ROLL_DRIVES = {
    # 2026-11-27 (wave 2, roll track): both roll-side stages on D24 bolted cartridges (roll 0.72 → 0.68: −65 g KX74 sockets/forks,
    # +20 g M5 clevis clamps and solid shaft ends; yaw 0.57 → 0.56); yaw_drop 116.0 → 113.4: the upper-arm flange sits in a
    # 2.2 mm pocket in the bottom yaw plate and the spring-ring gap is 0.4 (cavity still 11.3 mm). bone_upper_dm: the upper
    # bone's neck (CF tube + printed sleeve, ≈ 0.69 g/mm, rnd/parts/arm.py) is l_upper − yaw_drop long, so the inline roll's
    # shorter yaw drop makes it longer by the difference (belt = the 0.79 kg reference).
    # C1 (Fable review 2026-11-27): the yaw flange is 6061-T6 with a steel clamp ring and 6 × M3 × 45 (was printed, on M3
    # inserts): roll.masses(split=True) yaw 0.552 → 0.617 inline, 0.623 belt → yaw_stage_mass 0.62 for both drives.
    "belt": dict(roll_offset_y=0.083, yaw_drop=0.1134, shoulder_roll=("GIM6010-8", 80 / 18), roll_stage_mass=0.74, yaw_stage_mass=0.68, bone_upper_dm=0.0),   # Astra #3 m7: C45+QT integral pinion shaft per stage (steel teeth) +0.05 each   # D26: no Oldham −0.02 per stage   # D24 v2: D50 Oldham +0.03 per stage; + C1 6061 yaw flange +0.06 → 0.65
    # FROM CAD (rnd/parts/roll.py, inline): ROLL_Y = ferrule face 18 + 2 + motor r 50 (Ø100 ESTIMATE); the top yaw plate
    # clears the motor (r 50 + 4) instead of the Ø127 80T pulley (yaw_drop 116.0 → 103.9; wave 2: 101.3, the flange pocket); masses = roll.masses(split=True), the motor (1.0 kg) is the
    # roll actuator mass.
    # Seller drawing (2026-11-27): Ø96 × 57 with the driver, 8 × M4 PCD 84, Ø30 output boss → ROLL_Y 70 → 69, yaw_drop 99.3;
    # roll body + 61 g 7075 output adapter + steel clamp ring + cup ring; neck 14.1 mm longer than the belt arm's (+ 10 g).
    # W22a (2026-11-28): ROLL_Y 69 → 70: the drawn V-band clamp (roll.detach_clamp, in the module since W22a) stands 2 mm outside
    # the ferrule's rim, and the yaw block at roll −15° came within 1.3 mm of it; + 1 mm gives ≈ 2.4 (R15 moving ≥ 2, rnd.swept).
    # Neon review (2026-11-27, findings 3/6): 7075 rear plate + steel sleeves + 2 stop bushes (+50 g), motor stack 3 mm to +X
    # (rear arm half-width 26 → 28.2, yaw block +X end wall + 3 mm), yaw tie crush sleeves: roll.masses 0.35 → 0.41, yaw 0.67 → 0.69.
    "inline": dict(roll_offset_y=0.070, yaw_drop=0.0993, shoulder_roll=("GIM8108-36", 1.0), roll_stage_mass=0.45, yaw_stage_mass=0.74, bone_upper_dm=0.010),   # Astra #3 m7 (2026-11-28): yaw D26 stub → C45+QT integral pinion shaft, roll.masses yaw 0.665 → 0.718 (+0.05)   # D26: yaw Oldham out, stub + 6001 in (roll.masses −18 g)   # + metal yaw Oldham hub (+17 g, Neon #2 F2)   # D24 v2: yaw D50 Oldham, roll.masses yaw 0.552 → 0.579; + C1 6061 flange → 0.65. R2b (2026-11-27): roll link side block + 53 g (roll.masses 0.297 → 0.350), yaw block +X end wall + 26 g (0.641 → 0.667)
}
assert ROLL_DRIVE in ROLL_DRIVES, f"PIP_ROLL_DRIVE must be one of {list(ROLL_DRIVES)}"
_RD = ROLL_DRIVES[ROLL_DRIVE]

# D20 actuator switch (R2c, owner 2026-11-27: 20 lb two-handed hug + the R2d laundry basket). "gim6010" = GIM6010-8 at
# shoulder pitch (3:1) and elbow (2:1, 20T:40T, loops 10–46; W32a 2.2:1, 20T:44T); "d20" = GIM8108-8 at both. W35a (owner,
# 2026-11-30: "Ok upgrade"): "d20" is the DEFAULT; "gim6010" stays behind the switch (PIP_ARM_MOTORS=gim6010). The GIM8108-8's
# output flange and 24 V speed are ESTIMATE (reseller data, cartridge_m.MOTOR_8108, specs/actuators.yaml): the seller's
# drawing + a 24 V speed answer are the owner's purchase gate. W35a ratios: R2c's hug (upper arm hanging, forearm level,
# 4.54 kg 0.25 m out) puts the SAME 14.49 N·m on pitch and elbow (the balancer gives K·sin 0 = 0), so 3:1 gave 1.475× at both.
# The smallest stock-belt ratios that pass: elbow 20T:62T (3.1:1, 385-5M, 1.524×); pitch 20T:63T (3.15:1, 365-5M at the
# unchanged 70 mm centre, 1.549×; the 62T needs a 360-5M and the motor 0.9 mm in, which moves the whole bracket).
# PIP_ARM_MOTORS=<set> selects a set for a whole run (CAD rnd/parts/arm.py + shoulder.py, twin, checks), as PIP_ROLL_DRIVE does.
# elbow_belt_c: the elbow belt centre distance in the CAD (arm.BELT_C). The masses are the CAD roll-ups (arm.masses(),
# shoulder.masses()) for that motor set.
ARM_MOTORS = os.environ.get("PIP_ARM_MOTORS", "d20")   # W35a: D20 default (owner 2026-11-30)
W32A_ARM_DM = 0.011 + 0.008   # W32a gim6010 bone growth: the 44T (11 g) + housing STIFF_T 5.0 → 5.3 (8 g); the inline sets carry it too (W37a)
# elbow_motor_y (W44a, the W42a finding): the belt sets' elbow motor sits in the upper-arm housing, not on the elbow axis. FROM CAD
# (rnd/parts/arm.py assembly(), part "e_motor", centroid in the upper-arm frame): D20 (0, −46.4, −117.03) mm = 83.67 mm above the
# elbow axis (= BELT_C: the motor axis is the belt's 20T centre), 46.4 mm to −Y (inboard; CAD +Y = outboard, the forearm side);
# gim6010 (PIP_ARM_MOTORS=gim6010) (0, −41.4, −130.28) mm = 70.42 mm above it (= BELT_C). The key's presence books the motor there:
# Arm.elbow_motor_at = l_upper − elbow_belt_c (along the arm from the shoulder pitch axis), Arm.elbow_motor_y = this lateral offset.
# Sets without it (the inline study sets: no CAD, actuator on the elbow axis) keep the motor at the elbow.
ARM_MOTOR_SETS = {
    # elbow_belt_c (Fable M5, 2026-11-27): the exact centre for the stock belt (rnd/belts.py centre_for: 295-5M → 70.70 mm,
    # 380-5M → 83.89 mm), so the ±1 mm eccentric sits mid-range (at 70.00 the belt used 70 % of it just to fit). D26 (2026-11-27):
    # no eccentric any more (fixed centre, rnd/belts.py FIXED_CENTRE): + 0.25 mm of designed preload stretch → 70.95 / 84.14.
    # Astra #3 m6 (2026-11-28): D26 tension ring (± 0.30 mm, set by span frequency); the CAD centre is the stock belt + the
    # target stretch (rnd/belts.py D26_OFFSET: + 0.51 glass cord / + 0.44 PU steel cord) → 71.21 / 84.32.
    # W32a (2026-11-29, R2 whole workspace 1.43 → ≥ 1.5 once the arm covers carry mass): elbow 20T:40T → 20T:44T (2.2:1),
    # the printed integral pulley ($0); 295-5M → 305-5M (stock-belt exact centre 69.87 + D26_OFFSET 0.55 = 70.42 mm, motor
    # 0.79 mm lower); the 44T shaft + pulley prints 10.5 g heavier (arm.elbow_pulley_hub volume × 1.27 × 0.7) + 0.6 g belt.
    "gim6010": dict(shoulder_pitch=("GIM6010-8", 3.0), elbow=("GIM6010-8", 2.2), elbow_teeth=44, elbow_belt_c=0.07042, elbow_motor_y=-0.0414,
                    bone_mass_upper=0.94 + W32A_ARM_DM, pitch_module_mass=1.07),   # W32a: + the 44T (11 g) + housing STIFF_T 5.0 → 5.3 (8 g)   # Astra #3 m7 (2026-11-28): integral C45+QT pinion shafts, arm.masses +0.054 (elbow stage), shoulder.masses +0.14 (the v4 roll-up never counted the 20T + Ø12 shaft)   # D26 (2026-11-27): no Oldham, C45 stub + 6001, pitch idler: CAD −34 g arm, −24 g pitch module   # merged: + Neon F3 crush sleeves (+0.05) + metal pitch Oldham hub (+0.017)   # Neon #2 (2026-11-27, cartridge track): + 6061 elbow core tube (51 g, arm.ELBOW_CORE) + metal motor-side Oldham hub (+17 g over the printed one) = 0.85 → 0.92; the pitch hub (+17 g) and the yaw hub (+17 g) are for shoulder.masses() / roll.masses() (they still count it printed)    # merged: + C1/M8 hub tie studs + ring + 608 balancer pulleys (+0.05)    # D24 v2 / Fable M5 (2026-11-27): D50 Oldham (+29 g per stage; arm.masses 1.028 → 1.055, shoulder.masses 0.791 → 0.818) + the elbow AS5048A bracket/board/magnet (+12 g, ESTIMATE): 0.81 → 0.85, 0.80 → 0.83. R2b last mile (2026-11-27): housing 238 → 349 g (arm.STIFF_T 4.3 + SIDE_T 2.8), 0.79 → 0.90, minus the yaw KX74 socket (88 g, now in the roll track's bolted yaw stage) → 0.81; shoulder.masses() 0.729 → 0.791 (balancer crank + fork + spring ring, closed bracket windows), 0.76 → 0.80
    # FROM CAD (2026-11-27, PIP_ARM_MOTORS=d20): elbow housing 98 → 109 wide (the Ø102.6 can), 12 mm taller at the top (belt centre
    # 70 → 84.0 mm, 76T belt: the can has to clear the −Y 61808 boss) and 16 mm deeper (the integral 60T), Ø50 Oldham,
    # Ø84 flange. CAD deltas over the GIM6010 set: arm.masses() 0.995 → 1.138 kg (+0.14: housing + seat caps +40 g, 60T +37 g,
    # Ø50 Oldham + Ø102.6 can +68 g), shoulder.masses() 0.758 → 0.824 kg (+0.07, Ø50 Oldham + can). Motor +8 g via act().
    "d20": dict(shoulder_pitch=("GIM8108-8", 3.15), elbow=("GIM8108-8", 3.1), elbow_teeth=62, elbow_belt_c=0.08367, elbow_motor_y=-0.0464,
                bone_mass_upper=1.007 + 0.072 + 0.0035, pitch_module_mass=1.126 - 0.004),   # W40a FROM CAD: bay dome rear-top chamfer + pod lid over the neck pocket (R17), 60.67 → 63.40 cm³ PETG = +3.5 g.   # W37a FROM CAD (arm.masses / shoulder.masses / the bay dome, before → after): housing 109 → 113 + SIDE_T 2.0 side layers +76.0 g, D20 harness channels, 1.2 mm envelope cuts and the cap split +1.5 −5.9 g, bay-dome bosses moved out +2.2 g; shoulder-tie relief −4.2 g, notched 77 mm strap +0.4 g. W35a FROM CAD (PIP_ARM_MOTORS=d20 vs gim6010, merged with W33c 985c523, with the 62T / 63T): arm.masses() 1.2677 → 1.3160 (+0.0483: 62T +31 g over the 44T, can nose/flange/cap +40 g, D26 stage +12 g, housing shell −32 g: no SIDE_T layer beside the can, CF neck −2 g), shoulder.masses() 1.1682 → 1.2238 (+0.0556: D26 stage + can +52 g, 63T +4 g) over the gim6010 set's 0.959 / 1.07 (was 1.00 / 1.10)   # Astra #3 m7: integral pinion shafts, arm.masses +0.065, shoulder.masses +0.15 (the D20 steel 20T was counted as aluminium)   # D26: no D63 Oldham (CAD −90 g arm, −78 g pitch module)   # merged: + Neon F3 crush sleeves (+0.05) + metal pitch Oldham hub (+0.017)   # Neon #2: + core tube 51 g + metal D63 motor hub (+26 g) = 0.94 → 1.02    # merged: + C1/M8 (+0.05)    # D24 v2 / Fable M6: D63 Oldham (+48 g per stage over the D50) + the elbow encoder (+12 g): 0.88 → 0.94, 0.86 → 0.91; incl. the 5.5 mm +Y face (+35 g; no side layer beside the can); yaw KX74 socket dropped (−88 g)
    # All-inline arm study (owner 2026-11-28: "would a more motor-based design help, and what would it cost?";
    # rnd/inline_study.py, docs/rnd/inline_study.md). Every big joint driven by a geared actuator on its own axis, no
    # belt / pulley / stub / idler. PARAMS-LEVEL ONLY: there is no inline CAD for pitch / yaw / elbow (rnd/parts/arm.py and
    # shoulder.py do not follow these sets; do not set PIP_ARM_MOTORS=inline for CAD runs). Ratio 1.0 = direct (no belt
    # efficiency in arm_sizing.capacity). elbow_teeth / elbow_belt_c are placeholders (no elbow belt; rnd/belts.py STAGES
    # would read them only under the env var). Masses = the gim6010 CAD roll-ups ± the line items in
    # rnd/inline_study.py MASS_LINES (FROM CAD removals, ESTIMATE additions); the study asserts these numbers match them.
    # Optional keys (absent = today's yaw): upper_yaw, yaw_stage_dm (kg added to the roll drive's yaw_stage_mass),
    # yaw_drop_dm (m added to the roll drive's yaw_drop; the coaxial yaw motor sits under the roll motor).
    # W37a: the inline masses are deltas on the gim6010 roll-up, so they carry its W32a growth too (W32A_ARM_DM; inline_study's
    # MASS_LINES assert read 0.706 vs 0.722 without it). I1 all SteadyWin: GIM8108-36 at pitch + elbow, GIM6010-48 at yaw.
    "inline": dict(shoulder_pitch=("GIM8108-36", 1.0), elbow=("GIM8108-36", 1.0), upper_yaw=("GIM6010-48", 1.0), elbow_teeth=20,
                   elbow_belt_c=0.07095, bone_mass_upper=0.54 + W32A_ARM_DM, pitch_module_mass=0.80, yaw_stage_dm=-0.31, yaw_drop_dm=0.025),
    # I2a mixed: as I1 with a dual-encoder DM-J4340-2EC at yaw (40:1, 9 / 27 N·m).
    "inline_dm": dict(shoulder_pitch=("GIM8108-36", 1.0), elbow=("GIM8108-36", 1.0), upper_yaw=("DM-J4340-2EC", 1.0), elbow_teeth=20,
                      elbow_belt_c=0.07095, bone_mass_upper=0.55 + W32A_ARM_DM, pitch_module_mass=0.80, yaw_stage_dm=-0.34, yaw_drop_dm=0.015),
    # I2b mixed: as I2a with a dual-encoder DM-J8009-2EC at the elbow (9:1 single stage, 20 / 40 N·m).
    "inline_dm8009": dict(shoulder_pitch=("GIM8108-36", 1.0), elbow=("DM-J8009-2EC", 1.0), upper_yaw=("DM-J4340-2EC", 1.0), elbow_teeth=20,
                          elbow_belt_c=0.07095, bone_mass_upper=0.53 + W32A_ARM_DM, pitch_module_mass=0.80, yaw_stage_dm=-0.34, yaw_drop_dm=0.015),   # Astra #3 m7: 0.54 → 0.53 (the elbow stage it removes is 0.054 heavier, MASS_LINES)
    # B1y (Astra review #3 Part A, 2026-11-28: "the next variant I would study is B1 plus only the DM-J4340 yaw"): the D20 set
    # (GIM8108-8 + 3:1 belts at pitch and elbow, CAD masses as "d20") with a coaxial dual-encoder DM-J4340-2EC at upper-arm yaw
    # in place of the off-axis GIM6010-8 + 2:1 belt stage. Yaw deltas as I2a (rnd/inline_study.py YAW_LINES); the upper-bone
    # neck is 15 mm shorter (yaw drop + 15 mm: −0.010 kg, params ROLL_DRIVES neck g/mm). PARAMS-LEVEL ONLY (no inline-yaw CAD).
    "d20_yaw": dict(shoulder_pitch=("GIM8108-8", 3.15), elbow=("GIM8108-8", 3.1), upper_yaw=("DM-J4340-2EC", 1.0), elbow_teeth=62,
                    elbow_belt_c=0.08367, elbow_motor_y=-0.0464, bone_mass_upper=0.997 + 0.072 + 0.0035, pitch_module_mass=1.126 - 0.004, yaw_stage_dm=-0.34, yaw_drop_dm=0.015),
    # (Astra #3 m6/m7, 2026-11-28: as "d20" − 0.010 neck; the D26 integral pinion shafts and the tension-ring centre; yaw_stage_dm
    # − 0.05 because the roll drive's belt yaw stage it replaces is 0.05 heavier)
}
assert ARM_MOTORS in ARM_MOTOR_SETS, f"PIP_ARM_MOTORS must be one of {list(ARM_MOTOR_SETS)}"
_AM = ARM_MOTOR_SETS[ARM_MOTORS]

# D29 cost track (2026-11-28, docs/rnd/cost_down.md): each saving sits behind a switch; the default changes only once its
# re-check passes (rnd/bom.py D29 rows).
# #5 rear cap on the 6 arm belt-joint GIM6010 cartridges: "machined" = the CNC'd finned 6061 disc (default); "stock" = a
# stock Ø90 × 10 round LED heatsink faced flat and drilled to the cap pattern, on a thermal pad (rnd/thermal.py CAPS).
REAR_CAP = os.environ.get("PIP_REAR_CAP", "machined")
assert REAR_CAP in ("machined", "stock"), "PIP_REAR_CAP must be machined | stock"
# #6 joint-side encoders on the 7 shaft-end joints: "as5048a" (default) | "mt6701" (rnd/accuracy.py ENCODERS).
JOINT_ENCODER = os.environ.get("PIP_JOINT_ENCODER", "as5048a")
assert JOINT_ENCODER in ("as5048a", "mt6701"), "PIP_JOINT_ENCODER must be as5048a | mt6701"
# #9 D18b caster lock release: "four" = one 24 V JF-1039 pull solenoid per caster; "cable" (default since D29, re-check passed:
# A10 16/16, 35 mm; force 1.85× / 1.06× with a 55 N JF-1264B; release 31 / re-lock 22 ms, tip.md) = one central solenoid pulling
# 4 Ø1 steel cables in PTFE liners (rnd/tip.py cable_release). caster_mass per caster: "cable" drops the 0.05 kg solenoid
# and carries a quarter of the central solenoid + cables (ESTIMATE: JF-1264B ≈ 0.09 kg + 4 × 0.25 m cable/liner ≈ 0.03 kg).
CASTER_RELEASE = os.environ.get("PIP_CASTER_RELEASE", "four")   # D29 #9 not adopted (2026-11-29): its A10 real-state re-check fails on the current mass (8 vs 9/16) and one stuck plunger would release all four casters
CASTER_RELEASES = {"four": dict(caster_mass=0.18), "cable": dict(caster_mass=0.18 - 0.05 + (0.09 + 0.03) / 4)}
assert CASTER_RELEASE in CASTER_RELEASES, f"PIP_CASTER_RELEASE must be one of {list(CASTER_RELEASES)}"
# #10 arm-detach clamp (KX-V ferrule, 3" sanitary profile): "dixon" = Dixon 13MHHM-Q300 quick-release squeeze clamp;
# "wingnut" (default since D29, re-check passed: preload 1.0–5.8 kN vs 832 N needed, two-arm split 16 s / join 24 s ≤ 30 s,
# rnd/bom.py detach_recheck) = a generic 304 3" single-hinge wing-nut clamp (m1_kit DETACH_CLAMPS).
DETACH_CLAMP = os.environ.get("PIP_DETACH_CLAMP", "wingnut")
assert DETACH_CLAMP in ("dixon", "wingnut"), "PIP_DETACH_CLAMP must be dixon | wingnut"
# W22a: fit of the drawn stock V-band clamp (rnd/parts/roll.py detach_clamp) against the torso side wall. The clamp's
# hinge, ears, T-bolt, disc stack and lever nut stand ± 8 mm about the detach plane and sweep the whole circle round the
# pitch axis (W21a: the lever nut parked radially out to r 98; W22a: folded flat over the stack, r ≤ 73); the side wall's outer face was 5 mm inboard of the plane (0.0 mm, W21a).
# "outboard" = the detach plane 6 mm further out (shoulder.Y_FER + 6, shoulder_y + 6 mm; the torso and the pitch bracket
# stay where they are); "recess" = the torso side wall dished 6 mm round the pitch axis over the clamp's sweep
# (upper.DETACH_RECESS). Both carry the flat shoulder plate over the torso's front corner (upper.DETACH_PLATE, R17). rnd/joints.py detach_fit() checks both: docs/rnd/joints.md.
# pitch_dm: kg per pitch module (the outboard plane's 6 mm longer pitch hub spigot + longer hub-tie studs and sleeves,
# shoulder.masses 1.099 → 1.111); torso_dm: kg, upper.torso_shell volume 585.9 cm³ → recess 608.8 (the recess walls + the
# W22a R17 shoulder plates, upper.DETACH_PLATE) / outboard 610.8 (the plates) at 1.27 g/cm³.
DETACH_FIT = os.environ.get("PIP_DETACH_FIT", "recess")
DETACH_FITS = {"outboard": dict(plane_dy=0.006, pitch_dm=0.0125, torso_dm=0.032), "recess": dict(plane_dy=0.0, pitch_dm=0.0, torso_dm=0.029)}
assert DETACH_FIT in DETACH_FITS, "PIP_DETACH_FIT must be outboard | recess"


# W21a load chain (Fable #2 M5), kg per arm, FROM CAD (W22a roll-up): the bone ↔ yaw flange tie (roll.bone_tie_hardware_mass
# 40.4 g: 6 studs, 6 E355 sleeves, 6 nuts, the C45+QT ring) + its 6 printed bosses (arm.bone_tie_column, 9.3 g) on the upper
# bone; the wrist roll's turned 6061 spindle over the printed one (+7.4 g), the full-complement 6804 pair over the caged
# 61804s (+2 g) and the cap's screw lugs (+1.6 g) on the hand; the V-band's disc stack (8 × DIN 2093 B 16 × 8.2 × 0.6,
# 5.6 g) + stop sleeve (≈ 1.5 g, ESTIMATE) on the clamp, carried with the pitch module (D1 counts the clamp there).
# Applied in Arm below and in with_arm_motors(), so every motor set carries it. Total 68 g per arm (W21a: "+68 g"); + the W22a
# R17 neck cup on the upper bone (arm.neck_cup, 7.4 cm³ PETG solid, 9.4 g) = 77 g per arm.
LOAD_CHAIN_DM = dict(bone_mass_upper=0.050 + 0.009, gripper_mech_mass=0.011, pitch_module_mass=0.007)
# W26a (2026-11-29) harness features + fastener audit, kg FROM CAD (part volumes × 1.27 g/cm³, the thin printed walls taken
# solid; PETG-CF tie at 1.27 × 0.8), per arm unless noted: upper arm = the elbow clock-spring ring 18.1 cm³ − the bone's
# lead channels 6.9 cm³ (5.2 with the TRK-Y slot in place of the Ø16 bore); forearm = the cassette hub 10.0 + the wrist cassette's static rings and channels +6.7 + the bigger
# wrist boot +11.0 cm³ (the arm covers are otherwise in no mass term); hand = the wrist cassette's drum 16.5 cm³; pitch module
# = the shoulder tie 102.8 cm³ (side-plate windows); torso = the electronics deck's hub-tray part 34.7 cm³ + the spine pod's fold-well walls 22.4 cm³ (robot); head = the bracket's mast
# sleeve 42.4 cm³ (robot); roll / yaw stages = the lead channels, the ferrule's plug pocket and the yaw-wall rib.
W26A_DM = dict(bone_mass_upper=0.0164, bone_mass_fore=0.0351, gripper_mech_mass=0.0209, pitch_module_mass=0.104, torso_struct_mass=0.072,
               head_mass=0.054, roll_stage_mass=0.001, yaw_stage_mass=-0.002)
# W32a (2026-11-29) the D23 arm covers, FROM CAD (rnd/parts/covers.py, part volumes × 1.27 g/cm³ PETG solid: 2.2 mm walls
# print as perimeters; the TPU 95A skirt × 1.22). Until W32a no mass term carried them (W26a §6), except the wrist boot's
# W26a growth (+11.0 cm³, already in W26A_DM bone_mass_fore). Per arm, by the body they ride on (inline roll, D31 skirt on):
#   upper bone (covers.arm_frame): elbow bay dome 34.15 cm³ + collar door 7.57 = 53.0 g;
#   forearm (covers.forearm_frame): fairing halves 2 × 16.29 + elbow hub cap 12.04 + wrist boot halves 2 × 34.44 cm³
#     = 113.48 cm³ − the 11.0 already counted = 130.1 g;
#   roll output / roll motor face (covers.roll_frame, pitch_frame): yaw hood 66.79 cm³ (84.8 g) + TPU skirt 25.43 cm³ (31.0 g)
#     + front collar 35.35 cm³ (44.9 g) = 160.7 g. The belt roll's concept covers and the D20 elbow dome are not drawn: the
#     same masses are carried for those switches (ESTIMATE).
# W33c (2026-11-29, FROM CAD, the same rule; deltas on the W32a volumes, centroids moved by the CAD's shift): yaw hood +16.36 cm³
# (rear bay + raised top: 83.15 cm³, 105.6 g) + the yaw band's node shelf 16.82 cm³ (21.4 g, on the roll output with the hood);
# elbow bay cover + its node pod +12.42 cm³ (46.57 cm³, 59.1 g) + the bone's node fence 5.30 cm³ (6.7 g); wrist boot + the drop
# reliefs +1.60 cm³ (70.48 cm³, 89.5 g). Per arm +60.7 g (roll +42.2, upper +22.5, fore +2.0).
# ARM_COVERS keeps each piece's centroid (mm, in the frame of the body it rides on: roll module, upper-arm, forearm; CAD +Y
# outboard, the right arm mirrors y) for rnd/spring.py, which places them there instead of at the lumped term's point.
ARM_COVERS = {
    "roll":  [("cover_yaw (hood)", 0.10560, (-104.3, 70.1, -1.4)), ("cover_yaw_tpu_skirt", 0.03102, (-65.4, 23.9, -2.3)),
              ("cover_roll_front (collar)", 0.04489, (36.7, 70.0, 0.0)), ("yaw_band node shelf (W33c)", 0.02136, (-146.8, 70.8, -55.2))],
    "upper": [("cover_elbow_bay (+ node pod)", 0.06381, (0.0, -64.0, -106.1)), ("cover_collar_door", 0.00961, (52.8, -20.5, -129.5)),
              ("upper_bone node fence (W33c)", 0.00673, (0.0, -43.0, -61.8))],
    "fore":  [("cover_forearm_f + _r", 0.04138, (0.0, 105.5, -142.9)), ("cover_elbow_cap", 0.01529, (0.0, 102.5, 0.0)),
              ("cover_wrist_f + _r (boot)", 0.08951, (1.0, 75.2, -282.6))],
}
if YAW_AFT == "on":   # W42b FROM CAD (PIP_YAW_AFT=on, covers._yaw_hood, same rule): the round-front hood 83.15 → 88.73 cm³ (fewer swept
    # cuts: it keeps out of the static stack), no D31 skirt (−31.0 g), the node shelf 17.85 mm aft
    ARM_COVERS["roll"] = [("cover_yaw (hood)", 0.10560 + 5.58 * 1.27e-3, (-118.5, 70.0, -3.7)),
                          ARM_COVERS["roll"][2], ("yaw_band node shelf (W33c)", 0.02136, (-164.65, 70.8, -55.2))]
ARM_COVERS_COUNTED = {"fore": 0.0110 * 1.27}       # kg already in a mass term before W32a (the boot's W26a growth)
COVERS_DM = {k: round(sum(m for _, m, _ in v) - ARM_COVERS_COUNTED.get(k, 0.0), 4) for k, v in ARM_COVERS.items()}

# W25b gripper (RND_PLAN §4 item 11, docs/rnd/hand_study.md §5, docs/rnd/gripper_rack.md): "rack1" (default, lead decision
# 2026-11-29) = (a′) one fixed finger + one finger on a carriage that carries the STS3215 and a 36T module-1 pinion
# rolling on a fixed printed rack (one rack, single turn: 110 mm = 350°); "rack2" = (a) symmetric, fixed servo, 18T
# pinion, two racks; "pivot" = today's jaw (it cannot close: hand_study.md §3.1), kept for comparison. rnd/parts/hand.py
# follows it at import, so analyses that read the CAD need the env var too.
# l_hand: wrist-pitch axis → grasp point (the pad centre, 12 mm above the tip edge), FROM CAD (gripper_rack.envelope): both
# rack variants keep the fingertips at today's fixed fingertip (z −168), so l_hand is unchanged at 0.156 (loop 16 had
# guessed ≈ 0.19 for a parallel jaw). gripper_dm: kg added to gripper_mech_mass, FROM CAD (gripper_rack.masses minus the
# same roll-up of the pivot gripper; the camera stays in wrist_cam_mass, now on the palm).
GRIPPER = os.environ.get("PIP_GRIPPER", "rack1")
# FROM CAD (2026-11-29, gripper_rack.masses vs pivot_gripper_mass 0.108 kg): rack1 v2 after the R2 mass cut 0.159 kg (+0.051:
# 4 mm plate with a 6 mm hub band, pocketed carriage, webbed rack and pinion, Ø6 CF rods; was 0.252 / +0.144 with steel rods,
# which broke R2's whole-workspace margin, 1.54 → 1.44×; the gate allows ≈ +57 g), rack2 0.174 kg (+0.066, CF rods).
# docs/rnd/gripper_rack.md §1b has each option's mass, length and R2.
GRIPPERS = {"pivot": dict(l_hand=0.156, gripper_dm=0.0),
            "rack1": dict(l_hand=0.156, gripper_dm=0.051),
            "rack2": dict(l_hand=0.156, gripper_dm=0.067)}
assert GRIPPER in GRIPPERS, f"PIP_GRIPPER must be one of {list(GRIPPERS)}"

# D36 (owner 2026-12-04; W48a, docs/rnd/hand_interface.md): a later fingered hand on the wrist-roll tool plane, kept open.
# PIP_HAND=none (default: the rack gripper; nothing changes) | h04 | h06 | h08 swaps everything below the tool plane (the
# spindle's lower end face, hand frame z −100.4: the gripper, its STS3215 and the camera on it) for a hand of 0.4 / 0.6 /
# 0.8 kg all-in. with_hand(d, kg) gives the same for any mass (rnd/hand_interface.py sweeps it). No hand CAD exists: the CAD
# keeps drawing the rack gripper whatever PIP_HAND says; only the params-driven analyses (arm_sizing, payload_study, twin,
# spring, tip, stiffness's tube term) see the hand.
# HAND_TOOL (m, ESTIMATE until a hand is chosen): tool plane from the wrist-pitch axis FROM CAD (gripper_rack._zb); hand COM
# and grasp point below the plane (LEAP-class palm ≈ 100 mm, power grasp at the palm centre; a 5–6 STS3215 tendon hand
# keeps its servos in the palm right under the plate); COM and grasp offsets off the roll axis (thumb, object in front of
# the palm), for the wrist-roll torque.
HAND_TOOL = dict(plane=0.1004, com_below=0.065, grasp_below=0.090, roll_com_off=0.020, roll_pay_off=0.040)
# FROM CAD (W48a, hand.masses / gripper_rack.masses, rack1): what leaves with the gripper at the tool plane. mech = the
# gripper roll-up (base, carriage, fingers, rack, pinion, CF rods, hook, pads, screws, ToF + tactile boards); servo = its
# STS3215 (actuators.yaml); cam = the wrist camera on the gripper's static side (wrist_cam_mass).
RACK_BELOW = dict(mech=0.159, servo=0.055, cam=0.050)
HANDS = {"none": 0.0, "h04": 0.4, "h06": 0.6, "h08": 0.8}
HAND = os.environ.get("PIP_HAND", "none")
assert HAND in HANDS, f"PIP_HAND must be one of {list(HANDS)}"


@dataclass
class Arm:
    l_upper: float = 0.30          # shoulder pitch axis -> elbow axis (reach sweep: 0.25 -> 0.30)
    l_fore: float = 0.28           # elbow -> wrist pitch axis (reach sweep: 0.23 -> 0.28)
    l_hand: float = GRIPPERS[GRIPPER]["l_hand"]   # W25b: per PIP_GRIPPER (GRIPPERS above). Wrist pitch -> grasp point (loop 10 hand CAD: wrist roll + KX44 + gripper servo stack; was 0.13; loop 40 D16 wrist-roll spindle: +6 mm)
    shoulder_y: float = 0.20 + DETACH_FITS[DETACH_FIT]["plane_dy"]   # |y| of the detach plane (the pitch body origin, robot.build) from the robot centre line; W22a "outboard": + 6 mm (the pitch bracket stays at |y| 180)
    shoulder_x: float = 0.06       # x of shoulder axis relative to spine
    roll_drive: str = ROLL_DRIVE   # "belt" | "inline" (ROLL_DRIVES above; D24)
    roll_guard: str = ROLL_GUARD   # "none" | "latch" (R17 power-off roll latch, rnd/power_off.py O2; inline roll only)
    arm_motors: str = ARM_MOTORS   # "gim6010" | "d20" | "d20_yaw" | inline study sets (ARM_MOTOR_SETS above; D20)
    elbow_teeth: int = _AM["elbow_teeth"]        # elbow big pulley (20T small): 40 → 2:1, 60 → 3:1
    elbow_belt_c: float = _AM["elbow_belt_c"]    # elbow belt centre distance (m), = arm.BELT_C
    roll_offset_y: float = _RD["roll_offset_y"]   # roll axis outboard of the pitch body / detach plane (belt: loop 10 roll CAD: 0.05 → 0.075, the 72T pulley; loop 40: 0.083, the 80T pulley; inline 0.070)
    yaw_drop: float = _RD["yaw_drop"] + _AM.get("yaw_drop_dm", 0.0)       # (+ ARM_MOTOR_SETS yaw_drop_dm: inline-yaw sets only) # belt: roll axis → upper-arm yaw interface (loop 10 roll CAD: 0.07 → 0.10; loop 40 D13 yaw stage + 80T roll pulley: 0.113 = roll.YAW_DROP); the upper bone shortens to keep l_upper
    # actuator choice per joint and belt/linkage reduction in the bone
    joints: dict = field(default_factory=lambda: {
        "shoulder_pitch": _AM["shoulder_pitch"],   # ARM_MOTOR_SETS (D20). GIM6010: loop 10: 2.5 → 3 (20T:60T) after the hand CAD added 0.2 kg at the tip
        "shoulder_roll":  _RD["shoulder_roll"],   # inline: GIM8108-36 direct. Belt: loop 40: 4.0 → 4.44 (18T:80T, D13 mass); loop 10: 3.5 → 4 (18T:72T); loop 5: 3 → 3.5
        "upper_yaw":      _AM.get("upper_yaw", ("GIM6010-8", 2.0)),   # ARM_MOTOR_SETS inline sets only; else   # loop 5: DM-J4310 direct was under-rated over the workspace (p95 4.6 N·m vs 3 rated)
        "elbow":          _AM["elbow"],          # ARM_MOTOR_SETS (D20): GIM6010-8 2:1 or GIM8108-8 3:1
        "wrist_pitch":    ("DM-J4310-2EC_V1.1", 1.0),
        "wrist_roll":     ("STS3215-C018", 1.0),
        "gripper":        ("STS3215-C018", 1.0),
    })
    spring_k_nm: float = 6.0       # shoulder balancer torque at the horizontal arm, τ = K·sin(pitch). W33c: 5.4 → 6.0 with pin B at
                                   # r 24 (was 20) and pulley A at a = 53.5 mm of the 43–60 slot (rnd/balancer.py): pitch R2
                                   # 1.502 → 1.537, 8-seed band 1.461–1.510 → 1.503–1.544, $0. Loop 5 (rnd/spring.py):
                                   # replaces the "85 % everywhere" assumption; K tuned for a 0.5 kg typical payload (4.5).
                                   # W32a (2026-11-29): 4.5 → 5.4 = the bare arm's least-squares fit with the covers' mass
                                   # (5.39); every K up to the slot end lowers the pitch p95 at 0 / 0.5 / 1 kg (spring.md sweep).
                                   # Pulley A at a = 57.8 mm of the 40–60 slot (rnd/balancer.py), nominal spring rate; a spring
                                   # > 3.7 % under its 18.7 N/mm cannot reach it (incoming rate check, or a 64 mm slot)
    bone_mass_upper: float = _AM["bone_mass_upper"] + _RD["bone_upper_dm"] + LOAD_CHAIN_DM["bone_mass_upper"] + W26A_DM["bone_mass_upper"] + COVERS_DM["upper"]  # W32a: + the arm covers (ARM_COVERS). W22a: + the W21a bone tie (LOAD_CHAIN_DM); + roll drive delta (ROLL_DRIVES bone_upper_dm; inline: longer neck); ARM_MOTOR_SETS (D20). GIM6010: D24/D19 (2026-11-27, rnd/parts/arm.py masses): 98 mm housing, no elbow KX74 socket / torque arm, Oldham drive + bolted-can nose/flange/cap, integral 40T = −0.06; + 0.10 for the D13 elbow stage metal (steel shaft, alu pulley, 6801s) the loop-38 roll-up never counted. Loop 40: +98 g housing stiffener (A8, P2 FEA; rnd/parts/arm.py housing_stiffener). FROM CAD (loop 23 roll-up: shell + cap + torque arm 216 g, cassette 52 g, CF neck 10 g, 40T hub 92 g, elbow small hub + KX74 108 g, bearings 90 g, hardware 70 g ESTIMATE = 0.638 kg; +9 g for the 110 mm housing = 0.647), rounded up
    bone_mass_fore: float = 0.28 + W26A_DM["bone_mass_fore"] + COVERS_DM["fore"]   # W32a: + the forearm covers (ARM_COVERS). W26a: + the elbow / wrist cassettes and the boot (W26A_DM). D24 (2026-11-27): wrist KX56 socket (57 g) → bolted output flange + can flange + forearm rim (+23 g). FROM CAD (loop 9): side link with CF Ø30 tube + wrist KX56 socket + bearings + fasteners
    bone_wall_mm: float = 1.2      # printed shell wall (rnd/bones.py: strength is never binding)
    cf_tubes: bool = True          # carbon-tube neck + forearm (loop 9: bone-bending sag at the hand 4.1 → 1.5 mm)
    gripper_mech_mass: float = 0.28 + LOAD_CHAIN_DM["gripper_mech_mass"] + GRIPPERS[GRIPPER]["gripper_dm"] + W26A_DM["gripper_mech_mass"]  # W26a: + the wrist cassette's drum. W25b: + the PIP_GRIPPER delta (GRIPPERS). W22a: + the W21a wrist roll (6061 spindle, full-complement 6804s; LOAD_CHAIN_DM). D24 (2026-11-27, hand.masses 0.390 → 0.365): KX56 hub + collar → palm boss extension + 6 × M3. FROM CAD (loop 16 gripper v2: fin-ray TPU fingers, tactile pads, palm ToF; rnd/parts/hand.py)
    wrist_cam_mass: float = 0.05
    hand_mass: float = 0.0         # D36 (W48a): kg of a fingered hand on the tool plane in place of the rack gripper (0 = the gripper; with_hand)
    hand_com: float = 0.0          # D36: wrist-pitch axis → that hand's COM (m); used only when hand_mass > 0
    payload: float = 1.0           # kg at the grasp point (R2)
    # Elbow motor placement (W44a): elbow_motor_dz None = motor on the elbow axis (booked at the elbow, on the forearm);
    # a distance (m) = the motor's centroid sits that far above the elbow axis along the upper arm, elbow_motor_y (m, CAD +Y =
    # outboard) to the side, carried by the upper arm (elbow_motor_at below = its distance from the shoulder pitch axis).
    # ARM_MOTOR_SETS elbow_motor_y marks the belt sets whose CAD puts the motor in the upper-arm housing at the belt centre.
    # (Until W44a: elbow_motor_at = None for every set, so the 0.396 kg GIM8108-8 was booked on the forearm at the elbow.)
    elbow_motor_dz: float | None = _AM["elbow_belt_c"] if "elbow_motor_y" in _AM else None
    elbow_motor_y: float = _AM.get("elbow_motor_y", 0.0)
    pitch_module_mass: float = _AM["pitch_module_mass"] + LOAD_CHAIN_DM["pitch_module_mass"] + DETACH_FITS[DETACH_FIT]["pitch_dm"] + W26A_DM["pitch_module_mass"]    # W22a: + the V-band disc stack (LOAD_CHAIN_DM) + the outboard plane's longer hub (DETACH_FITS); ARM_MOTOR_SETS (D20). GIM6010: D24/D19 (2026-11-27, shoulder.masses 0.758 → 0.729): bolted cartridge + Oldham, no KX74 socket / torque fork, integral 60T, bolted pitch hub + outer wall. FROM CAD (loop 7; loop 8 lightening 0.81 → 0.76; loop 10 60T pulley 0.79, rnd/parts/shoulder.py): bracket, pitch shaft + 50T pulley + balancer lever +
                                       # KX-V ferrule, small hub + KX74 socket, bearings, spring/cable/pulley A, V-band clamp. Torso side.
    roll_stage_mass: float = _RD["roll_stage_mass"] + W26A_DM["roll_stage_mass"] + COVERS_DM["roll"] + YAW_AFTS[YAW_AFT]["roll_stage_dm"]      # W42b: + the PIP_YAW_AFT delta (0 off). W32a: + the yaw hood, skirt, front collar (ARM_COVERS). inline: ROLL_DRIVES. Belt: FROM CAD (loop 40, rnd/parts/roll.py masses(split=True)): ferrule, roll link + spring ring, roll shaft + split 72T + spring hub, D13 stage + KX74 socket, 2×61808. Loop 10: 0.58
    yaw_stage_mass: float = _RD["yaw_stage_mass"] + _AM.get("yaw_stage_dm", 0.0) + W26A_DM["yaw_stage_mass"] + YAW_AFTS[YAW_AFT]["yaw_stage_dm"]       # W42b: + the PIP_YAW_AFT delta (0 off). (+ ARM_MOTOR_SETS yaw_stage_dm: inline-yaw sets only) # inline: ROLL_DRIVES. Belt: FROM CAD (loop 40, incl. the A8 box walls): clevis + yaw block, yaw shaft + flange + split 40T + spring ring, D13 stage + KX74 socket, 2×61808. Loop 10: 0.47
    # Extra mass at the elbow axis when the motor is up the arm. 0 (W44a): the big pulley + hub + 2 × 61808 (+ the D26 stage; no
    # tensioner, fixed centre) are already in bone_mass_upper (arm.masses(): "elbow shaft + integral 62T / 44T", "bearings:
    # 2×61808 …", the belt line). The 0.12 kg ESTIMATE it held was for a long-belt motor near the yaw joint and would count them twice.
    elbow_hub_mass: float = 0.0
    wrist_pitch_range_deg: float = 120.0   # ±140 folded the hand into the forearm (collision study); ±120 is realistic and reaches more
    # Wrist roll ± range (2026-11-27, harness track finding): ±180° needs 432° of clock-spring capacity (× 1.2) and the 14–24 mm
    # palm annulus gives 302° (rnd/harness.py). r_out 27.5 would need an Ø55 cassette on a free r 14 hub, but the palm's axis
    # is taken (servo horn → dog → spindle in 2 × 61804), so the cassette could only go around the Ø38 bearing skirt (r_in 20 →
    # r_out 35.5, Ø74 vs the 46 mm hand) or under the gripper base (+≈ 17 mm of l_hand). The parallel-jaw gripper is
    # symmetric under 180°, so ±90° already reaches every jaw orientation; ±120° keeps 30° of overlap for unwinding → 288° needed.
    wrist_roll_range_deg: float = 120.0

    @property
    def elbow_motor_at(self) -> float | None:
        """Elbow motor centroid's distance from the shoulder pitch axis along the upper arm (m), or None = on the elbow axis.
        Derived (not a field) so it follows l_upper: the motor rides the elbow housing."""
        return None if self.elbow_motor_dz is None else self.l_upper - self.elbow_motor_dz


@dataclass
class Base:
    layout: str = "xdrive"         # xdrive (4 omni) — kiwi tip margin was only ~50 mm (twin v0)
    radius: float = 0.25           # shell radius
    wheel_radius_pos: float = 0.21 # wheel contact points from centre
    wheel_d: float = 0.1524        # 6" omni
    wheel_motor: str = "GIM6010-8"
    clearance: float = 0.025
    height: float = 0.13
    struct_mass: float = 4.479     # W41a (2026-11-30): + 0.7 g (plug flange + cam-lever hub / shaft, − deck rebate and coupling bore). W36c (2026-11-30): + belly posts, spacers, K1/bracket/clamp mounts → base ≈ 11.04 kg with the board pair (≤ 12, D35). W31b (2026-11-29): full A11 plate with the w0 arm (+47 g), trims −75 g, pod ribs +5 g, snap-on deck cover 221 g (PIP_DECK_PLATE=full, PIP_DECK_COVER=shell defaults in base.py) → base ≈ 10.19 kg (≤ 12, D35). W30a (2026-11-29): + A11 deck_plate 0.185 kg, deck −0.025, fasteners −0.011 → base ≈ 9.996 kg. W25d (2026-11-29) sliced audit: all printed base parts 3.76 kg (≈ 1.27 kg had been missing: belly + liners, caster guides, rim, hangers, cradles + lids) + fasteners 0.55 kg (D33 cut 237 → 153 screws) + metal; honest base ≈ 9.8 kg ≤ 10 (D33). Was 3.09 (W24b), 2.0 before
    shell_mass: float = 0.33       # FROM CAD: four skirt quarters
    electronics_mass: float = 0.35 # DC-DC, CAN, flow sensor, wiring, e-stop
    lidar_mass: float = 0.15
    coupling_mass: float = 0.25    # upper/base coupling + cam lever + connector
    battery_mass: float = 1.10     # loop 13: Lumenier NAV-class 6S 10 Ah 21700 pack 975 g + 30 A BMS + printed sleeve (was 1.5 ESTIMATE)
    battery_wh: float = 222.0
    # A10 v2 (2026-11-27, review finding 4: tip-over; rnd/tip.py). Mass moved / added low in the base:
    power_board_mass: float = 1.53 # W36c (2026-11-30): the W31a two-board stack (4-layer power board + logic board, C1, studs, heatsink bars, spacers) + K1, F1 + R5 bracket, two Al clamp angles with R1–R3/R7/TH1, FROM CAD (sizes ESTIMATE); was 0.75 ESTIMATE
    caster_r: float = 0.205        # D18b ball contact radius at the 4 diagonals (FROM CAD: the housing clears the skirt and the 45° dock-pad carrier)
    caster_float: float = 0.022    # D18b free stroke when released: clears a 15 mm threshold + 7 mm of pile (R4)
    caster_take_up: float = 0.001  # ESTIMATE: travel before a locked caster carries load (rod-lock bite ≈ 0.5 mm + printed guide ≈ 0.5 mm); bench-test
    caster_release: str = CASTER_RELEASE   # D29 #9: "four" | "cable" (CASTER_RELEASES above)
    caster_mass: float = CASTER_RELEASES[CASTER_RELEASE]["caster_mass"]      # D29 #9 switch ("four": 0.18). Each, ESTIMATE: D18b v2 (D26 skid foot): printed foot ≈ 0.03 + PTFE glide, 2 × Ø8 × 90 rods 0.07, steel top + lock plates 0.03, pull solenoid ≈ 0.05 (the 2" ball alone was 0.54 kg, not the 0.09 carried before)
    caster_flank: float = 44.3     # deg, FROM CAD (base.FLANK): the skid foot's cone flank, PTFE glide r 9.5 at z 2 → r 30 at z 22
    caster_mu: float = 0.15        # ESTIMATE: PTFE tape on the flank against a threshold edge (wood / aluminium), 0.1–0.2
    ballast_mass: float = 4.9      # FROM CAD (rnd/parts/base.py ballast(): 2 × 92 × 44.45 × 76.2 mm steel (D26: saw-cut 1-3/4 × 3" flat bar), 7.85 g/cm³ = 2 × 2.45 kg): removable, lifts out through two deck hatches; carried as its own pieces (R3)
    ballast_on: bool = True        # False = the robot without its ballast blocks (tip.py compares both)
    ballast_xyz: tuple = (-0.105, 0.0857, 0.0691)  # FROM CAD (base.BAL_X/Y/Z): centroid of the left block (the right one mirrors y), m from the base centre / floor
    power_board_xyz: tuple = (0.0348, -0.0189, 0.0634)  # W38a FROM CAD (bracket moved to the rear-left cell); W36c: board stack + chassis power parts centroid


@dataclass
class Upper:
    mast_w: float = 0.060          # square mast tube width
    lift_min: float = 0.35         # shoulder height (z) at lowest (reach sweep)
    lift_max: float = 1.05         # reach sweep: 0.95 -> 1.05
    spine_len: float = 1.06        # extrusion length
    spine_mass_per_m: float = 1.25 # loop 10 (rnd/mast.py): 60×60×2 Al square tube, torso sway 1.4 mm (2040 swayed 5.5 mm)
    lift_motor_mass: float = 1.48  # D24 v2 (2026-11-27): D50 Oldham +0.03. Lift v2 (2026-11-27, upper.masses): GIM6010-8 0.39 + printed bracket, cover, bolted can/cap 0.24 + D13 stage metal, belt 2.4 m, idler 0.20 (ESTIMATE) + A15 steel rack m1 10 × 10 × 800 mm 0.63 (FROM CAD volume × 7.85). Was 0.81 (KX cartridge, printed ratchet strip)
    lift_motor: str = "GIM6010-8"
    carriage_mass: float = 0.58    # FROM CAD: printed sleeve + 8×625 bearings + pawl + solenoid
    torso_struct_mass: float = 0.813 + DETACH_FITS[DETACH_FIT]["torso_dm"] + W26A_DM["torso_struct_mass"] # W22a: + the recess walls (DETACH_FITS); FROM CAD (upper.masses, lift v2: bottom at lift − 75, edge r 30; was 0.867): rounded two-piece body enclosing the pitch modules + electronics tray
    compute_mass: float = 0.45     # Pi 5 + Jetson option + CAN + DC-DC
    head_mass: float = 0.94 + W26A_DM["head_mass"]        # FROM CAD (looks pass) 0.82 + D11 (loop 28): 4.3" screen board ~90 g (ESTIMATE), shell +16 mm ~25 g, larger bezel ~8 g, − eye LEDs
    head_on_mast: bool = True      # owner suggestion (2026-11-25): head fixed on top of the spine; torso + arms ride the lift below it
    cable_mass: float = 0.25
    handle_mass: float = 0.0       # now part of the head bracket (FROM CAD)
    # Carry split: each arm detaches at its shoulder-pitch KX socket (one collar twist + a blind-mate plug).
    # The pitch cartridge, its stage and the spring stay on the torso; everything outboard is the "arm" piece.
    arms_detach: bool = True


@dataclass
class Design:
    arm: Arm = field(default_factory=Arm)
    base: Base = field(default_factory=Base)
    upper: Upper = field(default_factory=Upper)

    def copy(self, **changes) -> "Design":
        d = deepcopy(self)
        for k, v in changes.items():
            obj, attr = k.split(".")
            setattr(getattr(d, obj), attr, v)
        return d

    def to_dict(self):
        return asdict(self)


def with_hand(d: Design, kg: float, grasp_below: float | None = None) -> Design:
    """D36: copy of d with a fingered hand of `kg` (all-in) on the wrist-roll tool plane in place of the rack gripper
    (RACK_BELOW leaves: the gripper roll-up from gripper_mech_mass, the camera from wrist_cam_mass; arm_sizing / twin drop
    the gripper STS3215 when hand_mass > 0). The grasp point moves to the hand's (HAND_TOOL, or grasp_below m under the
    plane). kg = 0 returns d."""
    if kg <= 0:
        return d
    a = d.arm
    if a.hand_mass > 0:
        a = replace(a, hand_mass=0.0, gripper_mech_mass=a.gripper_mech_mass + RACK_BELOW["mech"], wrist_cam_mass=RACK_BELOW["cam"],
                    l_hand=GRIPPERS[GRIPPER]["l_hand"])
    t = HAND_TOOL
    return replace(d, arm=replace(a, hand_mass=kg, hand_com=t["plane"] + t["com_below"], l_hand=t["plane"] + (t["grasp_below"] if grasp_below is None else grasp_below),
                                  gripper_mech_mass=a.gripper_mech_mass - RACK_BELOW["mech"], wrist_cam_mass=a.wrist_cam_mass - RACK_BELOW["cam"]))


BASELINE = with_hand(Design(), HANDS[HAND])     # D36: PIP_HAND=none (default) leaves Design() as it is


def with_roll_drive(d: Design, drive: str) -> Design:
    """Copy of d with the shoulder-roll drive swapped (offset, yaw drop, actuator, stage masses from ROLL_DRIVES). The CAD
    (rnd/parts/roll.py, arm.py) follows PIP_ROLL_DRIVE at import, so analyses that read the CAD need the env var too."""
    v = ROLL_DRIVES[drive]
    j = dict(d.arm.joints)
    j["shoulder_roll"] = v["shoulder_roll"]
    keep = {k: v[k] for k in ("roll_offset_y", "yaw_drop", "roll_stage_mass", "yaw_stage_mass")}
    am = ARM_MOTOR_SETS[d.arm.arm_motors]                                   # inline-yaw sets: keep their yaw deltas
    keep["yaw_drop"] += am.get("yaw_drop_dm", 0.0)
    keep["yaw_stage_mass"] += am.get("yaw_stage_dm", 0.0)
    keep["roll_stage_mass"] += W26A_DM["roll_stage_mass"]                   # W26a: the CAD deltas ride on every drive, as in Arm's defaults
    keep["roll_stage_mass"] += COVERS_DM["roll"]                            # W32a: the covers too (same order as Arm's defaults)
    keep["yaw_stage_mass"] += W26A_DM["yaw_stage_mass"]
    keep["roll_stage_mass"] += YAW_AFTS[YAW_AFT]["roll_stage_dm"]             # W42b (0 off; same order as Arm's defaults)
    keep["yaw_stage_mass"] += YAW_AFTS[YAW_AFT]["yaw_stage_dm"]
    keep["bone_mass_upper"] = d.arm.bone_mass_upper - ROLL_DRIVES[d.arm.roll_drive]["bone_upper_dm"] + v["bone_upper_dm"]
    return replace(d, arm=replace(d.arm, roll_drive=drive, joints=j, **keep))


def with_arm_motors(d: Design, name: str) -> Design:
    """Copy of d with the D20 actuator set swapped (motors, ratios, elbow pulley, CAD masses from ARM_MOTOR_SETS). The CAD
    follows PIP_ARM_MOTORS at import, so analyses that read the CAD need the env var too."""
    v = ARM_MOTOR_SETS[name]
    j = dict(d.arm.joints)
    j["shoulder_pitch"], j["elbow"] = v["shoulder_pitch"], v["elbow"]
    keep = {k: v[k] for k in ("elbow_teeth", "elbow_belt_c", "bone_mass_upper", "pitch_module_mass")}
    # W22a: + the W21a load-chain hardware on every set, summed in the same order as Arm's defaults (bit-equal for the default set)
    keep["pitch_module_mass"] = v["pitch_module_mass"] + LOAD_CHAIN_DM["pitch_module_mass"] + DETACH_FITS[DETACH_FIT]["pitch_dm"]
    # Astra review #3 major 15 (2026-11-28): keep the roll drive's upper-bone delta (inline roll: +0.010 kg longer neck), as the
    # env-var path does (Arm.bone_mass_upper = _AM + _RD), so PIP_ARM_MOTORS=<set> and with_arm_motors(<set>) give the same arm.
    keep["bone_mass_upper"] += ROLL_DRIVES[d.arm.roll_drive]["bone_upper_dm"]
    keep["bone_mass_upper"] += LOAD_CHAIN_DM["bone_mass_upper"]
    keep["pitch_module_mass"] += W26A_DM["pitch_module_mass"]              # W26a: the CAD deltas on every set (same order as Arm's defaults)
    keep["bone_mass_upper"] += W26A_DM["bone_mass_upper"]
    keep["bone_mass_upper"] += COVERS_DM["upper"]                          # W32a
    keep["elbow_motor_dz"] = v["elbow_belt_c"] if "elbow_motor_y" in v else None   # W44a: the CAD elbow motor position (as Arm's defaults)
    keep["elbow_motor_y"] = v.get("elbow_motor_y", 0.0)
    old = ARM_MOTOR_SETS[d.arm.arm_motors]                                  # inline-yaw sets (inline study): yaw actuator + deltas
    j["upper_yaw"] = v.get("upper_yaw") or (("GIM6010-8", 2.0) if "upper_yaw" in old else d.arm.joints["upper_yaw"])
    keep["yaw_stage_mass"] = d.arm.yaw_stage_mass - old.get("yaw_stage_dm", 0.0) + v.get("yaw_stage_dm", 0.0)
    keep["yaw_drop"] = d.arm.yaw_drop - old.get("yaw_drop_dm", 0.0) + v.get("yaw_drop_dm", 0.0)
    return replace(d, arm=replace(d.arm, arm_motors=name, joints=j, **keep))
