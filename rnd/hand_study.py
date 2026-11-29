"""Hand capability study (W23a, owner 2026-11-28: "I'm very dubious that the hand will be able to handle the actual
useful tasks").  python -m rnd.hand_study [--sim] [--trials N]

A study, not a redesign: rnd/parts/hand.py is read, never changed. Sections (docs/rnd/hand_study.md):
1. benchmark of public grippers and hands (BENCH, cited; web research 2026-11-28)
2. task requirements per use case (TASKS → requirements())
3. the current gripper from its CAD: jaw range (build123d collision sweep), opening and pad angle (2-D section of the
   CAD fingers), grip force from the STS3215 torque and the lever, holding heat, fin-ray conformity (2-D frame FEA of the
   finger's walls and ribs), table reach (tessellated CAD tilted by the wrist pitch) and the D21 hook
4. MuJoCo grasp trials (rnd/hand_sim/): the current gripper and the alternatives under pose noise (cached in
   docs/rnd/hand_sim.json; --sim re-runs them)
5. recommendation (text in the report)

Units: mm, N, N·m in this file unless named otherwise. Numbers without a source are marked ESTIMATE.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
DOCS = ROOT / "docs" / "rnd"
IMG = DOCS / "img"

# ----------------------------------------------------------------------------------------------- 1. benchmark
# Each row: what the source says; "ESTIMATE" where a number was not found in a source. Sources were read through web
# search summaries on 2026-11-28 (arxiv.org and github.io could not be fetched from this session).
BENCH = [
    dict(name="ALOHA 2 follower gripper", opening="≈ 70–80 mm (ESTIMATE; ViperX-300 carriage centres 42–114 mm)",
         force="27.9 N (ALOHA 1: 12.8 N)", actuator="Dynamixel XM430-W350, rail (linear guides)", motion="parallel",
         finger="3-D printed CF-nylon fingers that flex under load, grip tape, flat thin tips (ALOHA 1 tips were rounded and "
                "struggled with small objects)", mass="≈ 0.3 kg (ESTIMATE)", cost="≈ $300 (ESTIMATE, parts)",
         tasks="ALOHA Unleashed: hang a shirt, tie shoelaces, insert gears, stack kitchen items; Mobile ALOHA: wipe wine "
               "(95 %), cook shrimp (40 %), push chairs, call an elevator",
         src=["https://arxiv.org/abs/2405.02292", "https://aloha-2.github.io", "https://arxiv.org/abs/2410.13126",
              "https://arxiv.org/abs/2401.02117",
              "https://docs.trossenrobotics.com/interbotix_xsarms_docs/specifications/avx300s.html"]),
    dict(name="UMI gripper (Chi et al. 2024)", opening="≈ 80 mm (ESTIMATE; robot side WSG-50: 110 mm stroke)",
         force="WSG-50: 5–80 N", actuator="hand trigger + spring (data collection); Weiss WSG-50 servo-electric on the robot",
         motion="parallel", finger="TPU 95A soft fin-ray fingers ('rib-like pattern keeps the tip rigid while conforming'); "
                                   "passive compliance replaces force control on a UR5",
         mass="WSG-50 1.2 kg; handheld 0.78–0.9 kg", cost="WSG-50 ≈ $5–6k (ESTIMATE); printed fingers ≈ $5",
         tasks="cup arrangement, dish washing, bimanual cloth (sweater) folding, dynamic tossing; ≈ 70 % out-of-distribution",
         src=["https://arxiv.org/abs/2402.10329", "https://umi-gripper.github.io",
              "https://weiss-robotics.com/servo-electric/wsg-series-test/product/wsg/", "https://arxiv.org/pdf/2504.06156"]),
    dict(name="SO-100 / SO-101 (LeRobot)", opening="≈ 0–90 mm jaw tips (ESTIMATE from the CAD class; not published)",
         force="not published; STS3215 2.94 N·m stall on a ≈ 0.08–0.1 m jaw ⇒ ≈ 30 N at the tips (ESTIMATE); LeRobot caps the "
               "gripper at 50 % torque / 50 % current, 25 % overload torque against burnout",
         actuator="Feetech STS3215 (345:1), jaw on the horn", motion="pivoting (fixed jaw + moving jaw), jaws meet at the tips",
         finger="rigid printed PLA, long tapered jaws, optional TPU tips", mass="≈ 0.1 kg (ESTIMATE)", cost="≈ $20 servo + print",
         tasks="pick-place, stacking, sorting (SmolVLA); single-arm cloth folding 40–60 % (ACT, 267 demos, community); "
               "LeHome Challenge ICRA 2026 bimanual garment folding 40–53 % (SmolVLA, simulation)",
         src=["https://github.com/TheRobotStudio/SO-ARM100", "https://www.mintlify.com/huggingface/lerobot/robots/so-101",
              "https://kjyothiswaroop.github.io/project/lehome-challenge/"]),
    dict(name="Robonine SO-ARM parallel gripper", opening="84 mm stroke", force="not published",
         actuator="Feetech STS3215, rack and pinion on Ø6 guide rods", motion="parallel",
         finger="printed PETG/PLA", mass="≈ 0.15 kg (ESTIMATE)", cost="≈ $62 BOM",
         tasks="drop-in for SO-100/101 (LeRobot policies)",
         src=["https://raw.githubusercontent.com/roboninecom/SO-ARM100-101-Parallel-Gripper/main/docs/specifications.md"]),
    dict(name="XLeRobot", opening="as SO-101", force="as SO-101", actuator="2 × SO-101 arms (STS3215) on a LeKiwi base",
         motion="pivoting (SO-101 jaws)", finger="SO-101", mass="robot ≈ 12 kg", cost="≈ $660 whole robot",
         tasks="household demos (self-reported); no laundry-folding result found",
         src=["https://github.com/Vector-Wangel/XLeRobot", "https://xlerobot.readthedocs.io"]),
    dict(name="Hello Robot Stretch (Compliant Gripper / Gripper 3)", opening="not published ('large aperture', +40 % on Gripper 3); "
                                                                       "Stretch 4: 200 mm", force="not published (payload 2 kg)",
         actuator="Dynamixel XL430-W250 driving a spring grasper (non-linear kinematics)", motion="pivoting compliant fingers",
         finger="compliant fingers, rubber fingertips, ArUco tags; D405 camera at the fingertips", mass="240 g",
         cost="whole robot ≈ $25k (ESTIMATE)", tasks="home fetch / tidy, assistive (pick from floor, drawers, doors with the "
                                                       "Dex Wrist)",
         src=["https://hello-robot.com/stretch-3-whats-new",
              "https://docs-arch.hello-robot.com/0.3/hardware/hardware_guide_stretch_3/",
              "https://hello-robot.com/wp-content/uploads/2026/05/HelloRobot-DataSheet-Stretch-4-Rev5_AsLaunched.pdf"]),
    dict(name="Robotiq 2F-85", opening="85 mm", force="20–235 N", actuator="DC motor, adaptive linkage (self-locking)",
         motion="parallel (pinch) / encompassing (adaptive)", finger="rigid aluminium + silicone pads", mass="0.9 kg",
         cost="≈ $5,000–5,800", tasks="the reference industrial/cobot gripper (DROID, many π0 / Open-X datasets)",
         src=["https://robotiq.com/hubfs/Product-sheets/Adaptive%20Grippers/2F_Adaptive_Grippers_ProductSheet_KOR.pdf",
              "https://palletizing.robotiq.com/buy-robotiq-grippers-direct-adaptive-plug-and-play-cobot-grippers"]),
    dict(name="AgileX PiPER gripper", opening="0–70 mm", force="40 N rated / 50 N max", actuator="integrated BLDC, CAN, 24 V",
         motion="parallel", finger="rigid, flat pads", mass="0.5 kg", cost="≈ $300–500 (ESTIMATE)",
         tasks="low-cost VLA arms (ALOHA-like bimanual sets)",
         src=["https://www.generationrobots.com/en/404354-gripper-for-piper-robotic-arm-agilex.html"]),
    dict(name="Source Robotics SSG-48", opening="0–48 mm", force="5–80 N (adjustable)", actuator="BLDC + CAN, 12–24 V",
         motion="parallel", finger="PETG, swappable (soft fingers option)", mass="0.4 kg", cost="kit (price not found)",
         tasks="open-source cobot gripper (PAROL6)", src=["https://hackaday.io/project/195388"]),
    dict(name="LEAP Hand", opening="hand (16 DoF)", force="not found (paper: 'large torques over long durations')",
         actuator="16 × Dynamixel (XC330-class), 5 V", motion="4-finger anthropomorphic", finger="printed links, soft pads",
         mass="≈ 0.6 kg (ESTIMATE)", cost="≈ $2,000", tasks="in-hand rotation, dexterous teleop research",
         src=["https://arxiv.org/abs/2309.06440", "https://www.cs.cmu.edu/news/2023/leap-hand"]),
    dict(name="Pollen AmazingHand", opening="hand (8 DoF, 4 fingers)", force="small (8 × SCS0009 micro servos)",
         actuator="8 × Feetech SCS0009", motion="4-finger", finger="printed, soft covers", mass="≈ 0.4 kg (without servos)",
         cost="< $200", tasks="gestures, light grasps (research/prototyping)",
         src=["https://huggingface.co/blog/pollen-robotics/amazing-hand", "https://wiki.seeedstudio.com/hand_amazinghand/"]),
    dict(name="Cloth folding: SpeedFolding (ABB YuMi)", opening="YuMi servo gripper ≈ 50 mm (ESTIMATE)",
         force="≈ 20 N (ESTIMATE)", actuator="YuMi servo gripper", motion="parallel",
         finger="fingertips extended with small 3-D printed teeth; a thin sponge mat on the table lets the tips get under the cloth",
         mass="–", cost="–", tasks="garment smoothing + folding 93 %, 30–40 folds/h; grasp success > 96 %",
         src=["https://arxiv.org/abs/2208.10552"]),
    dict(name="Cloth folding: π0 (Physical Intelligence)", opening="ARX / Trossen parallel grippers (≈ 70–80 mm, ESTIMATE)",
         force="–", actuator="servo parallel jaws", motion="parallel", finger="thin flat fingers",
         mass="–", cost="arms ≈ $3–10k", tasks="laundry: unload a dryer, carry the hamper, fold shirts (bimanual ARX, UR5e, mobile Trossen)",
         src=["https://www.pi.website/blog/pi0", "https://arxiv.org/abs/2410.24164"]),
]
BENCH_TAKEAWAYS = [
    "Every published cloth-folding and dish result we found uses a **parallel** jaw (ALOHA, UMI/WSG-50, YuMi, ARX/Trossen, "
    "Robotiq) with **thin, flat fingertips that meet**; SpeedFolding even adds teeth and a soft mat so the tips get under cloth.",
    "The cheapest proven parallel jaws on our servo already exist: the Robonine SO-ARM gripper (STS3215, rack and pinion, "
    "84 mm, ≈ $62 BOM) and Pollen's Pinc'Open (≈ €25, Reachy 2 gripper derivative).",
    "Fin-ray TPU fingers work when they are **long and slender** (UMI) and are known to be weak against out-of-plane "
    "twist (Crooks et al. 2016: +40 % payload, 'poor out-of-plane'); a 2025 study found TPU 95A too stiff to conform for "
    "delicate items.",
    "Grip force of the proven low-cost jaws: 13–28 N (ALOHA 1/2), 40–50 N (PiPER), up to 80 N (SSG-48, WSG-50). "
    "Multi-finger hands (LEAP, AmazingHand) buy dexterity, not strength, and none of them is shown folding laundry "
    "or carrying a basket at our cost.",
]

# ----------------------------------------------------------------------------------------------- 2. task requirements
G = 9.81
CLEAR = 8.0      # mm per side for the approach: pose error ± 5 mm (perception ESTIMATE; arm 0.9 mm, accuracy.md) + 3 mm
SF = 2.0         # safety factor on friction holds (ESTIMATE; dynamic carry ≈ 0.5 g on top of 1 g is inside it)
# Objects: size grasped (mm), mass (kg), friction pad↔object (TPU / grip tape on the surface; ESTIMATE ranges), grasp kind
#   kind "pinch": load shears the pads (2 contacts: N = SF·m·g/(2 μ), SF covers ≈ 1 g of acceleration); "moment": the
#   COM sits off the grip, a moment M about an axis in the pad plane: holding the object level needs the pads to make a
#   couple over the contact depth d, N ≈ SF·M/(d/2) (letting it swing to hang needs only the pinch value); "hook": the
#   load hangs on a rigid hook, the jaw only retains; "pull": a pull force F along the pads
TASKS = [
    # name, use case, width mm, mass kg, mu, kind, extra (force N / moment N·m), tip need, parallel need, notes
    ("sock (floor)", "floor pickup / laundry", 4, 0.05, 0.7, "pinch", 0, "≤ 2 mm tip meets the floor", "yes",
     "thin and soft: the tips must meet at floor level"),
    ("towel edge on a table", "fold the laundry", 3, 0.4, 0.7, "pinch", 0, "≤ 2 mm tips that meet on the table", "yes",
     "lift a corner of a 0.4 kg bath towel; flinging ×1.5 more"),
    ("T-shirt (shoulder seam)", "fold the laundry", 3, 0.2, 0.7, "pinch", 0, "≤ 2 mm tips that meet", "yes", "regrasp in the air"),
    ("mug body Ø 82", "kitchen / tidy", 82, 0.35, 0.5, "pinch", 0, "–", "helps", "ceramic, glazed (μ 0.5)"),
    ("mug rim (wall 5 mm)", "kitchen / dishwasher", 5, 0.35, 0.5, "moment", (0.35 * G * 0.045, 15), "≤ 4 mm finger inside the cup", "yes",
     "one finger inside; COM 45 mm off the pinch; level over 15 mm of contact"),
    ("mug handle (loop 12 × 25)", "kitchen", 12, 0.6, 0.5, "moment", (0.6 * G * 0.06, 12), "finger through the loop (≤ 20 mm)", "no",
     "full mug held level by a pinch on the handle is hard (0.35 N·m over a 12 mm bar); a finger through the loop needs no friction"),
    ("1 L bottle, full, by the neck Ø 30", "kitchen / fetch", 30, 1.1, 0.5, "pinch", 0, "–", "no", "PET, wet-ish (μ 0.5)"),
    ("1 L bottle, full, by the body Ø 85", "fetch", 85, 1.1, 0.5, "pinch", 0, "–", "helps", ""),
    ("TV remote, flat on a table (48 × 22)", "fetch / tidy", 48, 0.15, 0.6, "pinch", 0, "tips 10 mm above the table", "helps", ""),
    ("shoe (heel counter wall 6 mm)", "floor pickup / tidy", 6, 0.45, 0.6, "moment", (0.45 * G * 0.10, 20), "≤ 5 mm finger into the heel", "helps",
     "pinch the heel wall; letting it swing to hang is fine for tidying"),
    ("dinner plate rim, in a rack (3 mm)", "kitchen / dishwasher", 3, 0.55, 0.4, "pinch", 0, "tips that meet", "yes",
     "vertical in a rack; flat on a table it needs a slide-to-edge first"),
    ("fork / spoon flat on a table (3 × 22)", "kitchen / tidy", 3, 0.05, 0.5, "pinch", 0, "≤ 2 mm tips that meet on the table", "yes", ""),
    ("glass inverted in the upper rack Ø 75", "dishwasher", 75, 0.25, 0.4, "pinch", 0, "–", "helps", "wet glass μ 0.4"),
    ("stick vacuum handle Ø 36 (2.5 kg, 2 hands)", "vacuum (deck)", 36, 2.5 / 2, 0.6, "pull", 25.0, "–", "no",
     "per hand: half the weight along a 60° wand + 25 N push/pull (ESTIMATE); a triggerless model (button) is assumed"),
    ("drawer bar handle Ø 12, 30 mm stand-off", "kitchen / shelves", 12, 0.0, 0.6, "pull", 30.0, "finger behind the bar (≤ 20 mm)", "no",
     "pull 30 N (ESTIMATE; ADA's operable-part limit is 22 N)"),
    ("door lever Ø 18", "fetch (rooms)", 18, 0.0, 0.6, "pull", 25.0, "–", "no", "press down ≈ 20 N (push, no grasp), pull the door 22–25 N"),
    ("laundry basket handle slot (R2d)", "laundry basket", 4, 4.54, 0.0, "hook", 4.54 * G * 1.5, "rigid hook ≥ 8 mm deep", "no",
     "D21: 4.5 kg per hand × 1.5 dynamic on the hook; the jaw only retains"),
]


def requirements():
    rows = []
    for name, use, w, m, mu, kind, extra, tip, par, note in TASKS:
        opening = w + 2 * CLEAR
        n_level = None
        if kind == "pinch":
            n_req = SF * m * G / (2 * mu) if m else 0.0
        elif kind == "moment":       # swing-to-hang needs the pinch value; level needs a couple over the contact depth
            M, depth = extra
            n_req = SF * m * G / (2 * mu)
            n_level = SF * M / (depth / 2 * 1e-3)
        elif kind == "pull":         # force along the pads (+ half the vacuum's weight along a 60° wand)
            f = extra + (m * G * math.sin(math.radians(60)) if m else 0.0)
            n_req = SF * f / (2 * mu)
        else:                         # hook: the jaw only has to keep the bar in the hook
            n_req = 5.0
        rows.append(dict(name=name, use=use, width=w, opening=round(opening), mass=m, mu=mu, kind=kind,
                         n_req=round(n_req, 1), n_level=None if n_level is None else round(n_level), tip=tip, parallel=par, note=note,
                         hook_load=round(extra, 1) if kind == "hook" else None))
    return rows


# ----------------------------------------------------------------------------------------------- 3. current gripper
STS = dict(stall=2.94, rated=0.98, i_stall=2.7, i_idle=0.18, v=12.0)    # rnd/specs/actuators.yaml (STS3215-C018)
# Holding heat (ESTIMATE): winding R ≈ V / I_stall = 4.4 Ω; servo case-to-air ≈ 20 K/W (small cored motor in a closed
# plastic case, ESTIMATE); allow 40 K rise in a 30 °C room → ≈ 2 W in the winding.
R_W, RTH, DT_OK = STS["v"] / STS["i_stall"], 20.0, 40.0
LEROBOT_CAP = 0.5        # LeRobot SO-101 gripper: Max_Torque_Limit 500 (50 %), Protection_Current 250 (50 %), Overload_Torque 25 %


def cad_geometry():
    """The gripper section in the hand frame (x toward the fixed jaw, z along the hand, mm), read from rnd/parts/hand.py
    (the same expressions gripper_parts() uses), with the jaw range from a build123d collision sweep."""
    from build123d import Pos, Rot
    from .parts import hand as h
    zf = h.wrist_roll_face_z()
    zb = zf - h.SPINDLE_DROP
    zs = zb - 10 - 13.0                      # gripper_parts(): servo shaft height
    sx = -24.0                               # gripper_parts(): shaft x
    tip = -h.L_HAND - zs
    parts = {n: p for n, p, _ in h._gripper_parts_pivot(0.0)}
    fr_fixed = parts["finray_fixed"].bounding_box()
    geo = dict(shaft=(sx, zs), L_hand=h.L_HAND,
               moving=[(4.5, -25.0), (4.5 - 18, -25.0), (4.5, tip - 12)],               # fin_ray(-25, tip-12, 4.5, 18, +1), jaw frame
               fixed=[(fr_fixed.min.X, fr_fixed.max.Z), (fr_fixed.max.X, fr_fixed.max.Z), (fr_fixed.min.X, fr_fixed.min.Z)],
               hook_foot=(21.0 - h.HOOK["reach"], -h.L_HAND - 12 - h.HOOK["lip"], 21.0 + 18.0 + 0.5 + h.HOOK["t"], -h.L_HAND - 12),
               pad_z=(-h.L_HAND + 2 - 7, -h.L_HAND + 2 + 7))
    # collision sweep of the moving jaw against everything else on the hand
    jaw0 = parts["jaw_moving"]
    others = {k: v for k, v in parts.items() if k != "jaw_moving"}
    others["palm"] = h.palm()

    def hits(th):
        R = Pos(sx, 0, zs) * Rot(0, -th, 0) * Pos(-sx, 0, -zs)
        jw = R * jaw0
        return [k for k, v in others.items() if (jw & v).volume > 0.05]

    def limit(a, b):          # a free, b blocked
        for _ in range(12):
            m = (a + b) / 2
            a, b = (a, m) if hits(m) else (m, b)
        return a, hits(b)
    close, close_by = limit(40.0, 60.0)
    open_, open_by = limit(-90.0, -100.0)
    fr_m0 = Pos(sx, 0, zs) * (Pos(0, 8, 0) * h.fin_ray(-25.0, tip - 12, 4.5, 18, 28, +1))
    fixed = parts["finray_fixed"] + parts["pad_fixed"]
    check = {}
    for th in (0.0, 25.0, 40.0, round(close, 1)):
        R = Pos(sx, 0, zs) * Rot(0, -th, 0) * Pos(-sx, 0, -zs)
        check[th] = round((R * fr_m0).distance_to(fixed), 2)
    geo.update(close=round(close, 1), close_by=close_by, open=round(open_, 1), open_by=open_by, cad_gap=check)
    return geo


def _moving_poly(geo, th):
    from shapely.geometry import Polygon
    sx, zs = geo["shaft"]
    c, s = math.cos(math.radians(th)), math.sin(math.radians(th))
    return Polygon([(sx + x * c - z * s, zs + x * s + z * c) for x, z in geo["moving"]])


def _fixed_poly(geo, hook=True):
    from shapely.geometry import Polygon, box
    p = Polygon(geo["fixed"])
    if hook:
        x0, z0, x1, z1 = geo["hook_foot"]
        p = p.union(box(x0, z0, x1, z1))
    return p


def kinematics(geo):
    """Opening, closing arc and pad angle from the 2-D section (validated against the CAD distances in geo['cad_gap'])."""
    from shapely.geometry import Point, LineString
    sx, zs = geo["shaft"]
    fx = geo["fixed"][0][0]
    z_tip_fixed = geo["fixed"][2][1]
    out = dict(range=(geo["open"], geo["close"]), shaft=geo["shaft"])
    out["gap_2d"] = {th: round(_moving_poly(geo, th).distance(_fixed_poly(geo, hook=False)), 2) for th in geo["cad_gap"]}
    tipj = geo["moving"][2]
    r_tip = math.hypot(*tipj)
    out["r_tip"] = round(r_tip, 1)
    # thinnest object the jaws can pinch at each height (z above the fixed fingertip): the moving finger can reach
    # x ≤ sx + r_tip·cos(asin(dz/r)) at height z, inside its range
    prof = []
    for dz in np.arange(0, 40.1, 2.0):
        z = z_tip_fixed + dz
        line = LineString([(fx - 80, z), (fx, z)])
        best = None
        for th in np.arange(geo["open"], geo["close"] + 0.01, 0.5):
            mp = _moving_poly(geo, th)
            seg = mp.intersection(line)
            if not seg.is_empty:
                xm = seg.bounds[2]
                best = fx - xm if best is None else min(best, fx - xm)
        prof.append((round(float(dz), 1), None if best is None else round(best, 1)))
    out["min_gap_vs_height"] = prof
    # the moving fingertip's track (θ: x, z) and the opening at the grasp point z = −L_hand
    out["tip_track"] = []
    for th in (geo["open"], -60, -40, -20, 0, 20, 40, geo["close"]):
        c, s = math.cos(math.radians(th)), math.sin(math.radians(th))
        x, z = sx + tipj[0] * c - tipj[1] * s, zs + tipj[0] * s + tipj[1] * c
        out["tip_track"].append(dict(th=th, x=round(x, 1), z=round(z, 1), gap_x=round(fx - x, 1), above_fixed_tip=round(z - z_tip_fixed, 1)))
    # graspable cylinders (axis along y): the hand puts the fixed face on the object; the jaw closes onto it.
    cyl = []
    for D in (5, 10, 15, 20, 30, 40, 50, 60, 70, 82):
        r = D / 2
        best = None
        for zc in np.arange(z_tip_fixed + 2, geo["fixed"][0][1] + r, 1.0):
            if zc - 0 < z_tip_fixed - r:
                continue
            c = Point(fx - r, zc)
            if c.distance(_fixed_poly(geo, hook=True)) < r - 0.3:      # overlaps the hook foot
                continue
            ths = np.arange(geo["open"], geo["close"] + 0.01, 0.5)
            dist = [ _moving_poly(geo, t).distance(c) - r for t in ths]
            if dist[0] < 0:                                            # does not fit even fully open
                continue
            k = next((i for i, d in enumerate(dist) if d <= 0.3), None)
            if k is None:
                continue
            th = float(ths[k])
            mp = _moving_poly(geo, th)
            # contact point and its lever about the shaft (normal force along centre ← contact)
            from shapely.ops import nearest_points
            pc = nearest_points(mp, c)[0]
            n = np.array([c.x - pc.x, c.y - pc.y]); n /= np.linalg.norm(n) + 1e-9
            arm = abs((pc.x - sx) * n[1] - (pc.y - zs) * n[0])
            cand = dict(D=D, zc_above_tip=round(float(zc - z_tip_fixed), 1), th=round(th, 1), wedge=round(th, 1), arm=round(arm, 1),
                        contact_above_tip=round(float(pc.y - z_tip_fixed), 1),
                        eject_mu=round(math.tan(math.radians(abs(th) / 2)), 2) if th < 0 else 0.0,
                        f_rated=round(STS["rated"] * 1e3 / arm, 1), f_stall=round(STS["stall"] * 1e3 / arm, 1),
                        f_cap=round(LEROBOT_CAP * STS["stall"] * 1e3 / arm, 1))
            # prefer the lowest grasp (closest to the fingertips) that works
            if best is None or cand["zc_above_tip"] < best["zc_above_tip"]:
                best = cand
        cyl.append(best or dict(D=D, zc_above_tip=None))
    out["cylinders"] = cyl
    return out


def force_thermal():
    """Grip force at the pad from the STS3215 torque over the contact lever (face contact 25–44.6 mm from the shaft
    along the face normal), and the torque the servo can hold without overheating (ESTIMATE thermal model above)."""
    rows = []
    for lab, tau in (("stall (12 V, datasheet)", STS["stall"]), ("LeRobot gripper cap 50 %", LEROBOT_CAP * STS["stall"]),
                     ("rated (continuous, datasheet)", STS["rated"])):
        rows.append(dict(case=lab, tau=round(tau, 2), f_root=round(tau / 0.025, 1), f_tip=round(tau / 0.0446, 1)))
    # holding: I ≈ I_idle + (I_stall − I_idle)·τ/τ_stall (ESTIMATE, linear), winding heat I²R
    hold = []
    for tau in (0.25, 0.5, 0.75, 1.0, 1.47, 2.94):
        i = STS["i_idle"] + (STS["i_stall"] - STS["i_idle"]) * tau / STS["stall"]
        p = i * i * R_W
        hold.append(dict(tau=tau, i=round(i, 2), p=round(p, 1), dT=round(p * RTH), ok=p * RTH <= DT_OK,
                         f_mid=round(tau / 0.035, 1)))
    tau_ok = max(t["tau"] for t in hold if t["ok"])
    # continuous torque from the thermal limit (solve I²R·Rth = ΔT)
    i_ok = math.sqrt(DT_OK / RTH / R_W)
    tau_cont = (i_ok - STS["i_idle"]) / (STS["i_stall"] - STS["i_idle"]) * STS["stall"]
    return dict(rows=rows, hold=hold, tau_cont=round(tau_cont, 2), f_cont_mid=round(tau_cont / 0.035, 1),
                f_cont_tip=round(tau_cont / 0.0446, 1), backdrive="345:1 spur train: back-drivable by hand when unpowered, "
                "≈ 0.2–0.4 N·m (ESTIMATE) → ≈ 5–15 N left on the pads at an e-stop (servo power is behind the contactor, A5)")


# ---------------------------------------------------------------- fin-ray conformity: 2-D frame FEA (walls + ribs)
E_TPU = 26.0      # MPa, TPU 95A tensile modulus (Ultimaker TPU 95A TDS ≈ 26 MPa; ESTIMATE, brands 10–30)


def finray_fea(L, Dp, b=28.0, w=1.6, t_rib=1.2, ribs=5, R=15.0, z_load=0.5, F_target=20.0, n_wall=40):
    """Linear 2-D Euler-Bernoulli frame of a fin-ray finger (front wall x = 0 from z 0 to −L, back wall from (−Dp, 0) to the
    tip, ribs rising 12° toward the back as hand.fin_ray), base clamped, a rigid cylinder of radius R pressed into the
    front face at z = −z_load·L until the contact force is F_target. Returns the contact length, tip motion and stiffness.
    Contact: active-set on the front-wall nodes (no friction). Small displacements: indicative only."""
    nodes, elems = [], []

    def node(x, z):
        for i, (a, c) in enumerate(nodes):
            if abs(a - x) < 1e-6 and abs(c - z) < 1e-6:
                return i
        nodes.append((x, z)); return len(nodes) - 1
    zr = [-L * k / (ribs + 1) for k in range(1, ribs + 1)]
    # rib ends on the back wall: back wall x(z) = −Dp·(1 + z/L); rib from (0, z0) rising tan 12° toward −x
    tn = math.tan(math.radians(12))
    rib_back = []
    for z0 in zr:     # solve x = −Dp(1 + z/L), z = z0 + tn·(−x)  → x = −Dp(1 + (z0 − tn x)/L)
        x = -Dp * (1 + z0 / L) / (1 - Dp * tn / L)
        rib_back.append((x, z0 - tn * x))
    fz = sorted(set([0.0, -L] + zr + [-L * k / n_wall for k in range(n_wall + 1)]), reverse=True)
    front = [node(0.0, z) for z in fz]
    for a, c in zip(front[:-1], front[1:]):
        elems.append((a, c, w))
    bz = sorted(set([0.0, -L] + [p[1] for p in rib_back] + [-L * k / n_wall for k in range(n_wall + 1)]), reverse=True)
    back = [node(-Dp * (1 + z / L), z) for z in bz]
    for a, c in zip(back[:-1], back[1:]):
        elems.append((a, c, w))
    elems.append((front[0], back[0], 2 * w))         # top (base) edge
    for z0, (xb, zb) in zip(zr, rib_back):
        a, c = node(0.0, z0), node(xb, zb)
        pts = [nodes[a]] + [(xb * k / 4, z0 + (zb - z0) * k / 4) for k in range(1, 4)] + [nodes[c]]
        ids = [a] + [node(*p) for p in pts[1:-1]] + [c]
        for u, v in zip(ids[:-1], ids[1:]):
            elems.append((u, v, t_rib))
    n = len(nodes)
    K = np.zeros((3 * n, 3 * n))
    for a, c, t in elems:
        (x1, z1), (x2, z2) = nodes[a], nodes[c]
        le = math.hypot(x2 - x1, z2 - z1)
        cs, sn = (x2 - x1) / le, (z2 - z1) / le
        EA, EI = E_TPU * b * t, E_TPU * b * t ** 3 / 12
        k = np.array([[EA / le, 0, 0, -EA / le, 0, 0],
                      [0, 12 * EI / le ** 3, 6 * EI / le ** 2, 0, -12 * EI / le ** 3, 6 * EI / le ** 2],
                      [0, 6 * EI / le ** 2, 4 * EI / le, 0, -6 * EI / le ** 2, 2 * EI / le],
                      [-EA / le, 0, 0, EA / le, 0, 0],
                      [0, -12 * EI / le ** 3, -6 * EI / le ** 2, 0, 12 * EI / le ** 3, -6 * EI / le ** 2],
                      [0, 6 * EI / le ** 2, 2 * EI / le, 0, -6 * EI / le ** 2, 4 * EI / le]])
        T = np.zeros((6, 6))
        T[0, 0] = T[1, 1] = T[3, 3] = T[4, 4] = cs
        T[0, 1] = T[3, 4] = sn
        T[1, 0] = T[4, 3] = -sn
        T[2, 2] = T[5, 5] = 1
        kg = T.T @ k @ T
        idx = [3 * a, 3 * a + 1, 3 * a + 2, 3 * c, 3 * c + 1, 3 * c + 2]
        K[np.ix_(idx, idx)] += kg
    fixed = [i for i, (x, z) in enumerate(nodes) if abs(z) < 1e-9]
    free = np.array([d for i in range(n) for d in (3 * i, 3 * i + 1, 3 * i + 2) if i not in fixed])
    zl = -z_load * L
    front_nodes = [i for i, (x, z) in enumerate(nodes) if abs(x) < 1e-9 and z < -1e-9]

    def solve(delta):
        """Cylinder centre at (R − delta, zl): penetration gap g_i = |p_i − c| − R. Active nodes get u·n = −g0 (penalty)."""
        c = np.array([R - delta, zl])
        kp = 1e3 * E_TPU * b
        geo_ = {i: (np.array(nodes[i]) - c) for i in front_nodes}
        active = {i for i in front_nodes if np.linalg.norm(geo_[i]) < R}
        u = np.zeros(3 * n)
        fi = {}
        for _ in range(40):
            Kp = K.copy(); f = np.zeros(3 * n)
            for i in active:
                d = geo_[i]; g0 = np.linalg.norm(d) - R; nn = d / np.linalg.norm(d)
                dof = [3 * i, 3 * i + 1]
                Kp[np.ix_(dof, dof)] += kp * np.outer(nn, nn)
                f[dof] += -kp * g0 * nn
            u = np.zeros(3 * n)
            u[free] = np.linalg.solve(Kp[np.ix_(free, free)], f[free])
            fi = {i: -kp * (np.dot(u[3 * i:3 * i + 2], geo_[i] / np.linalg.norm(geo_[i])) + np.linalg.norm(geo_[i]) - R) for i in active}
            new = {i for i in active if fi[i] > 0}
            for i in front_nodes:
                if i not in active and np.linalg.norm(np.array(nodes[i]) + u[3 * i:3 * i + 2] - c) < R - 1e-4:
                    new.add(i)
            if new == active:
                break
            active = new
        F = sum(fi.get(i, 0.0) for i in active)
        zs = [nodes[i][1] for i in active]
        return F, (max(zs) - min(zs)) if zs else 0.0, u, len(active)
    lo, hi = 0.0, 0.2
    while solve(hi)[0] < F_target and hi < 20:
        lo, hi = hi, hi * 2
    for _ in range(30):
        mid = (lo + hi) / 2
        (lo, hi) = (mid, hi) if solve(mid)[0] < F_target else (lo, mid)
    F, span, u, na = solve(hi)
    tip_i = min(front_nodes, key=lambda i: nodes[i][1])
    li = min(front_nodes, key=lambda i: abs(nodes[i][1] - zl))
    chord = 2 * math.sqrt(max(0.0, 2 * R * hi - hi * hi))             # what a rigid flat face would touch at the same indentation
    return dict(L=L, Dp=Dp, R=R, F=round(float(F), 1), indent=round(hi, 2), k_face=round(float(F) / hi, 1),
                face_defl=round(-float(u[3 * li]), 2), contact_len=round(span, 1), rigid_chord=round(chord, 1),
                tip_curl=round(float(u[3 * tip_i]), 2), curl_ratio=round(float(u[3 * tip_i]) / max(1e-6, -float(u[3 * li])), 2),
                valid=hi <= 0.15 * L)


def finray_study():
    rows = []
    for lab, L, Dp in (("current moving finger (19.6 × 18)", 19.6, 18.0), ("current fixed finger (37 × 18)", 37.0, 18.0),
                       ("UMI-class finger (80 × 25, ESTIMATE)", 80.0, 25.0), ("alt (b) finger (70 × 22)", 70.0, 22.0)):
        for R in (6.0, 15.0, 41.0):
            r = finray_fea(L, Dp, R=R, F_target=10.0)
            r["finger"] = lab
            rows.append(r)
    return rows


# ---------------------------------------------------------------- table reach: tessellated CAD tilted by the wrist pitch
def table_reach(geo, tilts=(-60, -45, -30, -15, 0, 15, 30, 45, 60)):
    """For each wrist-pitch tilt φ (about the hand's Y axis = the wrist-pitch axis, which is parallel to the jaw shaft),
    lower the hand onto a table until the lowest CAD point touches it, and report what touches and how high the jaws'
    pinch point (the thinnest-gap point at the closing limit) sits above the table."""
    from .parts import hand as h
    pts = {}
    for n, p, _ in h._gripper_parts_pivot(geo["close"]):
        v, _t = p.tessellate(0.5)
        pts[n] = np.array([[q.X, q.Y, q.Z] for q in v])
    # pinch point at the closing limit: where the moving finger comes closest to the fixed finger
    from shapely.ops import nearest_points
    a, b = nearest_points(_moving_poly(geo, geo["close"]), _fixed_poly(geo, hook=False))
    pinch = np.array([(a.x + b.x) / 2, 0.0, (a.y + b.y) / 2])
    tips = {"fixed fingertip": np.array([geo["fixed"][2][0], 0, geo["fixed"][2][1]])}
    rows = []
    for phi in tilts:
        c, s = math.cos(math.radians(phi)), math.sin(math.radians(phi))
        Ry = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
        low = {n: float((P @ Ry.T)[:, 2].min()) for n, P in pts.items()}
        lowest = min(low, key=low.get)
        z0 = low[lowest]
        rows.append(dict(tilt=phi, lowest=lowest, pinch_above=round(float((Ry @ pinch)[2] - z0), 1),
                         fixed_tip_above=round(float((Ry @ tips["fixed fingertip"])[2] - z0), 1),
                         cam_above=round(low["wrist_cam"] - z0, 1)))
    return dict(rows=rows, pinch=pinch.round(1).tolist(), gap_at_pinch=round(a.distance(b), 1))


# ---------------------------------------------------------------- figure: CAD section at several jaw angles
def figure_section(geo, kin, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import PolyCollection
    from .parts import hand as h
    angles = [geo["open"] + 5, 0.0, 25.0, geo["close"]]
    fig, axs = plt.subplots(1, 5, figsize=(17, 4.6), gridspec_kw=dict(width_ratios=[1, 1, 1, 1, 1.25]))
    col = dict(grip_base="#c9c9c9", grip_servo_sleeve="#d9d9d9", grip_servo="#555555", jaw_moving="#2a6fb0", jaw_fixed="#c9c9c9",
               finray_fixed="#e08a2c", pad_fixed="#333333", finger_hook="#7a4fa0", palm_tof="#333333", wrist_cam="#333333")
    for ax, th in zip(axs, angles):
        for n, p, _ in h._gripper_parts_pivot(th):
            v, t = p.tessellate(0.8)
            V = np.array([[q.X, q.Z] for q in v])
            polys = [V[list(tri)] for tri in t]
            ax.add_collection(PolyCollection(polys, facecolors=col.get(n, "#bbbbbb"), edgecolors="none", alpha=0.9))
        ax.axhline(geo["fixed"][2][1], color="#999999", lw=0.6, ls=":")
        ax.set_xlim(-60, 70); ax.set_ylim(-185, -95); ax.set_aspect("equal")
        ax.set_title(f"jaw {th:+.0f}°" + (" (open limit +5°)" if th == angles[0] else " (closing limit)" if th == geo["close"] else ""), fontsize=9)
        ax.set_xlabel("x (mm)", fontsize=8); ax.tick_params(labelsize=7)
    axs[0].set_ylabel("z, hand frame (mm)", fontsize=8)
    prof = [(dz, g) for dz, g in kin["min_gap_vs_height"] if g is not None]
    ax = axs[4]
    ax.plot([g for _, g in prof], [dz for dz, _ in prof], color="#2a6fb0", marker="o", ms=3)
    ax.axvline(2, color="#c0392b", lw=0.8, ls="--"); ax.text(2.5, 2, "cloth / fork need ≤ 2 mm", fontsize=7, color="#c0392b")
    ax.set_xlabel("thinnest pinch the jaws can make (mm)", fontsize=8)
    ax.set_ylabel("height above the fixed fingertip (mm)", fontsize=8)
    ax.set_title("min gap vs height (whole jaw range)", fontsize=9); ax.tick_params(labelsize=7); ax.grid(alpha=0.3)
    fig.suptitle("Current gripper (rnd/parts/hand.py, CAD unchanged): section y-projection; moving jaw blue, fixed fin-ray orange, D21 hook purple", fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)



# ---------------------------------------------------------------- wrist load of the alternatives
def wrist_load():
    """Wrist-pitch torque (hand horizontal, 1 kg at the grasp point) for each gripper model: hand mass × its COM lever
    + payload × l_hand, against the DM-J4310's 3 N·m rated. The motor's output-bearing tilting load scales the same way
    (its rating is the open seller question in M1_BENCH_ARM.md)."""
    from .params import BASELINE as D
    from .hand_sim.grippers import GRIPPERS
    a = D.arm
    sts = 0.055
    base_m = sts * 2 + a.gripper_mech_mass + a.wrist_cam_mass          # wrist roll + gripper servo + mechanism + camera
    r_com = 0.09                                                         # ESTIMATE: hand COM from the wrist-pitch axis
    rows = []
    for k, g in GRIPPERS.items():
        dm = g.mass_kg - GRIPPERS["current"].mass_kg
        dl = -(g.lowest_mm - GRIPPERS["current"].lowest_mm) * 1e-3 if g.kind.startswith("parallel") else 0.002 if k == "pivot_fixed" else 0.0
        m = base_m + dm
        tau = (m * (r_com + dl / 2) + a.payload * (a.l_hand + dl)) * 9.81
        rows.append(dict(key=k, label=g.label, mass=round(m, 3), dl_mm=round(dl * 1000, 1), tau=round(tau, 2),
                         rated_frac=round(tau / 3.0, 2), cost=g.cost_usd, notes=g.notes))
    t0 = rows[0]["tau"]
    for r in rows:
        r["d_tau_pct"] = round(100 * (r["tau"] / t0 - 1), 1)
    return rows


# ---------------------------------------------------------------- figures from the simulation
SIM_ORDER = ["towel_edge", "sock", "fork_arched", "fork_flat", "plate_rack", "mug_rim", "shoe_heel", "remote", "bottle_neck",
             "glass_rack", "mug_body", "drawer", "vacuum", "vacuum_collar"]
VAC_LABEL = {"vacuum": "stick vacuum, 2 hands, 25 N push", "vacuum_collar": "same + handle collar"}


def _olabel(o, short=False):
    from .hand_sim.objects import OBJECTS
    if o in OBJECTS:
        return OBJECTS[o]["label"].split(" (")[0] if short else OBJECTS[o]["label"]
    return VAC_LABEL.get(o, o)


def figure_sim(sim, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from .hand_sim.grippers import GRIPPERS
    from .hand_sim.objects import OBJECTS
    gks = [g for g in GRIPPERS if g in sim["summary"]]
    objs = [o for o in SIM_ORDER if any(o in sim["summary"][g] for g in gks)]
    A = np.array([[sim["summary"][g].get(o, {}).get("rate", np.nan) for o in objs] for g in gks])
    fig, ax = plt.subplots(figsize=(12, 3.4))
    im = ax.imshow(A, cmap="Blues", vmin=0, vmax=1, aspect="auto")
    for i in range(len(gks)):
        for j in range(len(objs)):
            v = A[i, j]
            nom = sim["summary"][gks[i]].get(objs[j], {}).get("nominal")
            ax.text(j, i, "–" if np.isnan(v) else f"{v * 100:.0f}%" + ("" if nom else "*"), ha="center", va="center",
                    fontsize=9, color="white" if (not np.isnan(v) and v > 0.55) else "#222222")
    ax.set_xticks(range(len(objs)))
    ax.set_xticklabels([_olabel(o, True) for o in objs],
                       rotation=30, ha="right", fontsize=8)
    ax.set_yticks(range(len(gks)))
    ax.set_yticklabels([GRIPPERS[g].label for g in gks], fontsize=9)
    ax.set_title(f"MuJoCo grasp success under pose noise (± {sim['noise']['xy_mm']:.0f} mm, ± {sim['noise']['z_mm']:.0f} mm z, "
                 f"± {sim['noise']['yaw_deg']}°; {sim['trials']} trials, cloth {sim.get('trials_cloth', sim['trials'])}, vacuum {sim.get('trials_vacuum', '–')}); "
                 "* = fails even with no noise", fontsize=9)
    fig.colorbar(im, ax=ax, fraction=0.02, pad=0.01)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def figure_frames(path, objs=("towel_edge", "fork_arched", "bottle_neck", "mug_body")):
    """One frame per gripper × object at the end of the lift (nominal pose), side view."""
    import os
    os.environ.setdefault("MUJOCO_GL", "egl")
    import mujoco
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from .hand_sim import trials as T
    from .hand_sim.grippers import GRIPPERS
    from .hand_sim.objects import OBJECTS
    fig, axs = plt.subplots(len(GRIPPERS), len(objs), figsize=(3.0 * len(objs), 2.7 * len(GRIPPERS)))
    for i, gk in enumerate(GRIPPERS):
        for j, ok in enumerate(objs):
            tr = T.Trial(gk, ok)
            r = mujoco.Renderer(tr.m, 300, 300)
            cam = mujoco.MjvCamera()
            cam.lookat[:] = [0, 0, OBJECTS[ok]["grasp"]["c"][2] + 0.09]
            cam.distance, cam.azimuth, cam.elevation = 0.42, 90 if OBJECTS[ok]["grasp"]["yaw"] == 0 else 0, -8
            keep = {}

            class Rec:
                def update_scene(self, d, camera=-1):
                    r.update_scene(d, camera=cam)

                def render(self):
                    keep["f"] = r.render().copy()
                    return keep["f"]
            res, frames = tr.run(record=Rec())
            ax = axs[i, j]
            ax.imshow(frames[int(len(frames) * (T.T_LIFT + 0.4) / T.T_HOLD)])
            ax.set_xticks([]); ax.set_yticks([])
            ax.set_title(f"{OBJECTS[ok]['label'].split(' (')[0]}: {'held' if res['ok'] else 'failed'}", fontsize=8)
            if j == 0:
                ax.set_ylabel(GRIPPERS[gk].label, fontsize=8)
            r.close()
    fig.suptitle("Nominal grasps (no pose noise), 0.4 s into the lift", fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=90)
    plt.close(fig)


# ----------------------------------------------------------------------------------------------- markdown report
# task (requirements row) → sim object key (rnd/hand_sim/objects.py); analysis verdicts for the tasks without a sim
TASK_SIM = {"sock (floor)": "sock", "towel edge on a table": "towel_edge", "T-shirt (shoulder seam)": "towel_edge",
            "mug body Ø 82": "mug_body", "mug rim (wall 5 mm)": "mug_rim", "1 L bottle, full, by the neck Ø 30": "bottle_neck",
            "TV remote, flat on a table (48 × 22)": "remote", "shoe (heel counter wall 6 mm)": "shoe_heel",
            "dinner plate rim, in a rack (3 mm)": "plate_rack", "fork / spoon flat on a table (3 × 22)": "fork_arched",
            "glass inverted in the upper rack Ø 75": "glass_rack", "stick vacuum handle Ø 36 (2.5 kg, 2 hands)": "vacuum",
            "drawer bar handle Ø 12, 30 mm stand-off": "drawer"}
TASK_NOTE = {
    "mug handle (loop 12 × 25)": ("❌", "both fingers are 28 mm wide, so neither passes through a ≈ 25 mm loop; holding the "
                                       "mug level by pinching the handle needs ≈ 118 N"),
    "1 L bottle, full, by the body Ø 85": ("❌", "Ø85 does not fit (largest ≈ Ø70, and past ≈ Ø60 the faces open toward the tips)"),
    "door lever Ø 18": ("⚠️", "press down: the closed hand pushes, no grasp needed. Pull: as the drawer, it works only "
                             "with the D21 hook foot behind the lever (friction alone needs ≈ 42 N)"),
    "laundry basket handle slot (R2d)": ("✅", "D21 hook (rnd/basket.py, joints.md): the hook carries the load and the jaw "
                                             "only retains it. Not simulated here"),
}
CUR_WHY = {"sock": "no flat pinch (§3.4); cloth lifted only by snagging under the hook foot is scored a failure",
           "towel_edge": "no flat pinch (§3.4)", "fork_flat": "no flat pinch, and the tips never meet",
           "plate_rack": "3 mm rim < 10 mm minimum gap", "mug_rim": "5 mm wall < 10 mm minimum gap; the hook foot lands on the rim",
           "mug_body": "Ø82 does not fit", "glass_rack": "Ø75 does not fit (the faces eject past ≈ Ø60)",
           "bottle_neck": "fits, but the hook foot forces a sideways sweep that topples the bottle under pose noise",
           "remote": "48 mm sits in the good part of the range", "shoe_heel": "6 mm wall < 10 mm gap; it works only when the wall jams in the throat",
           "drawer": "works because the hook foot catches behind the bar", "vacuum": "the Ø32–36 tubes wedge in the throat (≈ 1 N·m)"}
FABLE_NOTES = [
    ("A single pivot cannot cover thin flat items and Ø75–85; the wet Ø75 glass forces the decision",
     "§3.1 wedge analysis; sim (c) on the glass, mug body and vacuum handle",
     "**Adopted**: it matches the analysis and the simulation"),
    ("Print (c) first (≈ $3) as the cheap test of the cloth question",
     "cost rule", "**Adopted** as bench B4–B5"),
    ("My 8 mm pinion is wrong: the STS3215 is absolute only within one turn and loses its multi-turn count at power-off, so "
     "a 2-turn jaw loses its position at every e-stop; stall gives ≈ 370 N; module 0.5 printed teeth are weak. Use module 1, "
     "18T, Ø18: F = τ/18 mm",
     "the arithmetic (two racks on one pinion: τ = 2·F·r, so F = τ/d) checks out. A seller listing for the STS3250 (same "
     "family) states 'multi-turn count is not retained after a power cycle'; not confirmed on the STS3215 itself",
     "**Adopted** (model (a) now specifies Ø18). Single-turn behaviour is to be confirmed in B3. The consequence, 30 N at "
     "0.54 N·m, sits at the thermal ESTIMATE, so B1/B2 decide between Ø18 and Ø12"),
    ("Reject the lead screw (a trapped finger stays trapped after the contactor opens); keep a parallelogram linkage as a fallback",
     "R17 / e-stop behaviour", "**Adopted**"),
    ("Fingertips: chamfered hard edge, silicone/EPDM inner pad starting 1 mm above it, no grit tape, no sponge mat, "
     "passive vertical give; non-magnetic nails near the magnetic tactile pad",
     "the SpeedFolding / ALOHA details in §1; the MLX90393 pad in hand.py",
     "**Adopted** (§5). The non-magnetic nail point is a real catch: the pad is a magnetometer"),
    ("Move the hook to the palm, ≥ 25 mm up; 67 N at 0.156 m is 10.3 N·m, over the DM-J4310's 7 N·m peak",
     "docs/rnd/basket.md: the basket is carried hands-down, and the wrist pitch sees ≤ 0.1 N·m in every pose",
     "**Hook move adopted.** The 10.3 N·m figure is **rejected** as stated: it assumes a horizontal hand, which D21 never "
     "uses. Its 'load line within 30 mm of the pitch axis' rule is adopted as the constraint on where the moved hook goes"),
    ("The wrist-roll servo acts as a structural bearing for the 67 N and the bottle's bending",
     "rnd/parts/hand.py D16: the gripper bolts to a 6061 spindle in two full-complement 6804s, the servo drives through a "
     "torque-only dog coupling, and joints.md checks those bearings at the basket fault case (1.10×)",
     "**Rejected for forces.** The torque half is adopted: an off-axis load can exceed the roll servo's 0.98 N·m rating "
     "(S2, queued)"),
    ("Pinch pressure: the thin tip, not 140 N, sets the cap (≈ 300 N/cm² finger limit × 0.1 cm² ≈ 30 N)",
     "web: the Mainz volunteer study behind Annex A gives 65–196 N/cm² pain thresholds across sites (PMC6497239); the "
     "Table A.2 value was not found",
     "**Adopted, with a lower number**: close at ≤ 15 N until an object is confirmed (§5)"),
    ("Missed failure modes: lint in the racks, the moving tactile cable, fin-ray twist, camera and ToF occlusion, "
     "backlash vs position-based grasp detection, hand width in a plate rack",
     "–", "**Adopted** as CAD checks (§5). The fin-ray twist agrees with (b) losing the vacuum in the simulation"),
    ("20 trials per cell is too few to rank candidates (60 % → 36–81 % CI); use ≥ 50 and a real arched fork",
     "binomial CI", "**Adopted**: the matrix was re-run at 50 per cell with an arched fork. The flat 22 × 3 bar stays as "
     "a worst case"),
    ("Simulate a one-fixed + one-moving parallel variant",
     "–", "**Adopted**: model (a′)"),
    ("Arm torques for the basket may remove that task",
     "basket.md (D20 motors: shoulder pitch ≤ 21 N·m, ≥ 3.0× peak)", "**Out of scope** here; already covered by basket.md"),
    ("The cloth simulation cannot decide the cloth pinch either way", "§4 limits",
     "**Adopted**: the bench (B4) decides the cloth question"),
]


FABLE2_NOTES = [
    ("Keep two fingers: a parallel jaw with thin tips that meet, plus a rigid palm hook; dexterous hands (AmazingHand "
     "≈ $122–200 at 400 g, ≈ 0.19 N·m servos; RUKA, LEAP and up) are the wrong trade",
     "§1 benchmark (LEAP ≈ $2k, AmazingHand on SCS0009 micro servos); the task list has no in-hand manipulation",
     "**Adopted**"),
    ("Fork an existing open design (Robonine, PathOn SO-101 symmetric gripper, Pollen Pinc'Open ≈ €25) rather than "
     "designing from scratch", "§1 (Robonine 84 mm, ≈ $62 BOM; Pinc'Open)", "**Adopted** for the CAD step"),
    ("Opening ≥ 110 mm: one turn of the Ø18 pinion already gives 113 mm (two racks)", "π·18 = 56.5 mm per rack per turn ✓",
     "**Adopted** in the spec (the sim keeps 100 mm and still holds the Ø82 mug; 110 adds the clearance a learned policy needs)"),
    ("Firmware torque cap ≈ 1 N·m (≈ 54 N): at stall the rack gives ≈ 163 N and ≈ 68 MPa on a printed tooth",
     "2.94 / 0.018 = 163 N ✓", "**Adopted** as the hard limit, with the 25–30 N hold and the ≤ 15 N closing rule of §5"),
    ("A real linear rail (≈ $8–12) if printed slides bind: 30 N at an 80 mm finger is ≈ 2.4 N·m on the carriage",
     "30 × 0.08 = 2.4 N·m ✓", "**Adopted as a fallback** decided at B8 (cost rule: rods first)"),
    ("Fixtures on the objects, e.g. a printed collar on the vacuum handle", "sim: vacuum with and without a collar (§4)",
     "**Tested, not adopted as the fix.** The parallel jaws do not fail by sliding along the handle. They lose the "
     "wand at the second hand when the 25 N drag pivots the vacuum, and a collar does not stop that. The V-groove at "
     "the finger roots, Fable's first-answer suggestion, is what helps (§4)"),
    ("Basket: 67 N per hand is ≈ 4× the arm's payload", "docs/rnd/basket.md: with the D20 actuators the basket passes "
     "(shoulder pitch 3.1–4.2× peak in the carry poses)", "**Rejected**: the lead's brief to Fable gave it the wrong payload"),
    ("Vacuum push: 25 N at the 0.156 m grasp point is 3.9 N·m on the wrist pitch, above its 3 N·m rating",
     "sim (25 N drag on the head, two hands, hand axis across the wand): the moments the vacuum puts on each wrist (§4)",
     "**Confirmed in this posture.** The 3–4.5 N·m on the wrist pitch is above the 3 N·m rated but under the 7 N·m peak. "
     "Rule: push with the line of force through the wrist (forearm along the wand), or accept short peaks. The basket "
     "is a different case: it is carried hands-down, ≤ 0.1 N·m (basket.md)"),
    ("Mug Ø82 and bottle Ø85 leave only 15–18 mm of clearance at 100 mm", "§2 opening column", "**Adopted**: hence the 110 mm"),
    ("Three-finger (two-against-one) tips on the same 1-DoF jaw, GET-style, if cylinders slip", "–",
     "**Noted** as a later fingertip swap; nothing here shows it is needed yet"),
    ("What would change its mind: ≥ 2 priority tasks below 70–80 % over 20 teleoperated trials, traced to the hand; "
     "tasks needing in-hand motion; a hand at ≤ $150, ≤ 250 g, ≥ 15 N per fingertip with cloth results", "–",
     "**Adopted** as the trigger to revisit the end effector after the bench"),
]

# Mechanistic reading of the trials (written after looking at the runs and their renders; see §4)



def sim_notes(rate, S=None):
    """Mechanistic reading of the trials (written after watching the renders and the contact logs). The numbers are
    filled in from the run; the mechanisms are what the renders showed."""
    P = lambda g, o: _pct(rate(g, o))

    def vac_med(g, k):
        d = (S or {}).get(g, {}).get("vacuum", {}).get("detail", [])
        return float(np.median([r.get(k, 0.0) for r in d])) if d else float("nan")
    return [
        f"**Current gripper.** It passes only where its geometry happens to suit the object: the remote ({P('current', 'remote')}); "
        f"the drawer ({P('current', 'drawer')}), because the hook foot ends up behind the bar; and the vacuum "
        f"({P('current', 'vacuum')}), because the Ø32–36 tubes wedge in the throat. The bottle neck ({P('current', 'bottle_neck')}) "
        "fails when the sideways sweep the hook foot forces topples the bottle. The Ø82 mug's "
        f"{P('current', 'mug_body')} are accidental: the fixed finger drops inside the mug and hooks the rim. Everything "
        "thin is 0 %, as §3 predicts.",
        f"**(c), the pivot fix**, gets the flat pinch: towel {P('pivot_fixed', 'towel_edge')}, sock {P('pivot_fixed', 'sock')}, "
        f"arched fork {P('pivot_fixed', 'fork_arched')}. Under pose noise it is mediocre on everything round or upright: "
        f"bottle {P('pivot_fixed', 'bottle_neck')}, glass {P('pivot_fixed', 'glass_rack')}, plate rim {P('pivot_fixed', 'plate_rack')}, "
        f"shoe {P('pivot_fixed', 'shoe_heel')}, mug body {P('pivot_fixed', 'mug_body')}. It drops the vacuum "
        f"({P('pivot_fixed', 'vacuum')}). The cause is the 71 mm arc: the moving face arrives at an angle, and at Ø30–85 the faces "
        "form an outward wedge that pushes the object out. It also fails the flat 3 mm bar, whose edge is squeezed out from "
        "between inclined faces.",
        f"**(a), the parallel rack**, holds every rigid object at 100 % under the same noise, including the Ø82 mug "
        f"({P('parallel_rack', 'mug_body')}), the wet glass ({P('parallel_rack', 'glass_rack')}) and both forks. Cloth: towel "
        f"{P('parallel_rack', 'towel_edge')}, sock {P('parallel_rack', 'sock')}. Its weak points are the pulls. Drawer by "
        f"friction: {P('parallel_rack', 'drawer')}, because 30 N × 0.6 × 2 ≈ 36 N barely covers the drawer's 30 N plus "
        "damping and the bar slips. Grasping the bar in the root V-groove is no way out either: the fingers would have to "
        "reach 46 mm past the bar, and there are only 24 mm behind it. Pulls need the 3 mm lip (not modelled). Vacuum: "
        f"{P('parallel_rack', 'vacuum')} by the strict criterion. The wand is not dropped, but under the 25 N push it moves "
        f"≈ {vac_med('parallel_rack', 'slip') * 1000:.0f} mm and turns ≈ {vac_med('parallel_rack', 'rot'):.0f}° in the grip "
        f"(median). A handle collar does not help ({P('parallel_rack', 'vacuum_collar')}): the motion is mostly a rotation "
        "about the closing axis, not a slide along the handle.",
        f"**(a′), one fixed and one rack finger**, is a touch-then-close grasp. The fixed finger stands 10 mm off on the way "
        f"down, which is more than the pose noise, then the moving finger sweeps the object onto it. It matches (a) on rigid "
        f"objects (bottle {P('parallel_fixed1', 'bottle_neck')}, mug {P('parallel_fixed1', 'mug_body')}, plate "
        f"{P('parallel_fixed1', 'plate_rack')}, flat bar {P('parallel_fixed1', 'fork_flat')}). It holds the vacuum better "
        f"({P('parallel_fixed1', 'vacuum')}), because a rigid fixed finger takes the push. Its drawer pull by friction fails "
        f"the same way ({P('parallel_fixed1', 'drawer')}). An earlier run with only 3 mm of stand-off scored ≈ 75 %: the fixed "
        "finger landed on the object, so the stand-off has to exceed the pose error.",
        f"**(b), UMI-style fin-ray**, matches (a) on medium and large objects. It loses the 3 mm plate rim "
        f"({P('parallel_finray', 'plate_rack')}) and the flat bar ({P('parallel_finray', 'fork_flat')}), because its 3.5 mm soft tips "
        f"fold back. It drops the vacuum ({P('parallel_finray', 'vacuum')}): the segments twist under the push, as Fable warned.",
        f"**Wrist moments on the vacuum push.** The median per-trial peak on the wrist pitch is "
        f"{min(vac_med(g, 'm_pitch') for g in ('current', 'parallel_rack', 'parallel_fixed1')):.1f}–"
        f"{max(vac_med(g, 'm_pitch') for g in ('current', 'parallel_rack', 'parallel_fixed1')):.1f} N·m for the grippers "
        "that hold the vacuum, in this posture (hand axis across the wand). Single trials spike higher during slips. That is "
        "at or above the DM-J4310's 3 N·m rated and under its 7 N·m peak. It is a posture problem, not a gripper one: push "
        "with the forearm along the wand.",
    ]


def _st(rate):
    return "✅" if rate >= 0.8 else "⚠️" if rate >= 0.4 else "❌"


def _pct(x):
    return "–" if x is None else f"{x * 100:.0f} %"


def report(res):
    from .hand_sim.grippers import GRIPPERS
    from .hand_sim.objects import OBJECTS
    geo, kin, ft, fr, tr, req, sim, wr = (res[k] for k in ("geo", "kin", "force", "finray", "table", "req", "sim", "wrist"))
    S = (sim or {}).get("summary", {})

    def rate(g, o):
        return S.get(g, {}).get(o, {}).get("rate")

    def nom(g, o):
        return S.get(g, {}).get(o, {}).get("nominal")

    def npass(g):
        return sum(1 for o in SIM_ORDER if (rate(g, o) or 0) >= 0.8)
    n_obj = sum(1 for o in SIM_ORDER if rate("current", o) is not None)
    wr_ = {r["key"]: r for r in wr}
    L = []
    w = L.append
    w("# Hand capability study (W23a; generated by `python -m rnd.hand_study`; re-run the trials with `--sim`)")
    w("")
    w("Owner (2026-11-28): *\"I don't think there's been nearly enough development or simulation or testing, or … research "
      "into publicly available stuff of the hand. I'm very dubious that … the hand [will] be able to handle the actual "
      "useful tasks.\"* This is a study, not a redesign: rnd/parts/hand.py is unchanged. The alternatives are MuJoCo "
      "models in rnd/hand_sim/, which rnd/tasks_sim can reuse. Numbers without a source are marked ESTIMATE.")
    w("")
    w("## Summary")
    w("")
    gaps = geo["cad_gap"]
    w(f"- **The owner is right.** As drawn, the gripper **cannot close**. The moving jaw's mount plate hits the servo "
      f"sleeve at **+{geo['close']}°** (CAD collision sweep), when the fingers are still **{gaps[max(gaps)]} mm** apart. Its "
      f"fingertip swings on a {kin['r_tip']} mm arc about a shaft only 44.6 mm above the fixed fingertip, so it never meets "
      f"the fixed face lower than 16 mm above the fixed tip. The thinnest pinch it can make is "
      f"{min(g for _, g in kin['min_gap_vs_height'] if g)} mm, and only {dict(kin['min_gap_vs_height'])[2.0]} mm at 2 mm above the tip.")
    w(f"- The D21 basket hook foot is the lowest point of the hand (8 mm under the fin-ray tips), and it reaches 9 mm under "
      f"the fixed face. At any wrist tilt the pinch point stays ≥ {min(r['pinch_above'] for r in tr['rows'])} mm above a "
      "table. So cloth, cutlery, plates and anything else flat cannot be picked up. The largest cylinder is ≈ Ø70, so a "
      "Ø82 mug or a Ø85 bottle does not fit.")
    if sim:
        w(f"- MuJoCo trials ({sim['trials']} per rigid cell, {sim.get('trials_cloth', sim['trials'])} per cloth cell, ± {sim['noise']['xy_mm']:.0f} mm / ± {sim['noise']['yaw_deg']}° pose noise): "
          f"the current gripper reaches ≥ 80 % on **{npass('current')} of {n_obj}** tasks and gets 0 % on every laundry and dish "
          f"task. A parallel jaw on the same STS3215 (rack and pinion, thin tips) reaches ≥ 80 % on **{npass('parallel_rack')}**; "
          f"the $3 fix of the pivoting jaw reaches it on **{npass('pivot_fixed')}**.")
    w("- **Recommendation: replace the jaw mechanism and keep the servo.**")
    w("  - **The fix:** a parallel jaw on the existing STS3215, through a printed module-1 rack and pinion (fork Robonine "
      "or Pinc'Open). Opening ≥ 110 mm, single-turn. Preferred: one fixed finger plus one moving finger, (a′); the "
      "symmetric (a) is the alternative.")
    w("  - **Grip:** capped at 25–30 N. Fingertips 2 mm, chamfered, with silicone/EPDM pads.")
    w("  - **Hook:** a rigid hook moved off the pinch line, as a lip on the back of the fixed finger of (a′). It stays out "
      "of the rack and keeps today's basket geometry.")
    w(f"  - **Cost and mass:** ≈ +$20–25 and +25–35 g; wrist torque {wr_['parallel_rack']['d_tau_pct']:+.0f} %.")
    w("- **The CAD fix is needed whichever way the owner goes**, because as drawn the jaw does not close. The cheapest "
      "honest path follows the cost rule:")
    w("  1. Run B1–B3 on one STS3215 ($0–3): heat, grip-then-relax and power-off behaviour.")
    w("  2. Print the $3 pivot fix (c) and test cloth, glass and mug (B4–B5).")
    w("  3. Build the parallel jaw only if (c) fails the glass or mug, as the simulation predicts (§4, §6).")
    w("")
    w("![section](img/hand_section.png)")
    w("")
    # ---- 1
    w("## 1. Benchmark: public grippers and hands")
    w("")
    w("Web research on 2026-11-28, done through search summaries and vendor pages. arxiv.org and github.io could not be "
      "fetched from this session, so the paper details come from search snippets. Rows marked ESTIMATE were not found in "
      "any source.")
    w("")
    w("| Gripper / hand | Opening | Grip force | Actuator | Motion | Fingers | Mass | Cost | Shown doing | Sources |")
    w("|---|---|---|---|---|---|---|---|---|---|")
    for b in BENCH:
        src = " ".join(f"[{i + 1}]({u})" for i, u in enumerate(b["src"]))
        w(f"| **{b['name']}** | {b['opening']} | {b['force']} | {b['actuator']} | {b['motion']} | {b['finger']} | {b['mass']} | "
          f"{b['cost']} | {b['tasks']} | {src} |")
    w("")
    w("**What the benchmark says:**")
    for t in BENCH_TAKEAWAYS:
        w(f"- {t}")
    w("- The Pip gripper is SO-100-class: the same servo, a fixed jaw and a pivoting jaw. But the SO-100 jaw is long and "
      "pivots near the wrist, so its tips meet. Pip's jaw pivots 45 mm from its tip, under a servo laid on its side to keep "
      "the hand short, so its arc cannot reach the fixed tip (§3.1).")
    w("")
    # ---- 2
    w("## 2. Task requirements")
    w("")
    w(f"Opening = object width + 2 × {CLEAR:.0f} mm approach clearance (± 5 mm pose error, ESTIMATE, plus 3 mm). Grip normal force "
      f"N uses a safety factor of {SF:.0f}, which covers ≈ 1 g of acceleration. Pinch: N = SF·m·g/(2μ). The moment cases also give "
      "the force needed to hold the object level (a couple over the contact depth). Pulls held by friction alone: "
      "N = SF·F/(2μ). μ is pad (TPU or grip tape) on the object, ESTIMATE.")
    w("")
    w("| Object / task | Use case | Opening (mm) | Mass (kg) | μ | N to hold (N) | N to hold level (N) | Fingertip need | Parallel motion | Notes |")
    w("|---|---|---|---|---|---|---|---|---|---|")
    for r in req:
        nl = "–" if r["n_level"] is None else f"{r['n_level']}"
        nn = f"{r['n_req']}" if r["kind"] != "hook" else f"retain only (the hook carries {r['hook_load']} N)"
        w(f"| {r['name']} | {r['use']} | {r['opening']} | {r['mass']} | {r['mu'] or '–'} | {nn} | {nl} | {r['tip']} | {r['parallel']} | {r['note']} |")
    w("")
    w("Derived requirements:")
    w("- **Opening 0–100 mm.** The Ø82 mug and the Ø85 bottle body need ≈ 100 mm.")
    w("- **Fingertips that meet at the support surface, ≤ 2–2.5 mm thick.** Cloth, cutlery and plate rims need them: "
      "about half of the laundry and dish list.")
    w("- **≈ 25–30 N of continuous grip.** That covers every friction pinch; the largest is the bottle neck at 22 N.")
    w("- **Pulls must not rely on friction.** The drawer, the door and the vacuum push need 42–59 N by friction alone, "
      "and ≈ 0 with a finger or lip behind the handle.")
    w("- **A rigid hook for the basket**, carrying 67 N per hand.")
    w("- **Parallel motion matters for thin items on a surface**, where both tips must stay on the table while they close.")
    w("")
    # ---- 3
    w("## 3. The current gripper (rnd/parts/hand.py as drawn)")
    w("")
    w("### 3.1 Kinematics")
    w("")
    w(f"- **Jaw range**, from a build123d collision sweep of the moving jaw against every other hand part: **{geo['open']}° "
      f"(blocked by {', '.join(geo['open_by'])}) to +{geo['close']}° (blocked by {', '.join(geo['close_by'])})**. The comment "
      "in gripper_parts() says the mount plate sits \"low enough for ±40°\", but at +40° the jaw is not closed.")
    w("- **Finger gap** (minimum distance from the moving fin-ray to the fixed fin-ray and pad): " + ", ".join(
        f"{k}°: {v} mm (2-D section {kin['gap_2d'][k]})" for k, v in gaps.items()) + ". The 2-D section used below matches "
      "the CAD.")
    w("")
    w(f"Moving fingertip track (shaft at x {geo['shaft'][0]:.0f}, z {geo['shaft'][1]:.1f} mm; fixed face at x 21, fixed tip at "
      "z −168, hook foot bottom at −176):")
    w("")
    w("| Jaw angle (°) | Tip x (mm) | Tip z (mm) | Gap to the fixed face (mm) | Tip above the fixed tip (mm) |")
    w("|---|---|---|---|---|")
    for t in kin["tip_track"]:
        w(f"| {t['th']} | {t['x']} | {t['z']} | {t['gap_x']} | {t['above_fixed_tip']} |")
    w("")
    w("Thinnest pinch the jaws can make anywhere in their range, by height above the fixed fingertip: " + ", ".join(
        f"{dz:.0f} mm → {g} mm" for dz, g in kin["min_gap_vs_height"][:16] if g is not None) + ".")
    w("")
    w("The next table places cylinders (axis across the jaws) against the fixed face, as low as they fit. The angle at "
      "contact is the angle between the two faces. If it is above 0, the faces open toward the palm and pull the object "
      "in. If it is below 0, they open toward the tips and push the object out unless μ > tan(|θ|/2). Pad force is the "
      "torque over the contact lever.")
    w("")
    w("| Ø (mm) | Centre above the fixed tip (mm) | Jaw / face angle (°) | Ejects unless μ ≥ | Lever (mm) | Pad force at 0.98 N·m rated / 1.47 N·m LeRobot cap / 2.94 N·m stall (N) |")
    w("|---|---|---|---|---|---|")
    for c in kin["cylinders"]:
        if c.get("zc_above_tip") is None:
            w(f"| {c['D']} | does not fit, or the jaw cannot close on it | | | | |")
        else:
            w(f"| {c['D']} | {c['zc_above_tip']} | {c['th']} | {c['eject_mu'] or '–'} | {c['arm']} | {c['f_rated']} / {c['f_cap']} / {c['f_stall']} |")
    w("")
    w("Levers under ≈ 15 mm are near-toggle contacts on the finger's corner. There the force rises steeply, and the "
      "contact is on a corner, not the pad.")
    w("")
    w("### 3.2 Grip force, heat and back-drive")
    w("")
    w("| Servo torque | N·m | Pad force, contact at the face root (25 mm) | Pad force, contact at the tip (44.6 mm) |")
    w("|---|---|---|---|")
    for r in ft["rows"]:
        w(f"| {r['case']} | {r['tau']} | {r['f_root']} N | {r['f_tip']} N |")
    w("")
    w(f"Holding a grasp. ESTIMATE thermal model: I ≈ {STS['i_idle']} + ({STS['i_stall']} − {STS['i_idle']})·τ/τ_stall, winding "
      f"{R_W:.1f} Ω, {RTH:.0f} K/W case-to-air, ≤ {DT_OK:.0f} K rise allowed:")
    w("")
    w("| τ (N·m) | Current (A) | Winding heat (W) | Rise (K) | OK for minutes? | Pad force at mid-face (N) |")
    w("|---|---|---|---|---|---|")
    for h in ft["hold"]:
        w(f"| {h['tau']} | {h['i']} | {h['p']} | {h['dT']} | {'✅' if h['ok'] else '❌'} | {h['f_mid']} |")
    w("")
    w(f"So the continuous grip is ≈ **{ft['tau_cont']} N·m, or {ft['f_cont_tip']}–{ft['f_cont_mid']} N** at the pads:")
    w("- That holds the friction pinches in §2, except the bottle neck with no margin to spare.")
    w("- It is nowhere near enough for the friction pulls.")
    w("- The rated 0.98 N·m (22–39 N) is fine for a few seconds.")
    w("- The STS3215 reports its own temperature, so the bench test (§6) will replace this estimate.")
    w(f"- Back-drive: {ft['backdrive']}.")
    w("- Option (a) with an Ø18 pinion (two racks: F = τ/18 mm) needs 0.54 N·m for 30 N, right at this limit, which is "
      "why B1/B2 (§6) come first. A lead screw would "
      "also hold the grip with the power off.")
    w("")
    w("### 3.3 Fin-ray conformity (2-D frame FEA of the walls and ribs)")
    w("")
    w(f"Each finger is modelled as a linear Euler-Bernoulli frame, as drawn by hand.fin_ray: 1.6 mm walls, five 1.2 mm ribs "
      f"rising 12° toward the back, 28 mm wide, TPU 95A with E = {E_TPU:.0f} MPa (ESTIMATE). The base is clamped and a "
      "rigid cylinder is pressed into mid-face to 10 N, with frictionless active-set contact:")
    w("")
    w("| Finger | Cylinder R (mm) | Face push at 10 N (mm) | Face stiffness (N/mm) | Contact length (mm) | Tip motion (mm, + = toward the object) | Small-deflection valid |")
    w("|---|---|---|---|---|---|---|")
    for r in fr:
        w(f"| {r['finger']} | {r['R']:.0f} | {r['face_defl']} | {r['k_face']} | {r['contact_len']} | {r['tip_curl']} | {'yes' if r['valid'] else 'no'} |")
    w("")
    w("Reading:")
    w("- The **moving finger (19.6 mm long) is effectively rigid** at 18–24 N/mm. It conforms only through its TPU skin.")
    w("- The fixed finger is 4–5× softer. Under a 30 N grip it gives way ≈ 6–8 mm, and the moving jaw has to make that up "
      "from a range that is already too short.")
    w("- Neither finger is long enough to wrap around an object the way UMI's fingers do.")
    w("- **Limit:** a linear frame model does not reproduce the fin-ray curl, which needs geometric non-linearity and the "
      "ribs' hinge action. It therefore under-predicts how far the long fingers wrap. Trust the stiffness ranking in this "
      "table, not the absolute wrap.")
    w("")
    w("### 3.4 Reach to a table: tip thickness, wrist pitch and camera clearance")
    w("")
    w("Here the hand is tilted by the wrist pitch, which turns about the same axis as the jaw, and lowered until something "
      "touches the table. The jaws are at their closing limit, taken from the tessellated CAD:")
    w("")
    w("| Wrist tilt (°) | First to touch | Pinch point above the table (mm) | Fixed fingertip above (mm) | Wrist camera above (mm) |")
    w("|---|---|---|---|---|")
    for r in tr["rows"]:
        w(f"| {r['tilt']} | {r['lowest']} | {r['pinch_above']} | {r['fixed_tip_above']} | {r['cam_above']} |")
    w("")
    w(f"The pinch point, where the jaws come closest ({tr['gap_at_pinch']} mm apart), never gets nearer than ≈ 23 mm to the "
      "table, so **no flat pinch is possible at any wrist pitch**. The camera is not the limit (≥ 7 mm clear at +60°); "
      "the hook foot and the servo sleeve are.")
    w("")
    w("### 3.5 The D21 hook")
    w("")
    w("The hook does its job for the basket (rnd/basket.py; joints.md puts the wrist-roll bearings at 1.10× in the fault "
      "case). In the drawer simulation it is also what makes the pull work, because the foot sits behind the bar. But it "
      "costs a lot:")
    w("- It is the lowest point of the hand.")
    w("- It sits under the fixed pad, so a top-down grasp has to stand 9 mm off the fixed face and let the moving jaw "
      "sweep the object across.")
    w("- It adds 8 mm of thickness at the fingertip.")
    w("")
    w("W23b's whole-robot task simulation (docs/rnd/task_sim.md) reached the same conclusion independently. The "
      "always-fitted hook foot was the cause in 3 of its 8 use cases: it blocked the side grasp of a box on the high "
      "shelf, it stopped cloth pinches, and it dragged round objects back on release. Removing the foot fixed the shelf "
      "and floor tasks. W23b also measured an opening of 44 mm at the finger root and 60–70 mm at the tips, and a Ø66 can "
      "was knocked over, which agrees with §3.1 (largest ≈ Ø70; the faces open outward past ≈ Ø60).")
    w("")
    w("Any redesign should keep a rigid hook but move it off the pinch line: onto the outer face of a finger, as a lip "
      "that does not reach below the tips, or onto the palm (§5).")
    w("")
    w("### 3.6 Verdict per task (current gripper)")
    w("")
    w("| Task | Use case | Verdict | Why |")
    w("|---|---|---|---|")
    for r in req:
        k = TASK_SIM.get(r["name"])
        if k and rate("current", k) is not None:
            rt = rate("current", k)
            w(f"| {r['name']} | {r['use']} | {_st(rt)} {_pct(rt)} in sim | {CUR_WHY.get(k, '')} |")
        elif r["name"] in TASK_NOTE:
            st, why = TASK_NOTE[r["name"]]
            w(f"| {r['name']} | {r['use']} | {st} (analysis) | {why} |")
    w("")
    vac = rate("current", "vacuum")
    w("Owner deck tasks:")
    w("- **Fold the laundry: ❌.** The gripper cannot pinch cloth from a table, and regrasping in the air needs tips that meet.")
    w(f"- **Run a stick vacuum with both hands: {_st(vac) if vac is not None else '–'}.** It holds in simulation "
      f"({_pct(vac)}), but that grip comes from the jaw's wedge, not a designed grip. A vacuum with a trigger cannot be "
      "run, so choose a model with a button.")
    w("")
    # ---- 4
    w("## 4. Simulation (MuJoCo, rnd/hand_sim/)")
    w("")
    if not sim:
        w("(No simulation results yet: run `python -m rnd.hand_study --sim`.)")
    else:
        w("**Setup.** The models are in rnd/hand_sim/grippers.py, and the MJCF they produce is in rnd/hand_sim/xml/.")
        w("- **Arm stand-in:** the hand floats on six compliant position joints (≈ 3 N/mm, ± 40 N, ± 3 N·m; ESTIMATEs), "
          "with gravity compensation.")
        w("- **Scripted grasps:** descend, close, lift 0.10 m, hold.")
        w("- **Drawer:** approached horizontally and pulled 0.12 m.")
        w("- **Vacuum:** held by two hands (handle and wand), pushed 0.15 m along the floor against 25 N of carpet drag on the "
          "head, lifted 5 cm and set down. Run once as is and once with a printed collar on the handle (Fable's fixture idea).")
        w("- **Parallel fingers (a), (a′):** 12 mm at the root, 2 mm at the tip, with a 4 mm V-groove at the roots (Fable's "
          "idea). Handles (drawer bar, vacuum) are grasped in the V.")
        w(f"- **Pose noise** on the commanded hand pose: ± {sim['noise']['xy_mm']:.0f} mm in x/y, ± {sim['noise']['z_mm']:.0f} mm "
          f"in z, ± {sim['noise']['yaw_deg']}° in yaw (uniform; perception plus arm error, ESTIMATE).")
        w("- **Success:** the object rises ≥ 60 mm and moves < 15 mm in the hand. Cloth: ≥ 5 cloth vertices above 30 mm "
          "**and the cloth touching both jaws**. Drawer: opened ≥ 80 mm. Vacuum: < 10 mm slip and < 5° rotation at both hands.")
        w(f"- **Runs:** {sim['trials']} noisy trials per rigid cell, {sim.get('trials_cloth', sim['trials'])} per cloth cell (slow, and the "
          f"cloth model cannot settle the cloth question anyway) and {sim.get('trials_vacuum', '–')} per vacuum case, each plus one "
          "trial with no noise. 50 trials give a 95 % interval of about ± 12 points at 70 %, ± 6 at 95 %; 10 give ± 25 at 70 %.")
        w("")
        w("| Model | What it stands for | Grip | Added cost / mass |")
        w("|---|---|---|---|")
        for k, g in GRIPPERS.items():
            grip = f"STS3215 capped at {g.tau_cap} N·m" if g.kind == "pivot" else f"{g.f_cap:.0f} N, 0–{g.stroke_mm:.0f} mm"
            w(f"| {g.label} | {g.notes} | {grip} | ${g.cost_usd:.0f} / {1000 * (g.mass_kg - GRIPPERS['current'].mass_kg):+.0f} g |")
        w("")
        w("![sim rates](img/hand_sim_rates.png)")
        w("")
        objs = [o for o in SIM_ORDER if rate("current", o) is not None]
        w("| Gripper | " + " | ".join(_olabel(o) for o in objs) + " | ≥ 80 % |")
        w("|---|" + "---|" * (len(objs) + 1))
        for g in GRIPPERS:
            if g in S:
                w(f"| {GRIPPERS[g].label} | " + " | ".join(
                    f"{_pct(rate(g, o))}{'' if nom(g, o) else ' (fails at 0 noise)'}" for o in objs) + f" | {npass(g)} / {len(objs)} |")
        w("")
        w("**Two-handed stick vacuum** (25 N carpet drag on the head while pushing 0.15 m, then a 5 cm carry): the "
          "moments the vacuum puts on each wrist, about the wrist-pitch axis origin, in the hand frame. The hand axis "
          "is across the wand in this posture. y = wrist pitch (DM-J4310: 3 N·m rated, 7 peak), z = wrist roll "
          "(STS3215: 0.98 rated), x = a tilting moment on the wrist-pitch bearing.")
        w("")
        w("| Gripper | Held (< 10 mm, < 5°) | Median slip (mm) / rotation (°) in the hand | Held with a handle collar | Wrist pitch, median (max) per-trial peak (N·m) | Wrist roll (N·m) | Bearing tilt (N·m) |")
        w("|---|---|---|---|---|---|---|")
        for g in GRIPPERS:
            v, vc = S.get(g, {}).get("vacuum"), S.get(g, {}).get("vacuum_collar")
            if v:
                sl = float(np.median([r["slip"] for r in v["detail"]])) * 1000
                ro = float(np.median([r["rot"] for r in v["detail"]]))
                slt = f"{sl:.0f} / {ro:.0f}" if sl < 100 else f"dropped ({sl / 1000:.1f} m)"
                mm = lambda k: f"{float(np.median([r.get(k, 0.0) for r in v['detail']])):.1f} ({v.get(k, 0.0):.1f})"
                w(f"| {GRIPPERS[g].label} | {_pct(v['rate'])} | {slt} | {_pct(vc['rate']) if vc else '–'} | {mm('m_pitch')} | "
                  f"{mm('m_roll')} | {mm('m_tilt')} |")
        w("")
        w("![frames](img/hand_sim_frames.png)")
        w("")
        notes = sim_notes(rate, S)
        if notes:
            w("What the trials add to the analysis:")
            for t in notes:
                w(f"- {t}")
            w("")
    w("**Limits of this simulation (read these before trusting a number):**")
    w("- **Contacts** are MuJoCo soft-rigid contacts with elliptic friction cones. The TPU pads are modelled as a contact "
      "softness (solref), not a solid that deforms. The fin-ray of (b) is three rigid segments on sprung, coupled hinges "
      "(stiffness ESTIMATE).")
    w("- **Cloth** is a 2-D flex grid with inextensible edges, **no bending stiffness**, 1 mm vertex spheres and Coulomb "
      "friction. Real towels are thicker and springier, and catch on edges and nails better or worse than this. A flex "
      "vertex pressed under a hard part can embed and be dragged up, so cloth only counts when it touches both jaws.")
    w("- **Grasps** are scripted top-down (the drawer horizontally), not planned or learned. Objects start upright and on "
      "their own.")
    w("- **The arm** is a compliant 6-DoF stand-in, with no reach limits or arm collisions; rnd/dexterity.py and "
      "rnd/tasks_sim cover those.")
    w("- **The vacuum's floor drag** is a constant 25 N on the head while pushing (§2, ESTIMATE), not a carpet model. The "
      "wrist moments are about the hand origin, with the arm stand-in, so they are indicative of the posture, not of a "
      "specific arm pose.")
    w("- **Inputs** (masses, sizes, μ) are ESTIMATEs (§2). Rates come from 50 (rigid), 10 (cloth) and 25 (vacuum) noisy "
      "trials; see the intervals above.")
    w("- **The repo's other sims** (rnd/sim.py, sw/bench_env.py) model this gripper as two sliding fingers with 0–100 mm "
      "of opening, which is option (a), not the CAD. Their fetch results are optimistic for the current jaw.")
    w("")
    # ---- 5
    w("## 5. Recommendation")
    w("")
    w("Cost rule (RND_PLAN §1): add no cost without a demonstrated need, and use the cheapest adequate fix first. The need "
      "is demonstrated: the CAD gripper cannot do the owner's laundry and kitchen tasks, and as drawn it cannot even "
      "close. The options, ranked by cost:")
    w("")
    w("| # | Option | Reaches ≥ 80 % in sim (where today's does not) | Still < 80 % in sim | Added cost | Mass | Wrist pitch torque, hand horizontal + 1 kg | Safety / pinch | Decide when |")
    w("|---|---|---|---|---|---|---|---|---|")

    def wt(k):
        r = wr_[k]
        return f"{r['tau']} N·m ({r['rated_frac'] * 100:.0f} % of the J4310's 3 N·m rated; {r['d_tau_pct']:+.1f} %)"

    def lab(o):
        return _olabel(o, True)

    def fails(g):
        return ", ".join(f"{lab(o)} {_pct(rate(g, o))}" for o in SIM_ORDER if rate(g, o) is not None and rate(g, o) < 0.8) or "none"

    def gains(g):
        return ", ".join(f"{lab(o)} {_pct(rate(g, o))}" for o in SIM_ORDER
                         if (rate(g, o) or 0) >= 0.8 and (rate("current", o) or 0) < 0.8) or "–"
    w("| 0 | Software or procedure only (slide flat items to an edge, press the tines to lift the handle, push-grasps) | "
      "nothing: the jaws cannot close below 10 mm | everything thin | $0 | 0 | " + wt("current") + " | – | now: not adequate |")
    w("| 1 | **(c) Pivot fix**: a cranked printed moving jaw whose face lands flush on the fixed face at 44°, 1.5 mm "
      "non-magnetic nails (304 stainless, brass or Ti, next to the magnetic tactile pad), the hook moved to the palm, "
      "wrist pitched 25° for flat pinches | " + gains("pivot_fixed") + " | " + fails("pivot_fixed") +
      " | ≈ $3 | +≈ 15 g | " + wt("pivot_fixed") + " | same jaw as today; up to 66–118 N at stall, so cap it in firmware | "
      "bench B4–B5: the cheapest test of the cloth question |")
    w("| 2 | **(a′) Parallel, one fixed finger + one rack finger** on the same STS3215 (Ø36 pinion, one rod set) | " +
      gains("parallel_fixed1") + " | " + fails("parallel_fixed1") + " | ≈ $20 | +≈ 25 g | " + wt("parallel_fixed1") +
      " | one moving finger; the tactile pad, its cable, the hook and the camera view stay on fixed parts | CAD with (a), "
      "decide on the bench |")
    w("| 3 | **(a) Parallel rack**, symmetric: two racks on one printed module-1 18T pinion (Ø18: 100 mm in one turn, "
      "F = τ/18 mm), 2 × Ø6 steel rods, 4 bushings (≥ 25 mm span), PETG-CF fingers thinned only over the last 8–10 mm "
      "(2 mm × 28 mm tip, 30–45° outer chamfer, 0.5–0.8 mm land), silicone/EPDM 30–40A inner pad starting 1 mm above the "
      "edge | " + gains("parallel_rack") + " | " + fails("parallel_rack") + " | ≈ $25 | +≈ 35 g, tips 6 mm lower | " +
      wt("parallel_rack") + " | two moving fingers, self-centring; shroud the pinion against lint | CAD with (a′), decide on "
      "the bench |")
    w("| 4 | (b) Parallel slide with UMI-style fin-ray fingers | " + gains("parallel_finray") + " | " + fails("parallel_finray") +
      " | ≈ $27 | +≈ 55 g | " + wt("parallel_finray") + " | soft fingers, but they twist | only if the bench shows (a) "
      "bruising or slipping on round or fragile items (a reprint on the same carriage) |")
    w("| – | Lead screw | rejected: it does not back-drive, so a trapped finger stays trapped after the contactor opens; "
      "≈ 6 mm/s | – | – | – | – | – | rejected |")
    w("| – | Jaw driven by a DM-J4310 | not needed: the STS3215 through a pinion gives 25–30 N | – | +$125–150 | +≈ 250 g at "
      "the wrist | worse | – | rejected |")
    w("| – | Multi-finger hand (LEAP, AmazingHand) | dexterity that no task here needs | strength, the basket hook | "
      "$200–2,000 | 0.4–0.6 kg | far worse | – | rejected |")
    w("")
    w("**Recommendation: replace the jaw mechanism with a parallel rack jaw and keep everything else**: the wrist-roll "
      "spindle, the STS3215 and its cartridge, the tactile pad, the palm ToF, the wrist camera and a rigid hook. Make it "
      "**(a′), one fixed finger plus one finger on a single rack** (≈ $20). (a), the symmetric version, is the "
      "alternative if self-centring proves worth a second rack. Why:")
    w("- **The pivot cannot cover both ends of the list.** With a jaw long enough to meet the fixed tip (c), a 3 mm "
      "fingertip pinch works with the wrist tilted, but at Ø36–85 the faces open into a wedge that ejects the object, "
      "and the wet Ø75 glass has no other grasp. Fable reached the same conclusion independently (§7).")
    w("- **A parallel rack on the same servo is the cheapest adequate option** for the whole task list, at ≈ $20–25. In "
      "simulation (a) and (a′) both hold every rigid object at ≥ 94 %, and both pinch cloth.")
    w("- **Why (a′) over (a):**")
    w("  - one rack and one rod set (cheaper, less to clog with lint);")
    w("  - the tactile pad, its cable and the camera view stay on a static finger;")
    w("  - the basket hook can be a lip on a finger that is part of the housing;")
    w("  - the fixed finger takes pushes: the vacuum is held 28 % of the time against 0 % for (a).")
    w("  Its cost is a touch-then-close grasp: the fixed finger has to stand off more than the pose error (10 mm here), "
      "then the moving finger sweeps the object over.")
    w("- **(c) costs ≈ $3, and it is the right first print**, because it tests the cloth question cheaply (bench B4). If "
      "the bench shows (c) passes everything the owner needs (B4 and B5), keep the pivot with (c) and spend nothing more.")
    w("- **Whatever is chosen, the CAD has to change before printing**: as drawn the jaw does not close.")
    w("")
    w("Details that come with the recommendation:")
    w("- **Force and heat.** With the Ø18 pinion, 30 N needs 0.54 N·m, which is at the ESTIMATE thermal limit (0.57 N·m), "
      "and rack and bushing friction take 20–30 % (ESTIMATE). That leaves ≈ 22–25 N continuous: enough for every pinch in "
      "§2, but only just for the 22 N bottle neck.")
    w("  - Bench B1 measures the real heating and B2 tests \"grip, then relax\" (squeeze, then drop the current and let the "
      "gear friction hold). Those two decide whether Ø18 is enough or Ø12 is needed (47 N at 0.57 N·m; the 1.3 turns "
      "tracked on the host).")
    w("  - Firmware caps: hold 25–30 N; 45 N for ≤ 2 s only with an object confirmed; hard limit ≈ 60 N "
      "(Max_Torque_Limit ≈ 370).")
    w("- **Reduce the force needed, not the heat.** The friction pulls of §2 (42–59 N) go away with shape:")
    w("  - a 3 mm step on the back of one finger hooks a drawer bar or door lever;")
    w("  - a shallow 90° V-groove at the finger roots holds Ø12–36 handles about 1.4× better against lifting and twisting;")
    w("  - the mug is carried hanging, not level.")
    w("  All of these are printed geometry, $0.")
    w("- **Fingertips.** Grip tape is dropped: it sheds, snags knits, loads with lint and scratches glazed plates. The tips "
      "get:")
    w("  - a low-friction outer face;")
    w("  - siping (0.5 mm grooves) on the pad for wet glass;")
    w("  - 0.5–1° of toe-in, so the tips touch first;")
    w("  - ± 2–3 mm of passive vertical give, from a root flexure or the arm's own compliance, so the tips can drag along "
      "a table without a sponge mat.")
    w(f"- **Wrist load.** (a) adds ≈ 35 g and puts the fingertips 6 mm further out. Wrist pitch torque goes from "
      f"{wr_['current']['tau']} to {wr_['parallel_rack']['tau']} N·m (hand horizontal, 1 kg payload; COM is an ESTIMATE). "
      "The DM-J4310's output-bearing tilting load grows by the same few percent. The bearing rating stays the open seller "
      "question in M1_BENCH_ARM.md.")
    w("- **The hook** stays rigid (PETG-CF with a Ø3 pin, D21) but comes off the pinch line. Today's foot under the fixed "
      "fingertip is what breaks the flat pinch here and 3 of W23b's 8 use cases. Two ways to place it:")
    w("  - **On the palm**, on the back, ≥ 25 mm above the tips (Fable). This keeps the 67 N out of the rods and racks. "
      "But the hand then hangs ≥ 25 mm deeper below the basket's end bar, and W23b found that with the hands down on the "
      "end bars the elbows already hit the basket rim, so the palm hook makes R2d's hands-down carry worse.")
    w("  - **Recommended: a lip on the outer (back) face of the fixed finger of (a′).** It sits at today's hook height but "
      "does not reach below the tips or across the pinch face. The basket geometry of basket.md stays as it is, and the "
      "load goes into a finger that is part of the housing, not into a rack. This is the strongest argument for (a′) over "
      "(a). In (a) the lip would hang 67 N on a moving finger (≈ 4–5 N·m on its carriage and bushings at a 70 mm lever).")
    w("  - Either way, in the hands-down carry the load line must pass within ≈ 30 mm of the wrist-pitch axis (≤ 2 N·m). "
      "Today it is 13 mm off the hand axis, and the wrist pitch sees ≤ 0.1 N·m (basket.md).")
    w("  - W23b's elbow-rim clash in the hands-down carry is an arm-posture problem the hook cannot fix. R2d needs a "
      "carry posture that clears the rim, or a different grasp (a re-check in rnd/basket.py and rnd/tasks_sim).")
    w("- **Safety / pinch (R17).** rnd/pinch.py exempts the jaws (SKIP_GAP: \"a gripper is meant to pinch\"), so the rules "
      "need three additions:")
    w("  1. Today's jaw has a **shear nip between the moving jaw's mount plate and the servo sleeve** at the closing limit "
      "(0.7 mm, 2° before contact). A parallel slide with a covered rack has no such nip.")
    w("  2. **The thin tip sets the force cap, not 140 N.** The Mainz study behind ISO/TS 15066 Annex A measured pressure "
      "pain thresholds of ≈ 65–196 N/cm² across body sites (PMC6497239). Fable quoted ≈ 300 N/cm² for the finger from "
      "memory; I could not confirm the table value. A 0.5 × 20 mm land is 0.1 cm², so a fingertip caught edge-on should "
      "see ≤ 7–20 N.")
    w("     Rule: close at ≤ 15 N and ≤ 50 mm/s over the last 25 mm until the tactile pad or motor current confirms an "
      "object, and only then squeeze to the hold force.")
    w("  3. **Behaviour at e-stop.** The servo power is cut, so the jaw holds only on gear friction. Bench B3 measures "
      "whether a full mug or bottle stays held. A lead screw would trap a finger, which is why it is rejected.")
    w("- **Design checks for the CAD of (a)/(a′):**")
    w("  - the STS3215 encoder is absolute within one turn only (verify, B3), so keep the jaw single-turn;")
    w("  - **the tactile-pad cable (Fable):** in (a′) the pad sits on the fixed finger, so its cable is static. In (a), or if "
      "the moving finger gets a pad too, it needs a high-flex loop (≥ 15 mm bend radius, ± 50 mm per cycle) in a guarded "
      "channel;")
    w("  - **harness as built (W24c, docs/rnd/harness.md):**")
    w("    - wrist-pitch clock spring r 31–46 × 24 mm round the J4310 can (1.1 m ribbon); wrist-roll cassette r 12–24 × 8 mm "
      "under the servo;")
    w("    - the wrist camera moves to the palm (a 16 mm CSI flat cable cannot wind under the servo). That suits (a′): the "
      "camera sits on the static side, offset 30–40 mm out of the jaw plane and tilted ≈ 30° (Fable);")
    w("    - lead grooves in the gripper base, the jaws, the fingers and the hook lip, for the servo lead and the pad lead;")
    w("  - mask the fingers in the palm ToF cone;")
    w("  - finger ≤ 10 mm thick over 30 mm of depth, for plates at 25–30 mm pitch in a rack;")
    w("  - detect grasps by current, not position (≈ 0.3–0.5 mm printed backlash);")
    w("  - the wrist-roll torque from off-axis loads (a bottle held sideways ≈ 100 mm off the roll axis is ≈ 1.08 N·m, "
      "against 0.98 N·m rated) is a planner or posture rule to add. The bending loads already go into the D16 spindle "
      "bearings (§7).")
    w("")
    # ---- 6
    w("## 6. Bench test plan (proposed for M1 Step 2; B1–B3 first, as they need only one STS3215)")
    w("")
    w("Cheapest first. B1–B3 need one STS3215 (the Step 2 line, or any SO-100 servo), a printed lever and a kitchen scale: "
      "$0–3. They fix the pinion size and the e-stop behaviour before any design is chosen. T0 needs no motor. "
      "B4–B7 use the printed candidates.")
    w("")
    w("| # | Test | Rig / parts | Pass |")
    w("|---|---|---|---|")
    w("| T0 | Print the current jaw and servo sleeve (no motor) and turn the jaw by hand | ≈ $1 of filament | confirms the "
      "+45° stop and the ≈ 10 mm gap (expected result: the jaw does not close) |")
    w("| B1 | Holding heat: hold 0.25 / 0.4 / 0.57 / 0.8 N·m on a lever for 10 min each at ≈ 25 °C; log the servo's "
      "temperature and current registers | printed lever, kitchen scale | ≤ 60 °C steady at the chosen hold torque; gives "
      "the real K/W (replaces §3.2's ESTIMATE) and picks the pinion (Ø18 vs Ø12) |")
    w("| B2 | Grip, then relax: squeeze to 30 N, cut the current limit to 35 % | same | ≥ 70 % of the force retained after 60 s |")
    w("| B3 | Unpowered back-drive torque at the horn; power-cycle after 1.5 turns and read the position | same | ≤ 0.36 N·m "
      "(≤ 20 N to pry the jaws at Ø18); record whether a 1.1 kg bottle stays held; confirm single-turn-only absolute position |")
    w("| B4 | Print (c) on the pivot gripper: 20 tries each of a sock on a hard floor, a sock on carpet, a towel edge, a "
      "single T-shirt layer, a real fork and spoon, with ± 8 mm offsets | ≈ $3 | ≥ 18/20 per cloth item, ≥ 16/20 "
      "single-layer selection, ≥ 16/20 cutlery |")
    w("| B5 | Same build: Ø36 handle with a 25 N axial pull; wet Ø75 glass; Ø82 mug | – | no slip over 10 s. A failure on the "
      "glass or mug is the demonstrated need for the parallel jaw (the simulation predicts it) |")
    w("| B6 | Pad friction coupons (silicone/EPDM, TPU 85A) on wet glass, glazed plate and PET bottle, at a known normal force "
      "with a pull scale | ≈ $5 of sheet | μ ≥ the §2 values (wet glass ≥ 0.4) |")
    w("| B7 | Hook: 100 N static for 60 s, then 200 cycles at 67 N | – | no crack, < 1 mm permanent set; wrist-pitch "
      "torque ≤ 3 N·m in the carry posture |")
    w("| B8 | If B5 fails: build (a) or (a′) (≈ $20–25 of rods, bushings and screws) and run the force rig (5 kg bar load "
      "cell + HX711, ≈ $10) at 10 / 30 / 50 / 80 mm openings, then the full object set of §2 with ± 5 mm / ± 5° jitter, "
      "10 tries each | ≈ $35 | force within ± 20 % of the cap; ≥ 9/10 on every must-have, cloth ≥ 8/10 |")
    w("")
    w("Decision rule:")
    w("- **Keep the pivot with (c)** if B4 and B5 pass, accepting bottle-by-neck and mug-by-rim only.")
    w("- **Replace it with the parallel jaw** if B5 fails on the glass or the mug, which the simulation predicts. B1 picks "
      "the pinion, and B8 picks between (a) and (a′).")
    w("- **Buy nothing beyond rods and screws** until B1–B3 are in.")
    w("- Then update rnd/parts/hand.py, params `gripper_mech_mass` and the twin, and re-run pinch, dexterity and basket.")
    w("")
    w("Still to simulate (not done here): S2, the static wrist pitch and roll torque over the workspace for the bottle and "
      "the basket (pass: ≤ 3 N·m continuous on pitch, ≤ 0.98 N·m on roll). It needs the arm model, so it belongs with "
      "rnd/tasks_sim.")
    w("")
    # ---- 7
    w("## 7. Fable consultations (owner-approved)")
    w("")
    w("This session has no Agent tool, so the lead ran both prompts. The answers are kept verbatim. Each claim was checked "
      "against this study before it was used.")
    w("")
    w("### 7.1 First answer: design guidance on the gripper")
    w("")
    w("Prompt: [hand_fable_prompt.md](hand_fable_prompt.md). Answer: [hand_fable_answer.md](hand_fable_answer.md).")
    w("")
    w("| Fable's point | Checked against | Verdict |")
    w("|---|---|---|")
    for a, b, c in FABLE_NOTES:
        w(f"| {a} | {b} | {c} |")
    w("")
    w("### 7.2 Second answer: is a two-finger gripper still the right hand?")
    w("")
    w("The owner's question went through the lead. Answer: [hand_fable_answer2.md](hand_fable_answer2.md). Verdict: keep "
      "two fingers, fork an open parallel design, add a palm hook and object fixtures; dexterous hands are the wrong trade.")
    w("")
    w("| Fable's point | Checked against | Verdict |")
    w("|---|---|---|")
    for a, b, c in FABLE2_NOTES:
        w(f"| {a} | {b} | {c} |")
    w("")
    w("## Files")
    w("- rnd/hand_study.py: benchmark, requirements, CAD analysis, FEA, report.")
    w("- rnd/hand_sim/: grippers.py, objects.py and trials.py (the gripper models and object set are reusable).")
    w("- docs/rnd/hand_study.json and hand_sim.json: the numbers.")
    w("- docs/rnd/hand_fable_prompt.md, hand_fable_answer.md and hand_fable_answer2.md: the Fable consultations.")
    w("- Figures: img/hand_section.png, img/hand_sim_rates.png, img/hand_sim_frames.png.")
    return "\n".join(L) + "\n"


# ----------------------------------------------------------------------------------------------- report
def run(sim=False, trials=None):
    geo = cad_geometry()
    kin = kinematics(geo)
    ft = force_thermal()
    fr = finray_study()
    tr = table_reach(geo)
    req = requirements()
    IMG.mkdir(parents=True, exist_ok=True)
    figure_section(geo, kin, IMG / "hand_section.png")
    simres = None
    sim_json = DOCS / "hand_sim.json"
    if sim:
        from .hand_sim import trials as T
        simres = T.run_all(n=trials)
        sim_json.write_text(json.dumps(simres, indent=1))
    elif sim_json.exists():
        simres = json.loads(sim_json.read_text())
    res = dict(geo={k: v for k, v in geo.items()}, kin=kin, force=ft, finray=fr, table=tr, req=req, sim=simres)
    (DOCS / "hand_study.json").write_text(json.dumps(res, indent=1, default=str))
    if simres:
        figure_sim(simres, IMG / "hand_sim_rates.png")
        if sim or not (IMG / "hand_sim_frames.png").exists():
            figure_frames(IMG / "hand_sim_frames.png")
    res["wrist"] = wrist_load()
    (DOCS / "hand_study.json").write_text(json.dumps(res, indent=1, default=str))
    (DOCS / "hand_study.md").write_text(report(res))
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", action="store_true", help="re-run the MuJoCo trials (rnd/hand_sim)")
    ap.add_argument("--trials", type=int, default=None)
    a = ap.parse_args()
    r = run(sim=a.sim, trials=a.trials)
    print("jaw range", r["kin"]["range"], "closing limit hits", r["geo"]["close_by"], "CAD gaps", r["geo"]["cad_gap"],
          "2-D gaps", r["kin"]["gap_2d"])
