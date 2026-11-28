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
    parts = {n: p for n, p, _ in h.gripper_parts(0.0)}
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
    for n, p, _ in h.gripper_parts(geo["close"]):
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
        for n, p, _ in h.gripper_parts(th):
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
    from .hand_study_report import write
    write(res, BENCH, BENCH_TAKEAWAYS)
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", action="store_true", help="re-run the MuJoCo trials (rnd/hand_sim)")
    ap.add_argument("--trials", type=int, default=None)
    a = ap.parse_args()
    r = run(sim=a.sim, trials=a.trials)
    print("jaw range", r["kin"]["range"], "closing limit hits", r["geo"]["close_by"], "CAD gaps", r["geo"]["cad_gap"],
          "2-D gaps", r["kin"]["gap_2d"])
