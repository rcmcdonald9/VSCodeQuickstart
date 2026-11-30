"""CAD export for the web build guide: the whole robot with covers (today's default params) and its fasteners.

    python -m rnd.video.web_export_cad [--parts] [--fasteners]      (both when no flag is given)

Writes, under rnd/out/web/ (gitignored):
* parts.txt + one STL per part (rnd/parts/robot.py build(covers=True), default lift 0.75 and default arm poses);
* fasteners.json: every fastener whose position the CAD or the repo's data gives, in robot coordinates (mm, z up),
  one entry per physical fastener: name, joint, side, kind (shcs, csk, lowhead, nut, dowel, insert, vband), nominal d,
  length L, head-top point, axis (unit, pointing out of the hole toward the driver), and where the size comes from.

Sources: rnd/assembly_seq.py fasteners() (the drive-train screws R14 (c) probes: cartridge ears, slot strap, idler axle,
pitch hub tie nuts, outer wall, elbow seat caps, forearm pinch, yaw tie, palm, wrist can flange, inline-roll motor and
clevis screws), cartridge_m.cap_fasteners (rear-cap and motor screws of every bolted cartridge), belt_stage.STUB (the 8
drive-stub screws of each direct stage), roll (the output adapter's 3 dowels) and shoulder.FERRULE (the V-band clamp at
the detach plane, only when the CAD has none), assembly_seq.w26a_fasteners() (W26a: the shoulder ties' M5, the head
bracket's M5, the electronics deck's M3), hand.gripper_fasteners() (W25b: the rack1 gripper's screws, set screws and hook
pin, following PIP_GRIPPER), and rnd/assembly_seq.py base_fasteners() (W24b: every base screw, heat-set insert and nut, already in
this format with names fx_base_<group>_NNN, so a re-export picks up any change to the base's fastener design). Mast and
head screws have no positions in the CAD: they are not drawn.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "rnd" / "out" / "web"
POSES = {"l": dict(pitch=-15, elbow=-70, wrist=-20), "r": dict(pitch=-70, elbow=-45, wrist=-25)}   # robot.py defaults
LIFT = 0.75


def design_switches():
    """The PIP_* design switches set in the environment, one per line. The exported meshes depend on them, so
    harness_cad.ensure_web_meshes re-exports when they differ from the export's (W42b). Only names that the geometry
    sources (rnd/params.py, rnd/belts.py, rnd/parts/*.py) read count; pip's own PIP_* settings and run flags don't."""
    import os, re
    root = Path(__file__).resolve().parents[2] / "rnd"
    names = set()
    for f in [root / "params.py", root / "belts.py", *(root / "parts").glob("*.py")]:
        if f.exists():
            names |= set(re.findall(r"[\"'](PIP_[A-Z0-9_]+)[\"']", f.read_text()))
    names -= {"PIP_NO_EXPORT", "PIP_AUDIT_NO_EXPORT"}
    return "".join(f"{k}={os.environ[k]}\n" for k in sorted(names) if k in os.environ)


def export_parts():
    from build123d import export_stl
    from rnd.parts import robot
    OUT.mkdir(parents=True, exist_ok=True)
    parts = robot.build(LIFT, POSES, covers=True)   # W26a: the V-band clamp is its own CAD part (<side>_roll_vband_clamp)
    lines = []
    for n, p, c in parts:
        export_stl(p, str(OUT / f"{n}.stl"), tolerance=0.05, angular_tolerance=0.2)   # ≈ the earlier asm_cmp exports (web size)
        lines.append(f"{n} {c}")
    (OUT / "parts.txt").write_text("\n".join(lines) + "\n")
    (OUT / "switches.txt").write_text(design_switches())   # W42b trap: the meshes depend on the PIP_* design switches too
    print(f"{len(parts)} parts -> {OUT}")


# ------------------------------------------------------------------------------------------------------------- fasteners
def _frames_local(side):
    """Module frames relative to where robot.build places them (the shoulder at sh, the rest at the pitch pivot)."""
    from build123d import Pos, Rot
    from rnd.parts import arm, roll, shoulder
    P = POSES[side]
    up = Pos(0, roll.ROLL_Y, -roll.YAW_DROP)
    fe = up * Pos(0, 0, -arm.ELBOW_Z) * Rot(0, P["elbow"], 0)
    return dict(shoulder=Pos(0, -(shoulder.Y_FER + 18), 0), roll=Pos(0, 0, 0), arm=up, forearm=fe,
                hand=fe * Pos(0, 0, -arm.FORE_L) * Rot(0, P["wrist"], 0), world=Pos(0, 0, 0))


def _placement(side, key):
    from build123d import Pos, Rot
    from rnd.params import BASELINE as D
    a = D.arm
    s = 1 if side == "l" else -1
    sh = Pos(a.shoulder_x * 1000, s * a.shoulder_y * 1000, LIFT * 1000)
    return sh if key == "shoulder" else sh * Rot(0, POSES[side]["pitch"], 0)


def _to_world(side, place, T, pt, ax):
    """robot.build: world = placement · mirror_y(T · p) for the right arm; returns (point, unit axis)."""
    from build123d import Pos

    def tf(L, p):
        v = (L * Pos(*p)).position
        return (v.X, v.Y, v.Z)

    p0 = tf(T, pt)
    p1 = tf(T, tuple(pt[i] + ax[i] for i in range(3)))
    if side == "r":
        p0, p1 = (p0[0], -p0[1], p0[2]), (p1[0], -p1[1], p1[2])
    if place is not None:
        p0, p1 = tf(place, p0), tf(place, p1)
    d = [p1[i] - p0[i] for i in range(3)]
    n = math.sqrt(sum(x * x for x in d))
    return [round(x, 3) for x in p0], [round(x / n, 5) for x in d]


def fasteners():
    from rnd import assembly_seq as aseq
    from rnd.parts import belt_stage as bs, cartridge_m as cm, roll, shoulder
    from build123d import Pos
    out = []

    def add(side, joint, label, kind, d, L, place, T, pt, ax, src, key=None):
        p, a = _to_world(side, place, T, pt, ax)
        out.append(dict(side=side if place is not None else "", joint=joint, label=label, kind=kind, d=d, L=L, head=p, axis=a, src=src,
                        key=key or joint))

    roll_rear = roll.REAR_SCREW
    for side in ("l", "r"):
        fr = _frames_local(side)
        for j, lab, T, pt, ax, cb, removed, kind in aseq.fasteners(fr):
            if j == "lift":
                if side == "r":
                    continue
                place, sd = None, "l"
            else:
                key = {"pitch": "shoulder"}.get(j, "pivot")
                place, sd = _placement(side, "shoulder" if key == "shoulder" else "pivot"), side
            if lab.startswith("flange ear screw"):
                rev = "pulley side" in lab
                add(sd, j, lab, "shcs+washer", 4.0, 16.0 if rev else 12.0, place, T, pt, ax,
                    "BUILD_v4 step 5 (M4 × 12 + washers; pitch rear pair M4 × 16 from the pulley side); cartridge_m.ear_fasteners", key=f"{j}_ear")
            elif lab.startswith("exit-slot strap"):
                add(sd, j, lab, "shcs", 4.0, 12.0, place, T, pt, ax, "BUILD_v4 step 5, M1 kit (4 × M4 × 12); shoulder.slot_key_fasteners", key="pitch_strap")
            elif lab.startswith("idler axle"):
                continue                                       # the idler axle is a CAD part (l_sh_idler_axle)
            elif lab.startswith("pitch hub tie nut"):     # v5: on the hub, which the guide turns with the pitch (web_assembly.PITCH_OUTPUT)
                add(sd, j, lab, "nut", 4.0, 3.2, _placement(side, "pivot"), T, pt, ax, "M1 kit (M4 nuts on the tie-rod studs); shoulder.HUB_TIE", key="pitch_tie")
            elif lab.startswith("outer wall"):
                add(sd, j, lab, "shcs", 4.0, 12.0, place, T, pt, ax, "BUILD_v4 step 7 (3 × M4); length not stated, drawn 12 mm; shoulder.WEB_INSERTS_Z", key="pitch_wall")
            elif lab.startswith("seat cap"):
                d = 4.0 if "M4" in lab else 3.0
                add(sd, j, lab, "shcs", d, 10.0, place, T, pt, ax, "assembly_seq (seat caps 2 × M4 + 2 × M3); length not stated, drawn 10 mm; arm.SEAT_SCREW", key="elbow_seat")
            elif lab.startswith("forearm pinch"):
                if "head −X" in lab:
                    continue                                   # assembly_seq probes both head sides; one screw per hole
                add(sd, j, lab, "shcs", 5.0, 25.0, place, T, pt, ax, "BUILD_v4 step 6 (forearm clamp 2 × M5); length not stated, drawn 25 mm", key="forearm_pinch")
            elif lab.startswith("yaw tie"):
                add(sd, j, lab, "shcs", 3.0, 45.0, place, T, pt, ax, "M1 kit (6 × M3 × 45 12.9); roll.YAW_TIE", key="yaw_tie")
            elif lab.startswith("palm"):
                add(sd, j, lab, "shcs", 3.0, 60.0, place, T, pt, ax, "hand.py (6 × M3 × 60 from the palm's −Y face); assembly_seq", key="palm")
            elif lab.startswith("can flange"):
                add(sd, j, lab, "shcs", 3.0, 10.0, place, T, pt, ax, "hand.CAN_FL (6 × M3 × 10 into nuts, W26a: was × 12); arm.WRIST_NUT", key="wrist_flange")
            elif lab.startswith("motor"):
                k = int(round(math.degrees(math.atan2(pt[2], pt[1] - roll.ROLL_Y)) - math.degrees(roll.REAR_ANG0)) % 360 // 45)
                kind_s = "shcs" if k in roll.STOP_K else "csk"
                add(sd, j, lab, kind_s, 4.0, roll_rear["L"], place, T, pt, ax, "BUILD_v4 step 7b (M4 × 25 countersunk / cap); roll.REAR_SCREW", key="roll_motor")
            elif lab.startswith("clevis"):
                add(sd, j, lab, "shcs", 5.0, 20.0, place, T, pt, ax, "BUILD_v4 step 7b (clevis M5 in 8 crush sleeves); length not stated, drawn 20 mm; roll.ADAPT", key="roll_clevis")
            else:
                add(sd, j, lab, "shcs", 4.0, 12.0, place, T, pt, ax, "assembly_seq", key=j)
        # rear caps (cap screws into the sleeve inserts + the motor screws) and drive-stub screws of every bolted cartridge
        for j, T, m, site in aseq.ear_sites(fr):
            if j == "lift" and side == "r":
                continue
            place, sd = (None, "l") if j == "lift" else (_placement(side, "shoulder" if j == "pitch" else "pivot"), side)
            for lab, pt, ax in cm.cap_fasteners(m, site):
                if lab.startswith("cap screw"):
                    add(sd, j, f"rear cap {lab}", "shcs", 3.0, 10.0, place, T, pt, ax, "BUILD_v4 step 4a (2 × M3 × 10 into the lugs); cartridge_m.cap_fasteners", key=f"{j}_cap")
                    ins = (pt[0], pt[1], pt[2] - 1.65 - cm.CAP_T - 0.2)
                    add(sd, j, f"insert under {lab}", "insert", 3.0, 5.7, place, T, ins, ax, "BUILD_v4 step 4a (2 × M3 heat-set inserts in the sleeve lugs)", key=f"{j}_insert")
                else:
                    add(sd, j, f"rear cap {lab}", "lowhead", 3.0, 8.0, place, T, pt, ax, "BUILD_v4 step 4a (3 × DIN 7984 M3 × 8 to the motor); cartridge_m.cap_fasteners", key=f"{j}_cap")
            z = bs.V4["flange"][0]                                     # D26 direct stages (lift too): the drive stub's 8 × M3 × 6
            for k in range(bs.STUB["n_screw"]):
                a = 2 * math.pi * k / bs.STUB["n_screw"] + math.pi / bs.STUB["n_screw"]
                r = m["out_pcd"] / 2
                add(sd, j, f"drive stub M3 {math.degrees(a):.0f}°", "lowhead", 3.0, 6.0, place, T, (r * math.cos(a), r * math.sin(a), z), (0, 0, -1),
                    "BUILD_v4 step 4a (8 × DIN 7984 M3 × 6, Loctite 243); belt_stage.STUB, out_pcd (angles ESTIMATE)", key=f"{j}_stub")
        # inline roll: the output adapter's 3 dowels (Loctite 638), at alternate holes of the 6-hole output pattern
        if roll.INLINE:
            m36 = roll.MOT36
            for k in range(1, 6, 2):
                t = 2 * math.pi * k / 6
                pt = (roll.X_ADAPT[1] - 1.0, roll.ROLL_Y + m36["out_pcd"] / 2 * math.cos(t), m36["out_pcd"] / 2 * math.sin(t))
                add(side, "roll (inline)", f"output adapter dowel {k}", "dowel", 4.0, 10.0, _placement(side, "pivot"), fr["roll"], pt, (1, 0, 0),
                    "BUILD_v4 step 7b (3 dowels, Loctite 638); roll.MOT36 out_pcd, X_ADAPT (Ø4 × 10 ESTIMATE)", key="roll_dowel")
        # W26a structural fasteners (assembly_seq.w26a_fasteners, kept out of fasteners() there): the shoulder tie's 2 × M5
        # into the carriage, the head bracket's M5 into the mast's rivet nut and the electronics deck's 2 × M3 (robot frame)
        for j, lab, T, pt, ax, cb, removed, kind in aseq.w26a_fasteners(fr):
            if j == "lift":
                if side == "r":
                    continue
                place, sd = None, "l"
            else:
                place, sd = _placement(side, "shoulder" if j == "pitch" else "pivot"), side
            if lab.startswith("shoulder tie"):
                add(sd, j, lab, "shcs", 5.0, 20.0, place, T, pt, ax, "W26a shoulder tie (2 × M5 into the carriage's top end); length not stated, drawn 20 mm; shoulder.SHOULDER_TIE", key="sh_tie")
            elif lab.startswith("head bracket"):
                add(sd, j, lab, "shcs", 5.0, 16.0, place, T, pt, ax, "W26a head bracket sleeve + 1 × M5 into a rivet nut in the mast; length not stated, drawn 16 mm; upper.HEAD_SOCKET", key="head_bracket")
            elif lab.startswith("electronics deck"):
                add(sd, j, lab, "shcs", 3.0, 10.0, place, T, pt, ax, "W26a electronics deck (2 × M3 into carriage inserts); length not stated, drawn 10 mm; upper.HUB_TRAY", key="edeck")
            else:
                add(sd, j, lab, "shcs", 4.0, 12.0, place, T, pt, ax, "assembly_seq.w26a_fasteners", key=j)
        # W25b: the gripper's own fasteners (hand.gripper_fasteners(), hand frame; follows PIP_GRIPPER, [] for the pivot)
        from rnd.parts import hand
        GKEY = (("base → spindle", "grip_spindle"), ("rack M3", "grip_rack"), ("rod set screw", "grip_set"), ("servo retainer", "grip_servo"),
                ("pinion → horn", "grip_horn"), ("shroud", "grip_shroud"), ("sleeve → plate", "grip_sleeve"), ("rack a", "grip_rack"),
                ("rack b", "grip_rack"), ("hook pin", "grip_pin"), ("hook", "grip_hook"), ("camera", "grip_cam"))
        for g in hand.gripper_fasteners():
            key = next((k for pre, k in GKEY if g["label"].startswith(pre)), "grip")
            add(side, "gripper", g["label"], g["kind"], g["d"], g["L"], _placement(side, "pivot"), fr["hand"], g["head"], g["axis"],
                g["src"] + "; gripper_rack.fasteners", key=key)
        # the V-band clamp at the detach plane (shoulder frame y = Y_FER + 18), round the two ferrules; since W22a the CAD
        # draws the real clamp (roll.detach_clamp, exported as <side>_roll_vband_clamp), so this stand-in is only drawn without it
        f = shoulder.FERRULE
        if not hasattr(roll, "detach_clamp"):
            add(side, "pitch", "V-band clamp", "vband", f["od"], 2 * f["t"] + 4.0, _placement(side, "shoulder"), fr["shoulder"],
                (0.0, shoulder.Y_FER + 18, 0.0), (0, 1, 0), "BUILD_v4 intro (one V-band clamp per arm); M1 kit (3\" quick-release); shoulder.FERRULE", key="vband")
    for k, e in enumerate(out):
        e["name"] = (f"{e['side']}_fx_" if e["side"] else "fx_") + f"{e['key']}_{k:03d}"
    # W24b: the base (world coordinates, side "", key base_<group>, size = the BOM text). Renamed for the guide's patterns:
    # fx_base_<group>[_ins|_nut]_<unit>_NNN, unit = the part the fastener belongs to as the guide groups it (w0 … w270,
    # caster45 …, skirt0 …, cradle_l / _r; none for the deck-wide groups), so a step can move a pod with its pre-set inserts.
    import re
    base = aseq.base_fasteners()
    for k, e in enumerate(base):
        lab = e["label"]
        m = (re.search(r"\b(w\d+) ", lab) or re.search(r"\bcaster (\d+) ", lab) or re.search(r"\bskirt (\d) ", lab)
             or re.search(r"\bballast cradle ([lr]) ", lab))
        unit = ""
        if m:
            unit = {"w": "", "c": "caster", "s": "skirt", "b": "cradle_"}[m.group(0)[0]] + m.group(1)
        elif e["key"] == "base_clip":                          # light-ring clip inserts sit in skirt quarter q (90q … 90q + 90°)
            unit = f"skirt{int(math.degrees(math.atan2(e['head'][1], e['head'][0])) % 360 // 90)}"
        kind = {"insert": "ins", "nut": "nut"}.get(e["kind"])
        e["key"] = e["key"] + (f"_{kind}" if kind else "")
        slot = ""
        if e["key"] == "base_caster_deck_nut":                 # the side slot opens outboard (local +x) or inboard
            slot = "_o" if re.search(r"\(\+\d", lab) else "_i"
        e["name"] = "fx_" + e["key"] + slot + (f"_{unit}" if unit else "") + f"_{k:03d}"
    assert len({e["name"] for e in base + out}) == len(base) + len(out)
    return out + base


def stage_frames():
    """World directions of every bolted cartridge's stage frame (+Z = out on the cartridge side, the axis it slides
    along; +X / +Y = the stage frame's exit-slot angles 0° / 90°), keyed "lift", "l_pitch", "r_elbow", ..."""
    from rnd import assembly_seq as aseq
    out = {}
    for side in ("l", "r"):
        fr = _frames_local(side)
        for j, T, m, site in aseq.ear_sites(fr):
            if j == "lift" and side == "r":
                continue
            place, sd = (None, "l") if j == "lift" else (_placement(side, "shoulder" if j == "pitch" else "pivot"), side)
            key = "lift" if j == "lift" else f"{side}_{j}"
            o, _ = _to_world(sd, place, T, (0, 0, 0), (0, 0, 1))
            out[key] = {"origin": o}
            for nm, ax in (("x", (1, 0, 0)), ("y", (0, 1, 0)), ("z", (0, 0, 1))):
                out[key][nm] = _to_world(sd, place, T, (0, 0, 0), ax)[1]
    return out


def main(argv):
    if "--parts" in argv or not argv or argv == ["--all"]:
        export_parts()
    if "--fasteners" in argv or not argv or argv == ["--all"]:
        OUT.mkdir(parents=True, exist_ok=True)
        fx = fasteners()
        (OUT / "fasteners.json").write_text(json.dumps(fx, indent=0, ensure_ascii=False))
        from collections import Counter
        print(len(fx), "fasteners:", dict(Counter(e["key"] for e in fx)))
        (OUT / "frames.json").write_text(json.dumps(stage_frames(), indent=1))


if __name__ == "__main__":
    main(sys.argv[1:])
