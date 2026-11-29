"""Fastener audit (RND_PLAN §4 item 10(c), standing check).  python -m rnd.fastener_audit [--contacts]

The clash checks prove that parts don't overlap; nothing asked what holds each part on, so a part could sit in the CAD
touching its neighbours with no screw, clip or bond between them and every check passed (the owner found the base had
none, 2026-11-29). This check asks it of every part pair in the robot:

1. **Contacts.** On the robot CAD the harness and the guide use (rnd/out/web/*.stl: robot.build(covers=True), lift 0.75,
   the guide poses; `python -m rnd.video.web_export_cad --parts` if missing), every pair of parts closer than TOUCH mm
   (touching, stacked or interfering) is found with FCL on the part meshes.
2. **Joints.** Each pair must be covered by a declared joint: the module files' `JOINTS` tables (rnd/parts/roll.py,
   shoulder.py, arm.py, upper.py, covers.py; `(part a, part b, kind, how)` with fnmatch patterns on the part names
   without the l_/r_ prefix) and, read-only here, the base's fastener list (rnd/parts/base.py fasteners(): each screw
   joins the parts its shank passes through, found geometrically) and BASE_JOINTS / HAND_JOINTS below for the base and
   hand owners' non-screw joints. Kinds: screw (any threaded fastener, with its count), clip (snap, tab, push-in pin),
   press (press / interference fit, pressed bearing), bond (adhesive, bonded insert, Loctite retaining), captured
   (trapped between parts that are themselves held, e.g. a bearing race between a shoulder and a cap), fused (one print or
   one CAD body drawn as two), bearing / slide / mesh (a running joint: bearing on a journal, carriage on a mast, belt on a
   pulley; it carries the part only together with its axial capture), and clear (the pair only looks close: a running
   gap or a cable path; must say why).
3. **Held.** Every part must reach the module's ground (the base deck; the arms through the torso) through declared
   joints: a part whose only contacts are undeclared is unsupported.

Report: docs/rnd/fastener_audit.md + .json. Exit 1 if a pair in a track-owned file (roll, shoulder, arm, upper, covers
non-base) has no joint; base and hand gaps are listed for their owners (OWNER_GAPS_OK) and do not fail the check until
their owners declare them.
"""
from __future__ import annotations

import fnmatch
import json
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
DOCS = ROOT / "docs" / "rnd"
WEB = ROOT / "rnd" / "out" / "web"
TOUCH = 0.5            # mm: closer than this is a contact (touching, stacked or interfering)

# ---------------------------------------------------------------------------------------------------- modules / owners
MODULES = [  # (module, owner file, name patterns without the side prefix); first match wins
    ("hand", "rnd/parts/hand.py", ["arm_hand_*", "arm_wrist_*"]),
    ("arm", "rnd/parts/arm.py", ["arm_*"]),
    ("roll + yaw", "rnd/parts/roll.py", ["roll_*"]),
    ("shoulder pitch", "rnd/parts/shoulder.py", ["sh_*"]),
    ("covers (lift / torso / head)", "rnd/parts/covers.py", ["collar_*", "spine_pod", "back_plate", "mast_cap*", "belt_duct"]),
    ("base", "rnd/parts/base.py", ["*"]),       # fallback: refined in module_of
]
UPPER = ("mast", "ratchet", "lift_*", "carriage", "torso_shell", "ai_bay", "e_*", "estop", "chest_light", "head_*", "handle",
         "belt_idler", "pan_sleeve", "yoke", "tilt_*", "visor", "eye_*", "hub_tray*", "torso_*")
BASE_COVERS = ("belly*", "liner_*", "battery_tray*")


def strip(n):
    return n[2:] if n[:2] in ("l_", "r_") else n


def module_of(n):
    m = strip(n)
    if any(fnmatch.fnmatch(m, p) for p in UPPER):
        return ("torso / mast / head", "rnd/parts/upper.py")
    if any(fnmatch.fnmatch(m, p) for p in BASE_COVERS):
        return ("base", "rnd/parts/base.py")
    for mod, f, pats in MODULES:
        if any(fnmatch.fnmatch(m, p) for p in pats):
            if m.startswith(("arm_cover", "roll_cover")):
                return ("covers (arm)", "rnd/parts/covers.py")
            return mod, f
    return ("base", "rnd/parts/base.py")


# ---------------------------------------------------------------------------------------------------------- contacts
def load_meshes(log=print):
    """{name: trimesh} of the robot CAD (rnd/out/web, built if missing) and the names in robot.build order."""
    import trimesh
    if not (WEB / "parts.txt").exists():
        log("rnd/out/web/parts.txt missing: exporting the robot CAD (python -m rnd.video.web_export_cad --parts)")
        from .video import web_export_cad
        web_export_cad.export_parts()
    names = [l.split()[0] for l in (WEB / "parts.txt").read_text().split("\n") if l.strip()]
    M = {}
    for n in names:
        m = trimesh.load(WEB / f"{n}.stl", force="mesh")
        if not m.is_watertight:
            trimesh.repair.fill_holes(m)
        M[n] = m
    return M, names


def _fcl(m):
    import fcl
    b = fcl.BVHModel()
    b.beginModel(len(m.vertices), len(m.faces))
    b.addSubModel(np.asarray(m.vertices, float), np.asarray(m.faces, np.int32))
    b.endModel()
    return fcl.CollisionObject(b, fcl.Transform())


def contacts(M, names, left_only=True, log=print):
    """[(a, b, gap mm)] for every part pair closer than TOUCH (FCL on the meshes: 0.0 = the surfaces intersect, i.e. the
    parts touch or interfere). With left_only, the right arm (a mirror of the left) is skipped."""
    import fcl
    use = [n for n in names if not (left_only and n.startswith("r_"))]
    box = {n: M[n].bounds for n in use}
    O = {n: _fcl(M[n]) for n in use}
    out = []
    t0 = time.time()
    for i, a in enumerate(use):
        lo_a, hi_a = box[a]
        for b in use[i + 1:]:
            lo_b, hi_b = box[b]
            if (lo_a > hi_b + TOUCH).any() or (lo_b > hi_a + TOUCH).any():
                continue
            if fcl.collide(O[a], O[b], fcl.CollisionRequest(), fcl.CollisionResult()):
                out.append((a, b, 0.0))
                continue
            g = fcl.distance(O[a], O[b], fcl.DistanceRequest(), fcl.DistanceResult())
            if g < TOUCH:
                out.append((a, b, round(float(g), 2)))
    log(f"{len(out)} contact pairs among {len(use)} parts in {time.time() - t0:.0f} s")
    return out


# ---------------------------------------------------------------------------------------------------- fasteners → parts
def fastener_list():
    """Every drawn fastener as {label, joint, kind, d, L, head (world), axis (toward the driver), module}: the drive train's
    (rnd/video/web_export_cad.fasteners(): ears, rear caps, stubs, seat caps, ties, …), the base's (rnd/parts/base.py
    fasteners()) and the track modules' own lists (`FASTENERS()` in roll / shoulder / arm / upper / covers, world frame)."""
    from .video import web_export_cad as wx
    out = []
    for e in wx.fasteners():
        out.append(dict(label=e["label"], joint=e["joint"], kind=e["kind"], d=e["d"], L=e["L"], head=e["head"], axis=e["axis"], side=e["side"]))
    from .parts import base
    for e in base.fasteners():
        out.append(dict(label=e["label"], joint=e["joint"], kind=e["kind"], d=e["d"], L=e["L"], head=e["head"], axis=e["axis"], side=""))
    from .parts import arm, covers, roll, shoulder, upper
    for mod in (roll, shoulder, arm, upper, covers):
        f = getattr(mod, "FASTENERS", None)
        if f:
            out += f()
    return out


def shank_parts(M, fx, box):
    """Parts a fastener's shank passes through: sample two rings (d/2 + 1.0, d/2 + 2.2) along the shank (head − axis ·
    [0.8, L + 0.5·d]); a part with ≥ 2 samples inside it is on the shank (holes are cut, so the axis itself is in air)."""
    import trimesh
    h, a = np.asarray(fx["head"], float), np.asarray(fx["axis"], float)
    a = a / np.linalg.norm(a)
    u = np.cross(a, [0, 0, 1.0]) if abs(a[2]) < 0.9 else np.cross(a, [1.0, 0, 0])
    u /= np.linalg.norm(u)
    v = np.cross(a, u)
    d, L = float(fx["d"]), float(fx["L"])
    ts = np.arange(0.8, L + 0.5 * d + 1e-6, 1.0)
    P = []
    for r in (d / 2 + 1.0, d / 2 + 2.2):
        for k in range(8):
            t = 2 * np.pi * k / 8
            P.append(h[None] - np.outer(ts, a) + r * (np.cos(t) * u + np.sin(t) * v)[None])
    P = np.vstack(P)
    lo, hi = P.min(0), P.max(0)
    on = []
    for n, (a0, b0) in box.items():
        if (a0 > hi).any() or (b0 < lo).any():
            continue
        Q = P[((P >= a0) & (P <= b0)).all(1)]
        if len(Q) < 2:
            continue
        if (M[n].contains(Q) if M[n].is_watertight else trimesh.proximity.ProximityQuery(M[n]).signed_distance(Q) > 0).sum() >= 2:
            on.append(n)
    return on


# -------------------------------------------------------------------------------------------------------------- joints
KINDS = ("screw", "clip", "press", "bond", "captured", "fused", "bearing", "slide", "mesh", "clear")   # + "abut" (assigned, not declared)


def declared(log=print):
    """All JOINTS tables: [(a pattern, b pattern, kind, how, owner file)]."""
    from .parts import arm, covers, roll, shoulder, upper
    out = []
    for mod, f in ((roll, "rnd/parts/roll.py"), (shoulder, "rnd/parts/shoulder.py"), (arm, "rnd/parts/arm.py"), (upper, "rnd/parts/upper.py"),
                   (covers, "rnd/parts/covers.py")):
        for j in getattr(mod, "JOINTS", ()):
            out.append((*j, f))
    out += [(*j, "rnd/parts/base.py (audit's reading)") for j in BASE_JOINTS] + [(*j, "rnd/parts/hand.py (audit's reading)") for j in HAND_JOINTS]
    for j in out:
        assert j[2] in KINDS, j
    return out


def _match(p, n):
    return fnmatch.fnmatch(strip(n), p)


def _pairs(pa, pb, A, B):
    """Part pairs a declared joint names across a gap: one-to-one, or, for patterns with wildcards, the parts whose
    wildcard parts agree (w*_can ↔ w*_pod: w0_can ↔ w0_pod), or every pair when either side has ≤ 2 parts."""
    import re
    if len(A) <= 2 or len(B) <= 2:
        return [(x, y) for x in A for y in B if x != y]
    ra, rb = re.compile(fnmatch.translate(pa).replace(".*", "(.*)")), re.compile(fnmatch.translate(pb).replace(".*", "(.*)"))
    ka = {n: ra.match(strip(n)).groups() for n in A}
    kb = {n: rb.match(strip(n)).groups() for n in B}
    return [(x, y) for x in A for y in B if x != y and ka[x] and ka[x] == kb[y]]


def joint_of(a, b, rules):
    for pa, pb, kind, how, f in rules:
        if (_match(pa, a) and _match(pb, b)) or (_match(pa, b) and _match(pb, a)):
            return kind, how, f
    return None


TRACK_FILES = ("rnd/parts/roll.py", "rnd/parts/shoulder.py", "rnd/parts/arm.py", "rnd/parts/upper.py", "rnd/parts/covers.py")
GROUND = "deck0"


def audit(log=print):
    M, names = load_meshes(log)
    C = contacts(M, names, log=log)
    rules = declared()
    rows, gaps = [], []
    for a, b, g in C:
        j = joint_of(a, b, rules)
        ma, mb = module_of(a), module_of(b)
        own = ma[1] if ma[1] in TRACK_FILES or mb[1] not in TRACK_FILES else mb[1]
        if ma[1] != mb[1] and "base" not in (ma[0], mb[0]) and ma[1] not in TRACK_FILES:
            own = mb[1]
        r = dict(a=strip(a), b=strip(b), gap=g, module_a=ma[0], module_b=mb[0], owner=own,
                 kind=j[0] if j else None, how=j[1] if j else None, declared_in=j[2] if j else None)
        rows.append(r)
    # held: union-find over the declared joints between actual parts (any pair a rule names, touching or not)
    use = [n for n in names if not n.startswith("r_")]
    par = {n: n for n in use}

    def find(x):
        while par[x] != x:
            par[x] = par[par[x]]
            x = par[x]
        return x
    for r in rows:
        if r["kind"] and r["kind"] != "clear":
            pa = next(n for n in use if strip(n) == r["a"])
            pb = next(n for n in use if strip(n) == r["b"])
            par[find(pa)] = find(pb)
    for pa, pb, kind, how, f in rules:                           # declared joints across a gap (screw through a spacer, bearing not drawn)
        if kind == "clear":
            continue
        A = [n for n in use if _match(pa, n)]
        B = [n for n in use if _match(pb, n)]
        if kind not in ("bearing", "captured", "slide", "screw", "press", "bond", "fused", "clip"):
            continue
        for x, y in _pairs(pa, pb, A, B):
            par[find(x)] = find(y)
    g0 = find(GROUND)
    loose = sorted(strip(n) for n in use if find(n) != g0)
    for r in rows:                                                # an undeclared contact is a gap unless both parts are held elsewhere
        if not r["kind"]:
            if r["a"] in loose or r["b"] in loose:
                gaps.append(r)
            else:
                r["kind"], r["how"] = "abut", "touching neighbours, each held by its own joints (no load between them)"
    return dict(rows=rows, gaps=gaps, loose=loose, n_parts=len(use), n_pairs=len(rows))


def census():
    """Fasteners per module from the JOINTS tables: {module: {kind: count}}; a screw joint's count is its `n` (per instance:
    per arm for the arm modules)."""
    out = {}
    for pa, pb, kind, how, f in declared():
        if kind != "screw":
            continue
        import re
        m = re.match(r"\s*(\d+)\s*×", how)
        n = int(m.group(1)) if m else 0
        mod = module_of(("l_" if pa.startswith(("sh_", "roll_", "arm_")) else "") + pa.replace("*", "x"))[0]
        out.setdefault(f, {}).setdefault(mod, 0)
        out[f][mod] += n
    return out


def write(res):
    rows, gaps = res["rows"], res["gaps"]
    track_gaps = [r for r in gaps if r["owner"] in TRACK_FILES]
    other = [r for r in gaps if r["owner"] not in TRACK_FILES]
    L = ["# Fastener audit (generated by `python -m rnd.fastener_audit`)", "", __doc__.split("\n\n", 1)[1].strip(), "",
         f"**{res['n_pairs']} touching / stacked part pairs** among {res['n_parts']} parts (left arm + everything else; the right arm is its mirror). "
         f"**{len(rows) - len(gaps)} have a declared joint, {len(gaps)} have none: {len(track_gaps)} in this track's files, {len(other)} for the base / hand owners.** "
         f"Parts not held to the ground ({GROUND}) through declared joints: {len(res['loose'])}.", ""]
    from collections import Counter
    L += ["| Kind | Pairs |", "|---|---|"] + [f"| {k} | {n} |" for k, n in Counter(r["kind"] or "**none (gap)**" for r in rows).most_common()]
    L += ["", "## Gaps (no fastener, clip, press fit, adhesive or capture)", "", "| Owner | Part | Part | Gap (mm) |", "|---|---|---|---|"]
    L += [f"| {r['owner']} | {r['a']} | {r['b']} | {r['gap']} |" for r in sorted(gaps, key=lambda r: (r["owner"], r["a"]))] or ["| — | — | — | — |"]
    L += ["", "## Parts not held (no declared joint path to the ground)", "", ", ".join(res["loose"]) or "none", ""]
    L += ["## Every pair", "", "<details><summary>table</summary>", "", "| Part | Part | Gap | Kind | How | Declared in |", "|---|---|---|---|---|---|"]
    L += [f"| {r['a']} | {r['b']} | {r['gap']} | {r['kind'] or '❌'} | {r['how'] or '—'} | {r['declared_in'] or '—'} |" for r in sorted(rows, key=lambda r: (r["module_a"], r["a"]))]
    L += ["", "</details>"]
    (DOCS / "fastener_audit.md").write_text("\n".join(L) + "\n")
    (DOCS / "fastener_audit.json").write_text(json.dumps(dict(summary=dict(pairs=len(rows), gaps=len(gaps), track_gaps=len(track_gaps), owner_gaps=len(other),
                                                                         loose=res["loose"]), rows=rows), indent=1))
    return track_gaps, other


# The audit's reading of the base and the hand (read-only here; their owners confirm or fix). Base screw counts are W24b's
# (rnd/parts/base.py fasteners(), the 'joint' names). Pairs left out are reported as gaps for the owner.
BASE_JOINTS = [
    ("w*_pod", "deck*", "screw", "16 × M5 × 20 + washers into inserts (4 per pod; 'wheel pod → deck')"),
    ("w*_pod", "belly_*", "screw", "16 × M3 × 8 countersunk from below (4 per pod; 'wheel pod → belly pan')"),
    ("liner_w*", "w*_pod", "screw", "8 × M3 × 8 button (2 per liner; 'wheel-well liner → pod')"),
    ("w*_motor", "w*_can", "screw", "12 × M3 × 8 DIN 7984 (3 per wheel; 'wheel motor → can')"),
    ("w*_hub", "w*_motor", "screw", "16 × M3 × 12 (4 per wheel; 'wheel hub → GIM output')"),
    ("w*_hub", "w*_shaft", "screw", "16 × M4 × 55 (4 per wheel; 'wheel shaft → hub')"),
    ("w*_shaft", "w*_wheel", "screw", "24 × M5 × 55 (6 per wheel; 'omni wheel → shaft flange')"),
    ("w*_torque_hanger", "deck*", "screw", "8 × M5 (2 per hanger; 'torque hanger → deck')"),
    ("deck*", "deck*", "screw", "6 × M4 × 20 + nuts across the quarter seams (bench)"),
    ("rim", "deck*", "screw", "16 × M3 countersunk ('rim arcs → deck')"),
    ("skirt*", "deck*", "screw", "8 × M3 countersunk ('skirt top tab → deck')"),
    ("skirt*", "belly_*", "screw", "8 × M3 countersunk ('skirt bottom tab → belly pan')"),
    ("bumper_light", "skirt*", "screw", "8 × M3 × 6 button ('bumper light ring clips → skirt')"),
    ("caster*_guide", "deck*", "screw", "16 × M4 + washers + nuts ('caster guide → deck')"),
    ("caster*_guide", "belly_*", "captured", "the guides stand on the belly (W24b), screwed to the deck"),
    ("caster*_unit", "caster*_guide", "slide", "on its 2 guide rods (8 × M4 into the top plate) + 16 × M4 foot screws + 8 × M3 solenoid (bench)"),
    ("coupling", "deck*", "screw", "4 × M5 + washers into inserts ('mast coupling → deck') + 2 hanger M5 through it"),
    ("ballast_cradle_*", "deck*", "screw", "4 × M3 (2 per cradle; 'ballast cradle → deck')"),
    ("ballast_?", "ballast_cradle_?", "captured", "the steel bar drops into its cradle, the lid closes over it"),
    ("ballast_lid_?", "ballast_cradle_?", "clip", "lid snaps onto the cradle (W24b)"),
    ("ballast_lid_*", "deck*", "clear", "0.3 mm over the deck"),
    ("lidar", "deck*", "screw", "3 × M3 button (adapter → deck)"),
    ("battery", "belly_4", "captured", "pack in its tray"),
    ("belly_4", "belly_*", "screw", "4 × M3 countersunk ('battery tray → belly pan')"),
    ("belly_?", "belly_?", "captured", "the belly quarters meet on seams; each is bridged by two pods' feet"),
    ("power_board", "belly_*", "screw", "4 × M3 countersunk through the Al clamp plate"),
    ("base_electronics", "belly_*", "screw", "8 × M3 on standoffs ('electronics bay → belly pan')"),
    ("liner_w*", "deck*", "clear", "the liner's top edge under the deck"),
    ("liner_w*", "skirt*", "clear", "the liner meets the skirt's well opening"),
    ("skirt?", "skirt?", "clear", "neighbouring quarters meet on their seams (each tabbed to the deck and the belly)"),
    ("w*_can", "w*_pod", "captured", "the cartridge sits in the pod, its hanger screwed to the deck"),
    ("w*_torque_hanger", "w*_can", "fused", "the hanger is part of the cartridge (W24b)"),
]
HAND_JOINTS = [
    ("arm_hand_palm", "arm_wrist_adapter", "screw", "6 × M3 × 60 from the palm's −Y face into the adapter's nut pockets (PALM_SCREW_R)"),
    ("arm_wrist_adapter", "arm_wrist_motor", "screw", "6 × M3 into the DM-J4310 output (PCD 24)"),
    ("arm_wrist_motor", "arm_wrist_can", "captured", "J4310 in the can (its rear fixing: hand owner)"),
    ("arm_hand_wr_sleeve", "arm_hand_palm", "fused", "the wrist-roll sleeve is printed with the palm (torque pad: torque.with_pin_slot)"),
    ("arm_hand_wr_brg_?", "arm_hand_palm", "press", "6804 full complement in the palm seats"),
    ("arm_hand_wr_spindle", "arm_hand_wr_brg_?", "press", "spindle on the inner races (shoulder + spacer boss)"),
    ("arm_hand_wr_brg_U", "arm_hand_wr_brg_L", "captured", "races stacked in the palm bore"),
    ("arm_hand_wr_cap", "arm_hand_palm", "screw", "cap screws at r 21.5 (CAP_SCREW_R)"),
    ("arm_hand_wr_cap", "arm_hand_wr_brg_L", "captured", "the cap holds the lower outer race"),
    ("arm_hand_wr_dog", "arm_hand_wr_spindle", "screw", "4 × M3 on the Ø20 horn (wrist-roll servo dog → spindle)"),
    ("arm_hand_grip_base", "arm_hand_wr_spindle", "screw", "4 × M3 into the spindle's lower end"),
    ("arm_hand_grip_base", "arm_hand_wr_brg_L", "captured", "the spacer boss clamps the lower inner race"),
    ("arm_hand_palm", "arm_hand_wr_spindle", "clear", "0.4 mm running gap"),
]


def main(argv):
    res = audit()
    track_gaps, other = write(res)
    print(f"{res['n_pairs']} pairs: {len(res['gaps'])} without a joint ({len(track_gaps)} track, {len(other)} base / hand); "
          f"{len(res['loose'])} parts not held: {', '.join(res['loose'][:20])}")
    for r in track_gaps:
        print(f"  GAP {r['owner']}: {r['a']} × {r['b']} ({r['gap']} mm)")
    loose_track = [n for n in res["loose"] if module_of(("l_" if n.startswith(("sh_", "roll_", "arm_")) else "") + n)[1] in TRACK_FILES]
    return int(bool(track_gaps) or bool(loose_track))


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
