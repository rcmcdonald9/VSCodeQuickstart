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
    import os
    import trimesh
    from .parts.harness_cad import ensure_web_meshes                                   # re-export when older than the CAD
    ensure_web_meshes(log, env="PIP_AUDIT_NO_EXPORT")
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
        mod = module_of(("l_" if pa.startswith(("sh_", "roll_", "arm_")) else "") + pa.replace("*", "x").replace("?", "x"))[0]
        out.setdefault(f, {}).setdefault(mod, 0)
        out[f][mod] += n
    return out


# D33 (owner 2026-11-29: "the fewer things I have to screw in, the easier it will be to assemble"): the W26a changes to the
# track's modules, (module, joint, screws before, after, why the margin allows it, tool access). Per arm for the arm modules.
# "Before" counts marked ESTIMATE were described in the code but never drawn.
D33 = [
    ("shoulder pitch", "pitch spring ring → outer wall", 3, 0, "bayonet lugs + detent; the ring carries only the spiral's ≈ 0.05 N·m (ESTIMATE before)", "none needed"),
    ("shoulder pitch", "shoulder tie → carriage (new: the module had no fixing)", 0, 2, "2 × M5 in shear ≈ 60 N each at the 19 N·m ×1.5 case; lip takes the vertical", "from above, torso shell off (build order: before the shell)"),
    ("roll + yaw", "male ferrule → roll link", 4, 0, "one print: the joint is gone (ESTIMATE before)", "—"),
    ("roll + yaw", "roll spring hub → clevis arm", 2, 0, "2 dogs + axial capture; the hub drives only the spiral (ESTIMATE before)", "—"),
    ("roll + yaw", "yaw spring ring → bottom plate", 2, 0, "pocket + CA dab against ≈ 0.05 N·m (ESTIMATE before)", "—"),
    ("covers (arm)", "yaw hood → top plate", 4, 2, "2 M3 + 2 hooks for a 60 g cover (docstring's 4, not drawn)", "M3 from below the plate's edge, hood on"),
    ("arm", "bone cap → upper bone", 4, 0, "2 snap latches; the cap closes the cassette opening only (the seat caps carry the bearings)", "—"),
    ("covers (arm)", "elbow bay dome → housing", 4, 2, "2 M3 + 2 hooks for a 30 g dome", "along −Y, as before"),
    ("covers (arm)", "wrist boot halves", 4, 2, "2 M3 on a diagonal + 2 snap hooks; the boot rides the forearm, no load", "along ±X, as before"),
    ("covers (arm)", "forearm fairing halves", 2, 0, "the snap lugs at both ends were already drawn", "—"),
    ("torso / mast / head", "torso half-shells → shoulder ties (new: the shell had no fixing)", 0, 4, "2 × M4 per half; the shell carries only its own weight", "from above"),
    ("torso / mast / head", "electronics deck → carriage (new: the e-tray floated)", 0, 2, "≈ 17 N per M3 insert at 1 g, ≥ 10× at 3 g", "from the front, AI bay above clear"),
    ("torso / mast / head", "head bracket → mast (new: it stood on the tube end)", 0, 1, "1 M5 + rivet nut ≈ 2 kN vs ≈ 200 N (lift by the handle)", "from −Y, mast cap off"),
    ("torso / mast / head", "handle → head bracket", 2, 0, "printed with the bracket (ESTIMATE before)", "—"),
    ("torso / mast / head", "steel rack → mast", 9, 5, "2–3 M4 per length in shear vs the pawl's ≤ 0.6 kN", "from behind, before the carriage"),
    ("torso / mast / head", "lift cover → deck", 4, 2, "2 M3 + 2 tabs into the lift bracket; the cover carries no load", "from above, as before"),
    ("covers (lift / torso / head)", "collars → torso shell", 8, 4, "2 M3 per collar + 2 locating pins; collars carry no load", "from above / below, as before"),
    ("covers (lift / torso / head)", "spine pod → back wall", 4, 2, "2 M3 + 2 hooks under the top collar (and the back plate printed with it)", "from behind, as before"),
    ("covers (lift / torso / head)", "mast cap halves", 2, 1, "1 M3 + 1 snap hook (2 M3 into the bracket stay)", "rear boss, as before"),
    ("covers (lift / torso / head)", "belt duct → mast", 5, 0, "clamped in the mast cap halves, foot in the lift cover's chimney (the drawn M3 path was impossible; ESTIMATE before)", "—"),
]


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
    cen = census()
    L += ["", "## Fastener count (D33, the track's modules; per arm for the arm modules)", "",
          "From the JOINTS tables (screws, bolts, studs and set screws; inserts and nuts are not counted). Before = after minus the W26a "
          "changes below (D33).", "", "| Module | Before | After | Δ |", "|---|---|---|---|"]
    tot = [0, 0]
    for mod in ("shoulder pitch", "roll + yaw", "arm", "covers (arm)", "torso / mast / head", "covers (lift / torso / head)"):
        after = sum(v.get(mod, 0) for f, v in cen.items() if f in TRACK_FILES)
        d = sum(b - a for m, _, a, b, _, _ in D33 if m == mod)
        L.append(f"| {mod} | {after - d} | {after} | {d:+d} |")
        n = 2 if mod in ("shoulder pitch", "roll + yaw", "arm", "covers (arm)") else 1
        tot[0] += n * (after - d)
        tot[1] += n * after
    L.append(f"| **robot (both arms)** | **{tot[0]}** | **{tot[1]}** | **{tot[1] - tot[0]:+d}** |")
    L += ["", "| Module | Joint | Before | After | Margin | Tool access |", "|---|---|---|---|---|---|"]
    L += [f"| {m} | {j} | {a} | {b} | {w} | {t} |" for m, j, a, b, w, t in D33]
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
    ("top_cover_deck_*", "deck*", "clip", "W31b cosmetic deck cover: snap bumps into the rim groove, rests on the deck (no screws, D33/D35)"),
    ("top_cover_deck_*", "rim", "clip", "W31b cosmetic deck cover: snap bumps click into the 1 mm rim groove"),
    ("top_cover_deck_*", "top_cover_deck_*", "clear", "W31b cover sectors butt against each other; no joint needed"),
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
    # W41a: the two base parts that were held by nothing (W39a's audit): base.coupling() docstring
    ("plug", "deck*", "captured", "W41a: the plug housing's 2 mm top flange sits in a 2 mm rebate in the deck top round the pass-through (takes the mating force)"),
    ("plug", "coupling", "captured", "W41a: the socket's front-wall stubs sit on the flange's ends (|y| 22 … 30): the 4 coupling screws trap it, no screws of its own"),
    ("cam_lever", "coupling", "clip", "W41a: printed quarter-turn lever; its Ø10 shaft's split tip snaps past the step of the Ø10.4 bore in the socket's +y wall "
     "(the clamp force goes through the hub's face ramp into the wall, not the snap)"),
    ("ballast_cradle_*", "deck*", "screw", "4 × M3 (2 per cradle; 'ballast cradle → deck')"),
    ("ballast_?", "ballast_cradle_?", "captured", "the steel bar drops into its cradle, the lid closes over it"),
    ("ballast_lid_?", "ballast_cradle_?", "clip", "lid snaps onto the cradle (W24b)"),
    ("ballast_lid_*", "deck*", "clear", "0.3 mm over the deck"),
    ("lidar", "deck*", "screw", "3 × M3 button (adapter → deck)"),
    ("battery", "belly_4", "captured", "pack in its tray"),
    ("belly_4", "belly_*", "screw", "4 × M3 countersunk ('battery tray → belly pan')"),
    ("belly_?", "belly_?", "captured", "the belly quarters meet on seams; each is bridged by two pods' feet"),
    ("power_board", "belly_*", "screw", "W36c: 4 M3 M-F spacers + 1 M3 × 8 into the 5 printed posts' inserts"),
    ("logic_board", "power_board", "screw", "W36c: 4 × M3 × 6 into the stack spacers"),
    ("power_board_ribbon*", "power_board", "captured", "W36c: IDC socket on J30"),
    ("power_board_ribbon*", "logic_board", "captured", "W36c: IDC socket on J31"),
    ("power_board_ribbon_top", "power_board_ribbon", "fused", "W38a: one ribbon, drawn as the J30 piece and the J31 fold"),
    ("power_bracket", "belly_*", "screw", "W36c / W38a: 2 × M3 × 8 countersunk from below into the floor's inserts (rear-left cell)"),
    ("power_clamp_?", "belly_*", "screw", "W36c: 2 × M4 × 8 countersunk from below into the tapped foot (per plate)"),
    ("power_k1", "belly_*", "screw", "W36c: 2 × M4 × 12 into the printed bosses' inserts"),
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
    # W39a: the rack1 gripper (W25b / W29a / W33a) and the two clock-spring parts, from gripper_rack.fasteners("rack1") where
    # it draws the fastener; the ToF crush ribs are new (D33: a press, no screw); the rest are the drawn fits and captures.
    ("arm_hand_grip_base", "arm_hand_grip_rack", "screw", "3 × M3 × 8 ISO 4762 from the plate top into heat-set inserts in the rack (RACK_SCREW_X)"),
    ("arm_hand_grip_base", "arm_hand_grip_rod_?", "screw", "2 × M2.5 × 4 ISO 4026 cup-point set screws (one per rod) down through the plate onto the rod ends at the −X wall; "
     "the rods' other ends sit in blind press seats in the end block"),
    ("arm_hand_grip_rod_?", "arm_hand_jaw_moving", "slide", "the carriage's Ø6.6 bores (reamed to a slide fit) on the Ø6 rods; rack + pinion fix its x"),
    ("arm_hand_grip_rack", "arm_hand_grip_pinion", "mesh", "the 36T m1 pinion on the fixed rack"),
    ("arm_hand_grip_servo", "arm_hand_grip_pinion", "screw", "4 × M3 × 8 ISO 4762 on the horn's 9.9 mm square"),
    ("arm_hand_jaw_moving", "arm_hand_grip_servo", "screw", "2 × M2.5 × 8 through the STS3215's outboard ear into carriage inserts (ear pattern ESTIMATE)"),
    ("arm_hand_jaw_moving", "arm_hand_grip_shroud", "screw", "2 × M2.5 × 6 ISO 4762 up through the shroud lip into carriage inserts"),
    ("arm_hand_grip_shroud", "arm_hand_grip_servo", "captured", "the shroud's −X end wall closes the servo pocket's open +Y side over the servo's face"),
    ("arm_hand_grip_base", "arm_hand_finger_hook", "screw", "2 × M3 × 10 ISO 4762 into heat-set inserts in the fixed finger's back (HOOK_SCREW_Z; + the Ø3 pin in the lip, no joint)"),
    ("arm_hand_grip_base", "arm_hand_wrist_cam", "screw", "2 × M2 × 8 through the camera board into the plate's camera cheeks (ESTIMATE)"),
    ("arm_hand_grip_base", "arm_hand_palm_tof", "press", "W39a: the ToF board pressed between 4 crush ribs on its pocket's long walls (TOF_RIB_X, printed 0.15 proud)"),
    ("arm_hand_grip_base", "arm_hand_finray_fixed", "press", "the 1.5 mm silicone sheet pad, cut 0.3 mm oversize, pressed into its 1.5 mm recess (the recess walls take the grip shear)"),
    ("arm_hand_jaw_moving", "arm_hand_pad_moving", "press", "the 1.5 mm silicone sheet pad, cut 0.3 mm oversize, pressed into its 1.5 mm recess (the recess walls take the grip shear)"),
    ("arm_hand_grip_base", "arm_hand_pad_fixed", "captured", "the MLX90393 board in its pocket behind the pad recess, closed by the pressed pad"),
    ("arm_hand_finray_fixed", "arm_hand_pad_fixed", "captured", "the pad closes the tactile board's pocket"),
    ("arm_hand_wr_cassette_hub", "arm_hand_wr_dog", "bond", "the clock spring's hub ring bonded to the dog (hand.WR_CASS); axially trapped in the palm's cassette "
     "cavity (its r 11.5 over the r 11 bores above and below), so it cannot be printed with the dog"),
    ("arm_hand_palm", "arm_hand_wr_cassette_hub", "clear", "0.5 mm running gap: the hub turns with the dog in the palm's cassette cavity"),
    ("arm_hand_wp_cassette_face", "arm_hand_palm", "bond", "the wrist cassette's rotating face bonded round the palm boss (Ø48; arm.WRIST_CASS: the drum is bonded to its front ring)"),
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
