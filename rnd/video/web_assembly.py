"""Web build guide: the whole-robot CAD export as per-step binary meshes + a steps.json for an interactive three.js page.

    python rnd/video/web_assembly.py OUT_DIR [--src rnd/out] [--list asm_cmp_latestc.txt] [--steps rnd/video/web_steps.json]

Input: the robot export of rnd/parts/robot.py (export(..., name="cmp_latestc") with covers): one STL per part
(mm, z up, x forward, left arm at +y) and a list `<name> <colour>`. The step definitions (titles, the plain-language
text, the doc each line came from, which parts each step adds and the direction they come in from) live in
rnd/video/web_steps.json; this script resolves them against the CAD:

* every part must land in exactly one step (first matching pattern wins; unmatched parts are an error);
* "from" is the direction the parts start out in, relative to where the CAD puts them: a vector, "radial" or
  "-radial" (out from / in toward the robot's z axis through the group's centre). With "frame": "pitch" | "elbow" |
  "wrist" the vector is in that arm frame (robot.py: mirror y for the right arm, then the joint rotations of the
  exported pose, all about y), so cartridge moves run along the real joint axes;
  "{s}" in a pattern means both arms; the right arm's copy has y mirrored;
* each step is a list of sub-steps ("subs": a one- or two-sentence caption, its fasteners, a duration and its moves,
  with "t" local to the sub-step); the page plays one sub-step per Next. A part is hidden until its first move starts,
  so nested moves (motor into its can in one sub-step, the cartridge into the arm in a later one) read as a sequence;
* short moves are stretched to about one part-length (MIN_TRAVEL, MAX_STRETCH) along the same direction, and every
  sub-step gets a framing box (the moving parts at their start and end poses) for the page's camera;
* "ghost" lists earlier parts the page draws see-through during the step (the torso over the shoulder modules);
* parts listed under "split" are cut by a plane into two pieces (the printed torso halves are one solid in the CAD);
* v4: "{S}" is the side in upper case (harness ids L-/R-); a move with "rest" takes the step's parts no other move names
  (a redrawn hand needs no edit); {"plug": [connector]} eases a parked connector home (see prepare / insert_harness:
  the harness sub-steps come from docs/rnd/harness_guide.json at build time, the fastener counts in the texts from
  fasteners.json).

Meshes are not decimated: the CAD's facets are kept, vertices are split at creases sharper than CREASE so curved
faces shade smoothly and edges stay crisp, positions are quantised to int16 inside each part's bounding box
(≤ 0.02 mm), indices uint16; no normals are stored (the page computes them on the split mesh). Fasteners share one
geometry per kind and size ("geoms"; the page places each copy at its head point, turned onto its axis). One file per
step: models/sNN.txt (base64 of the binary layout). The page (web_assembly_page.html, copied to OUT_DIR/index.html)
decodes them; three.js 0.147.0 from jsDelivr.
"""
from __future__ import annotations

import fnmatch
import base64
import json
import math
import re
import sys
from pathlib import Path

import numpy as np
import trimesh
from trimesh import graph as tgraph
from trimesh import intersections as tint

ROOT = Path(__file__).resolve().parents[2]
MIN_TRAVEL, MAX_STRETCH = 60.0, 250.0   # mm: every move travels at least ~one part-length (≤ 250) and ≥ 60 mm
CREASE = math.radians(32)          # the smoothing angle (rnd/render_robot.py uses 35°)
PAGE = Path(__file__).with_name("web_assembly_page.html")


def _args(argv):
    out = Path(argv[0])
    opt = {"--src": ROOT / "rnd" / "out" / "web", "--list": "parts.txt", "--steps": ROOT / "rnd" / "video" / "web_steps.json"}
    for k in list(opt):
        if k in argv:
            opt[k] = argv[argv.index(k) + 1]
    return out, Path(opt["--src"]), opt["--list"], Path(opt["--steps"])


# v5: the pitch output (one-piece shaft, hub, balancer crank) turns with the arm, but robot.build draws it at pitch 0 while
# the roll module beyond it sits at the pose's pitch (rnd/parts/harness_cad.py maps it the same way). The guide turns it to
# the pose about the pitch axis, so the arm ribbon's hub window, the hub's tie nuts (web_export_cad places them on the
# pivot) and the detach plug's torso half line up with the arm. rnd/out/web keeps the robot.build convention.
PITCH_OUTPUT = ("sh_shaft", "sh_pitch_hub", "sh_pitch_hub_crank")


def _pitch_turn(n, m, poses):
    side = n[0]
    if not (side in "lr" and n[2:] in PITCH_OUTPUT and poses):
        return m
    if str(ROOT) not in sys.path:
        sys.path.insert(0, str(ROOT))
    from rnd.params import BASELINE as D
    o = np.array([D.arm.shoulder_x * 1000, (1 if side == "l" else -1) * D.arm.shoulder_y * 1000, 750.0])
    m = m.copy()
    m.vertices = (np.asarray(m.vertices) - o) @ rot_y(poses[side]["pitch"]).T + o
    return m


def load_parts(src: Path, lst: str, poses=None):
    prefix = lst.rsplit(".", 1)[0] + "_"
    parts = []
    for line in (src / lst).read_text().splitlines():
        if not line.strip():
            continue
        n, c = line.split()
        m = trimesh.load(src / f"{n}.stl", force="mesh")
        nm = n[len(prefix):] if n.startswith(prefix) else n
        parts.append(dict(name=nm, colour=c, mesh=_pitch_turn(nm, m, poses)))
    return parts


def split_parts(parts, splits):
    """"origin_of": the cut plane goes through the bounding-box centre of that part (e.g. an axisymmetric ferrule)."""
    out = []
    by_name = {p["name"]: p for p in parts}
    splits = [dict(s, part=s["part"].replace("{s}", x), into=[i.replace("{s}", x) for i in s["into"]],
                   origin_of=s.get("origin_of", "").replace("{s}", x)) for s in splits for x in (("l", "r") if "{s}" in s["part"] else ("",))]
    for p in parts:
        sp = next((s for s in splits if s["part"] == p["name"]), None)
        if sp is None:
            out.append(p)
            continue
        nrm = np.array(sp["normal"], float)
        org = np.array(sp.get("origin", [0, 0, 0]), float)
        if sp.get("origin_of"):
            org = by_name[sp["origin_of"]]["mesh"].bounds.mean(axis=0)
        a = tint.slice_mesh_plane(p["mesh"], nrm, org, cap=True)
        b = tint.slice_mesh_plane(p["mesh"], -nrm, org, cap=True)
        out.append(dict(name=sp["into"][0], colour=p["colour"], mesh=a))
        out.append(dict(name=sp["into"][1], colour=p["colour"], mesh=b))
    return out


# ------------------------------------------------------------------------------------------------------------ fasteners
# Simple ISO-proportioned geometry: socket head cap screw (ISO 4762: dk ≈ 1.5 d + 1, k = d, hex socket), low head
# (DIN 7984), countersunk (ISO 10642), hex nut (ISO 4032), dowel, heat-set insert, and the V-band clamp ring. Local
# frame: the fastener's axis is +Z (toward the driver), the head top at the origin, the shank toward -Z.
SOCKET = {3.0: 2.5, 4.0: 3.0, 5.0: 4.0}
NUT_AF = {3.0: 5.5, 4.0: 7.0, 5.0: 8.0}
HEAD_D = {3.0: 5.5, 4.0: 7.0, 5.0: 8.5}


def _cyl(r, z0, z1, sec=20):
    c = trimesh.creation.cylinder(radius=r, height=z1 - z0, sections=sec)
    c.apply_translation([0, 0, (z0 + z1) / 2])
    return c


def _hex(af, z0, z1):
    return _cyl(af / math.sqrt(3), z0, z1, sec=6)


def _minus(a, b):
    try:
        return trimesh.boolean.difference([a, b], engine="manifold")
    except Exception:
        return a


def fastener_mesh(e):
    """The fastener in robot coordinates (the checker's geometry)."""
    m = fastener_local(e)
    T = trimesh.geometry.align_vectors([0, 0, 1], e["axis"])
    T[:3, 3] = e["head"]
    m.apply_transform(T)
    return m


def fastener_local(e):
    """The fastener in its own frame: axis +Z (toward the driver), head top at the origin (one shared page geometry per
    kind and size)."""
    d, L, k = e["d"], e["L"], e["kind"]
    parts = []
    if k.startswith("shcs"):
        kh = d
        parts.append(_minus(_cyl(HEAD_D.get(d, 1.6 * d) / 2, -kh, 0.0), _hex(SOCKET.get(d, 0.6 * d), -0.6 * kh, 1.0)))
        z = -kh
        if "washer" in k:
            parts.append(_minus(_cyl(4.5, z - 0.8, z, 24), _cyl(2.15, z - 1.0, z + 0.2, 12)))
            z -= 0.8
        parts.append(_cyl(0.48 * d, z - L, z, 12))
    elif k == "lowhead":
        parts.append(_minus(_cyl(HEAD_D.get(d, 1.6 * d) / 2, -2.0, 0.0), _hex(SOCKET.get(d, 0.6 * d), -1.2, 1.0)))
        parts.append(_cyl(0.48 * d, -2.0 - L, -2.0, 10))
    elif k == "csk":
        dk = 2 * d + 0.2
        hk = (dk - d) / 2
        cone = trimesh.creation.cone(radius=dk / 2, height=hk, sections=20)
        cone.apply_transform(trimesh.transformations.rotation_matrix(math.pi, [1, 0, 0]))   # apex down, base at z 0
        parts.append(_minus(cone, _hex(SOCKET.get(d, 0.6 * d), -0.75 * hk, 1.0)))
        parts.append(_cyl(0.48 * d, -L, -hk + 0.3, 12))
    elif k == "nut":
        parts.append(_minus(_hex(NUT_AF.get(d, 1.7 * d), -L, 0.0), _cyl(d / 2, -L - 1, 1, 12)))
    elif k in ("dowel", "pin"):
        parts.append(_cyl(d / 2, -L, 0.0, 14))
    elif k == "set":                                       # W25b: grub screw (ISO 4026), hex socket in its top
        parts.append(_minus(_cyl(0.48 * d, -L, 0.0, 12), _hex(SOCKET.get(d, 0.5 * d), -0.5 * L, 1.0)))
    elif k == "insert":
        parts.append(_minus(_cyl(0.7 * d, -L, 0.0, 10), _cyl(d / 2, -L - 1, 1, 10)))
    elif k == "vband":
        ri, w = d / 2 + 0.5, L
        parts.append(_minus(_cyl(ri + 5.5, -w / 2, w / 2, 48), _cyl(ri, -w / 2 - 1, w / 2 + 1, 48)))
        latch = trimesh.creation.box((12.0, 14.0, w + 2))
        latch.apply_translation([ri + 9.0, 0, 0])
        parts.append(latch)
    return trimesh.util.concatenate(parts)


def load_fasteners(src: Path):
    f = src / "fasteners.json"
    if not f.exists():
        return []
    return [dict(name=e["name"], colour="bolt", mesh=fastener_mesh(e), pv=e["head"], ax=e["axis"], L=e["L"], fx=e)
            for e in json.loads(f.read_text())]


# --------------------------------------------------------------------------------------------------------------- cables
def _anchor(a, by_name, side):
    """A route point: [x, y, z] (y mirrored for the right arm) or [part, mode, offset]: mode c (bbox centre), top, bot,
    +x/-x/+y/-y (centre of that bbox face; y faces mirror with the arm); "{s}" in the part name = this side."""
    fy = -1.0 if side == "r" else 1.0
    if isinstance(a[0], (int, float)):
        return np.array(a, float) * [1, fy, 1]
    name = a[0].replace("{s}", side) if side else a[0]
    lo, hi = by_name[name]["mesh"].bounds
    c = (lo + hi) / 2
    mode = a[1] if len(a) > 1 else "c"
    ax = {"x": 0, "y": 1, "z": 2}
    if mode == "top":
        c[2] = hi[2]
    elif mode == "bot":
        c[2] = lo[2]
    elif mode != "c":
        i = ax[mode[1]]
        sign = (1 if mode[0] == "+" else -1) * (fy if i == 1 else 1)
        c[i] = hi[i] if sign > 0 else lo[i]
    off = np.array(a[2] if len(a) > 2 else (0, 0, 0), float) * [1, fy, 1]
    return c + off


def _smooth(P, it=3):
    for _ in range(it):                                   # Chaikin corner cutting, ends kept
        Q = [P[0]]
        for i in range(len(P) - 1):
            Q += [0.75 * P[i] + 0.25 * P[i + 1], 0.25 * P[i] + 0.75 * P[i + 1]]
        Q.append(P[-1])
        P = np.array(Q)
    return P


def tube(P, r, sec=8, smooth=3, caps=False):
    """A tube swept ring by ring along the route: faces run in order along it (the page grows it with drawRange)."""
    P = np.asarray(P, float)
    keep = np.r_[True, np.linalg.norm(np.diff(P, axis=0), axis=1) > 1e-6]
    P = _smooth(P[keep], smooth)
    T = np.gradient(P, axis=0)
    T /= np.linalg.norm(T, axis=1)[:, None]
    ref = np.array([0, 0, 1.0]) if abs(T[0][2]) < 0.9 else np.array([1.0, 0, 0])
    N = np.cross(T[0], ref)
    N /= np.linalg.norm(N)
    verts = []
    for i in range(len(P)):                               # parallel-transported frame
        if i:
            N = N - T[i] * (N @ T[i])
            N /= np.linalg.norm(N)
        B = np.cross(T[i], N)
        for k in range(sec):
            a = 2 * math.pi * k / sec
            verts.append(P[i] + r * (math.cos(a) * N + math.sin(a) * B))
    faces = []
    n = len(P) * sec
    if caps:                                              # end discs (the start one first, the far one last: growth order)
        verts += [P[0], P[-1]]
        faces += [[n, (k + 1) % sec, k] for k in range(sec)]
    for i in range(len(P) - 1):
        for k in range(sec):
            a, b = i * sec + k, i * sec + (k + 1) % sec
            faces += [[a, b, b + sec], [a, b + sec, a + sec]]
    if caps:
        o = (len(P) - 1) * sec
        faces += [[n + 1, o + k, o + (k + 1) % sec] for k in range(sec)]
    return trimesh.Trimesh(np.array(verts), np.array(faces), process=False)


CABLE_R = {"power": 2.6, "signal": 1.8, "usb": 1.8, "chain": 7.0, "ribbon": 3.0}


def build_cables(spec, by_name):
    """Cables (simplified routes through anchor points on the CAD) and their connector blocks."""
    out = []
    for c in spec:
        for side in (("l", "r") if c.get("arm") else (None,)):
            P = [_anchor(a, by_name, side) for a in c["route"]]
            name = c["name"].replace("{s}", side) if side else c["name"]
            out.append(dict(name=name, colour="cable_" + c["type"], mesh=tube(P, c.get("r", CABLE_R[c["type"]])), cable=True))
            for k, (idx, size) in enumerate(c.get("conn", [])):          # connector blocks at route points
                b = trimesh.creation.box(size)
                b.apply_translation(P[idx])
                out.append(dict(name=f"{name}_conn{k}", colour="conn", mesh=b))
    return out


# --------------------------------------------------------------------------------------------- caption templates (v4)
# Fastener counts in the step texts are templates filled from fasteners.json, so a re-export with a changed fastener design
# updates the captions: {n:SPEC} count, {fx:SPEC} "16 × M5 × 20" (+ one term per size), {each:SPEC} the same per unit (pod,
# caster, skirt quarter, cradle), {h:pigtails|trunks|connectors|ties} harness counts. SPEC = terms joined by "+", each a
# fnmatch pattern on the fastener key, optionally "/<unit>" (only that unit, e.g. base_hanger/w180) or "/<n>" (divided by n).
UNIT_RE = re.compile(r"_(w\d+|caster\d+|skirt\d|cradle_[lr])_\d{3}$")
TPL_RE = re.compile(r"\{(n|fx|eachn|each|h|screws|inserts):([^{}]+)\}")


def _num(x):
    return f"{x:g}"


def _fx_terms(spec, fxs):
    out = []
    for term in spec.split("+"):
        pat, _, flt = term.partition("/")
        sel = [e for e in fxs if fnmatch.fnmatchcase(e["key"], pat)]
        div = 1
        if flt.isdigit():
            div = int(flt)
        elif flt:
            sel = [e for e in sel if f"_{flt}_" in e["name"]]
        if not sel:
            raise SystemExit(f"caption template: no fastener matches {term!r}")
        out.append((sel, div))
    return out


def fill_text(s, fxs, H):
    def rep(m):
        kind, spec = m.groups()
        if kind == "h":
            return str(len(H.get(spec, []))) if H else "?"
        terms = _fx_terms(spec, fxs)
        if kind in ("screws", "inserts"):                 # by kind: heat-set inserts and nuts vs everything driven or pressed
            soft = lambda e: e["kind"] in ("insert", "nut")
            return str(sum(1 for sel, _ in terms for e in sel if soft(e) == (kind == "inserts")))
        if kind == "n":
            return str(sum(len(sel) // div for sel, div in terms))
        sizes = {}
        for sel, div in terms:
            units = {UNIT_RE.search(e["name"]).group(1) for e in sel if UNIT_RE.search(e["name"])} if kind.startswith("each") else set()
            if kind == "eachn":
                return str(round(len(sel) / (max(1, len(units)) * div)))
            k = max(1, len(units)) * div
            for e in sel:
                sizes[(e["d"], e["L"])] = sizes.get((e["d"], e["L"]), 0) + 1 / k
        return " + ".join(f"{round(n):d} × M{_num(dd)} × {_num(L)}" for (dd, L), n in sizes.items())
    return TPL_RE.sub(rep, s)


def fill_templates(x, fxs, H):
    if isinstance(x, str):
        return fill_text(x, fxs, H)
    if isinstance(x, list):
        return [fill_templates(v, fxs, H) for v in x]
    if isinstance(x, dict):
        return {k: (v if k in ("parts", "moves", "plug") else fill_templates(v, fxs, H)) for k, v in x.items()}
    return x


# ------------------------------------------------------------------------------------------------------- harness (v4)
# docs/rnd/harness_guide.json (W24c, rnd/parts/harness_cad.py) is read at build time: every module lead (pigtail) gets a
# pre-wire sub-step right after the guide sub-step it names (its tube grows along the CAD route, its ties appear, its
# connector is parked, backed off its mate along its own axis, and labelled), a plug move where harness_build.md plugs it
# (at once, before or at a named sub-step, or in a hook-up), and every trunk segment is laid where it is fitted. Anchors
# use the v3 numbering harness_guide.json counts in: each step / sub-step carries "hx" (the v3 title / sub-step index).
HCOL = {"power": "cable_power", "signal": "cable_signal", "usb": "cable_usb", "ribbon": "cable_ribbon", "trunk": "cable_trunk"}
NO_MATE = ("PLUGUP", "DETACH")


def _hname(x):
    return "h_" + x.replace(":", "_").replace(" ", "_")


def _wire_class(wires):
    k = set(wires)
    if k & {"usb2", "usb3f"} and not k & {"10s", "16s", "16e", "18s", "18e"}:
        return "usb"
    if k & {"csi"}:
        return "ribbon"
    if k & {"10s", "14s", "16s", "16e", "18s", "18e"}:
        return "power"
    return "signal"


def _expand_map(m):
    out = {}
    for k, v in (m or {}).items():
        for s in ("L", "R") if "{S}" in k else ("",):
            out[k.replace("{S}", s) if s else k] = v
    return out


def _stem(module):
    s = re.sub(r"^(Left|Right) ", "", module.split(" (")[0])
    return s[0].lower() + s[1:] if s[:2] != s[:2].upper() else s


def _join(xs):
    xs = list(dict.fromkeys(xs))
    return xs[0] if len(xs) == 1 else ", ".join(xs[:-1]) + " and " + xs[-1]


def _when_reason(when):
    m = re.search(r"\(([^()]*)\)\s*$", when)
    return m.group(1) if m else ""


def prepare(sd, src):
    """Expand the guide for this CAD export (idempotent): harness sub-steps from harness_guide.json, then the caption
    templates from fasteners.json. Called by load_all, so the page and the checker see the same steps."""
    if sd.get("_prepared"):
        return
    sd["_prepared"] = True
    f = Path(src) / "fasteners.json"
    fxs = json.loads(f.read_text()) if f.exists() else []
    H = None
    hs = sd.get("harness")
    if hs and (ROOT / hs["file"]).exists():
        H = json.loads((ROOT / hs["file"]).read_text())
        insert_harness(sd, H)
    for k in ("steps",):
        sd[k] = fill_templates(sd[k], fxs, H)


def insert_harness(sd, H):
    hs = sd["harness"]
    steps = sd["steps"]
    route_at, end_plug = _expand_map(hs.get("route_at")), _expand_map(hs.get("end_plug"))
    by_hx = {}
    for st in steps:
        for sub in st["subs"]:
            if isinstance(sub.get("hx"), str):                    # a sub-step moved to another step: "<v3 title>#<k>"
                t, k = sub["hx"].rsplit("#", 1)
                by_hx[(t, int(k))] = sub
            elif "hx" in sub:
                by_hx[(st.get("hx", st["title"]), sub["hx"])] = sub
    warnings = sd.setdefault("_warnings", [])
    ties = {}
    for t in H["ties"]:
        ties.setdefault(t["route"], []).append(t)
    specs, items, plugs = [], [], []

    # ---------- hook-ups: one sub-step per action, then one with the tests
    hooks = {h["step"]: h for h in H["hookup"]}
    hook_subs = {}
    for n, h in hooks.items():
        subs = [dict(caption=a.rstrip(".") + ".", moves=[], dur=2.6) for a in h["actions"]]
        subs.append(dict(caption="Test before going on: " + "; ".join(_lc(t) for t in h["tests"]) + ".",
                         fasteners=list(h["tests"]), moves=[], dur=2.2))
        hook_subs[n] = subs

    def anchor(a):
        """'sub:<v3 title>#<k>' or 'hookup:<N>:<i>' → the sub-step dict."""
        if a.startswith("hookup:"):
            _, n, i = a.split(":")
            return hook_subs[int(n)][int(i)]
        t, k = a[4:].rsplit("#", 1)
        return by_hx[(t, int(k))]

    def sub_of(title, k, what):
        if (title, k) not in by_hx:
            raise SystemExit(f"harness: {what}: guide sub-step {title!r} #{k} not found (hx anchors)")
        return by_hx[(title, k)]

    # ---------- pigtails: tube + ties (+ label sleeve) + connector, pre-wired after their anchor
    for pt in H["pigtails"]:
        nm = _hname(pt["id"])
        it = dict(kind="pigtail", pt=pt, after=sub_of(pt["prewire"]["title"], pt["prewire"]["after_sub"], pt["id"]), tube=nm, rest=[])
        specs.append(dict(name=nm, kind="tube", P=pt["route"], r=pt["radius"], colour=HCOL[_wire_class(pt["wires"])], skip=pt.get("skip")))
        specs.append(dict(name=nm + "_ties", kind="ties", ties=ties.get(pt["id"], []), label_end=pt["route"], r=pt["radius"], colour="tie",
                          at=pt["route"][-1]))
        it["nties"] = len(ties.get(pt["id"], []))
        cb = pt.get("connector_body")
        if cb:
            specs.append(dict(name=nm + "_conn", kind="conn", c=cb, colour="conn", park=_park(cb)))
            it["rest"].append(nm + "_conn")
            w = pt["plug"]["when"]
            if "hook-up" in w:
                where = ("hookup", pt["plug"]["step"])
            elif "at once" in w:
                where = ("once",)
            else:
                m = re.search(r"(before|at|\() ?sub-step (\d+)", w)
                if not m:
                    raise SystemExit(f"harness: can't read where {pt['id']} is plugged: {w!r}")
                where = ("before" if m.group(1) == "before" else "at", sub_of(pt["plug"]["title"], int(m.group(2)), pt["id"]))
            plugs.append(dict(item=it, conn=nm + "_conn", mate=None if cb["type"] in NO_MATE else nm + "_mate", c=cb, where=where,
                              label=pt["label"], mates=pt["mates"], stem=_stem(pt["module"]), reason=_when_reason(w), when=w, pid=pt["id"]))
        items.append(it)
    # ---------- trunks: one tube per segment, laid where the trunk is fitted (or at route_at)
    seg_item = {}
    for tr in H["trunks"]:
        for seg in tr["segments"]:
            nm = _hname(seg["route"])
            a = route_at.get(seg["route"])
            it = dict(kind="trunk", tr=tr, seg=seg, tube=nm, rest=[], nties=len(ties.get(seg["route"], [])))
            if a and a.startswith("hookup:"):
                it["in"] = anchor(a)                          # laid within a hook-up action
            else:
                it["after"] = anchor(a) if a else sub_of(tr["fitted"]["title"], tr["fitted"]["after_sub"], tr["id"])
            flat = "B-" not in seg["route"]
            specs.append(dict(name=nm, kind="tube", P=seg["points"], r=seg["radius"], colour="cable_ribbon" if flat else "cable_trunk", flat=flat,
                              skip=seg.get("skip"), runs=seg.get("runs")))
            specs.append(dict(name=nm + "_ties", kind="ties", ties=ties.get(seg["route"], []), r=seg["radius"], colour="tie", at=seg["points"][-1]))
            seg_item[seg["route"]] = it
            items.append(it)
    # trunk-end connectors: fixed in their housings (shown with their segment), or parked and plugged later (end_plug)
    pig_ids = {pt["id"] for pt in H["pigtails"]}
    for c in H["connectors"]:
        if c["id"] in pig_ids:
            continue
        nm = _hname(c["id"]) + "_conn"
        it = seg_item.get(c["id"].split(":")[0])
        if it is None:
            raise SystemExit(f"harness: trunk-end connector {c['id']} has no segment")
        park = c["id"] in end_plug
        specs.append(dict(name=nm, kind="conn", c=c, colour="conn", park=_park(c) if park else None))
        it["rest"].append(nm)
        if park:
            plugs.append(dict(item=it, conn=nm, mate=None if c["type"] in NO_MATE else _hname(c["id"]) + "_mate", c=c,
                              where=("sub", anchor(end_plug[c["id"]])), label=c["label"], mates="its socket", stem=c["label"], reason="", when="", pid=c["id"]))
    # plugs in a hook-up: the action that names the lead (label or id), else the first action that plugs anything
    for p in plugs:
        if p["where"][0] == "hookup":
            n = p["where"][1]
            p["where"] = ("sub", hook_subs[n][_match_action(p, hooks[n]["actions"])])

    # ---------- write the sub-steps
    for st in steps:
        hx = st.get("hx", st["title"])
        new = []
        for n, h in hooks.items():
            if h["title"] == hx and h.get("before_sub") is None:
                new += hook_subs[n]
        for sub in st["subs"]:
            for n, h in hooks.items():
                if h["title"] == hx and h.get("before_sub") is not None and sub.get("hx") == h["before_sub"]:
                    new += hook_subs[n]
            bp = [p for p in plugs if p["where"][0] == "before" and p["where"][1] is sub]
            if bp:
                ps = dict(caption=_plug_caption(bp), moves=[], dur=2.4, fasteners=[f"{p['label']}: into {p['mates']}" for p in bp])
                new.append(ps)
                for p in bp:
                    p["where"] = ("sub", ps)
            new.append(sub)
            for p in plugs:
                if p["where"][0] == "at" and p["where"][1] is sub:
                    p["where"] = ("sub", sub, "at")
            mine = [it for it in items if it.get("after") is sub]
            groups = {}                                   # W40b: a lead with its own path text (harness.route_paths: the D20
            for it in mine:                               # leads) gets its own pre-wire / lay sub-step after the others
                groups.setdefault(_item_path(it), []).append(it)
            for path in sorted(groups, key=lambda k: k is not None):
                grp = groups[path]
                cap = _prewire_caption(grp) + (" " + path if path else "")
                pw = dict(caption=cap, fasteners=_prewire_chips(grp), moves=[], dur=3.2 if not path else 3.6)
                new.append(pw)
                for it in grp:
                    it["in"] = pw
                for p in plugs:
                    if p["where"][0] == "once" and p["item"] in grp:
                        p["where"] = ("sub", pw, "once")
        st["subs"] = new
    pos = {id(sub): (si, j) for si, st in enumerate(steps) for j, sub in enumerate(st["subs"])}
    part_step = {}
    for it in items:                                          # grow the tube and its ties, then show the connectors
        sub = it["in"]
        k = sum(1 for m in sub["moves"] if m.get("grow"))
        t0 = round(min(0.3, 0.03 * k), 3)
        sub["moves"].append({"parts": [it["tube"], it["tube"] + "_ties"], "grow": True, "t": [t0, round(t0 + 0.6, 3)]})
        if it["rest"]:
            sub["moves"].append({"parts": it["rest"], "from": [0, 0, 1], "dist": 0, "t": [round(t0 + 0.55, 3), round(t0 + 0.56, 3)]})
        si = pos[id(sub)][0]
        for x in [it["tube"], it["tube"] + "_ties"] + it["rest"]:
            part_step[x] = si
    for p in plugs:
        sub, how = p["where"][1], (p["where"][2] if len(p["where"]) > 2 else "")
        if pos[id(sub)] < pos[id(p["item"]["in"])]:
            if sub is not p["item"].get("after"):                 # "at sub-step K" with the pre-wire right after K is fine
                warnings.append(f"{p['pid']}: harness_build.md plugs it ({p['when']}) before it is pre-wired; plugged at its pre-wire sub-step instead")
            sub, how = p["item"]["in"], "once"
        t = {"once": (0.68, 0.96), "at": (0.0, 0.3)}.get(how, (0.2, 0.85))
        sub["moves"].append({"plug": [p["conn"]], "t": list(t)})
        if p["mate"]:
            specs.append(dict(name=p["mate"], kind="mate", c=p["c"], colour="mate"))
            sub["moves"].append({"parts": [p["mate"]], "from": [0, 0, 1], "dist": 0, "t": [t[0], round(t[0] + 0.01, 3)]})
            part_step[p["mate"]] = pos[id(sub)][0]
        chip = f"{p['label']}: into {p['mates']}"
        if chip not in sub.get("fasteners", []):
            sub.setdefault("fasteners", []).append(("Plug " if how in ("at", "once") else "") + chip)
        if how == "once" and "lug" not in sub["caption"]:
            many = " both " in sub["caption"] or "each lead" in sub["caption"]
            sub["caption"] = sub["caption"].rstrip(".") + (", then plug them in at once." if many else ", then plug it in at once.")
    # ---------- v5: clock-spring spirals, wound into their cassette on the bench: each rides every (non-"rest") move of the
    # cassette part that carries it (harness "spiral_with": joint -> that part, "{s}" = the arm)
    sw = hs.get("spiral_with", {})
    for sp in H.get("spirals", []):
        if not sp.get("points") or sp["joint"] not in sw:
            continue
        side = sp["side"]
        nm = f"h_SP-{sp['joint']}-{side.upper()}"
        host = sw[sp["joint"]].replace("{s}", side)
        specs.append(dict(name=nm, kind="tube", P=sp["points"], r=sp.get("t", 2.3) / 2, colour="cable_ribbon", flat=True, spiral=True))
        hit = None
        for si, st in enumerate(steps):
            for sub in st["subs"]:
                for m in sub["moves"]:
                    if "plug" in m or m.get("rest") or m.get("grow"):
                        continue
                    if any(fnmatch.fnmatchcase(host, q.replace("{s}", side).replace("{S}", side.upper())) for q in m["parts"]):
                        pat = f"h_SP-{sp['joint']}-" + ("{S}" if any("{s}" in q for q in m["parts"]) else side.upper())
                        if pat not in m["parts"]:
                            m["parts"] = m["parts"] + [pat]
                        hit = si if hit is None else hit
        if hit is None:
            raise SystemExit(f"harness: spiral {nm}: no move carries {host}")
        part_step[nm] = hit
    for si, st in enumerate(steps):
        st["parts"] = [n for n, s in part_step.items() if s == si] + st["parts"]
    sd["_harness"] = specs


def _match_action(p, acts):
    ids = {p["pid"], p["label"].split(" ")[0].rsplit("-", 1)[0] if p["label"].count("-") >= 2 else p["label"].split(" ")[0]}
    for i, a in enumerate(acts):
        a2 = re.sub(r"\bL/R-(\w+)", r"L-\1 R-\1", a)
        for m in re.finditer(r"\b([A-Z])-([A-Z]+)\d+ … \1-\2\d+", a2):   # B-W000 … B-W270: the whole family
            if re.match(rf"{m.group(1)}-{m.group(2)}\d+$", p["pid"]):
                return i
        if any(re.search(rf"\b{re.escape(x)}\b", a2) for x in ids if x):
            return i
    stem = p["stem"].split(" ")[0].lower()
    for i, a in enumerate(acts):
        if re.search(rf"\b{re.escape(stem)}", a.lower()):
            return i
    return next((i for i, a in enumerate(acts) if "lug" in a), 0)


def _plug_caption(ps):
    stems = _join([p["stem"] for p in ps])
    labs = _join([p["label"] for p in ps])
    why = _lc(ps[0]["reason"])
    if why and len(why.split()) <= 3:
        why = f"{why} goes on next"
    return f"Plug the {stems} lead{'s' if len(ps) > 1 else ''} ({labs}) into {'their drops' if len(ps) > 1 else ps[0]['mates']} now" + \
           (f": {why}." if why else ".")


def _item_path(it):
    """W40b: the path text harness_guide.json gives this pigtail / trunk segment (D20 lead paths), or None."""
    return (it["pt"] if it["kind"] == "pigtail" else it["seg"]).get("path")


def _prewire_caption(its):
    pig = [it for it in its if it["kind"] == "pigtail"]
    out = []
    if pig:
        stems = list(dict.fromkeys(_stem(it["pt"]["module"]) for it in pig))
        stems = [x for x in stems if not any(x != y and x.lower() in y.lower() for y in stems)]
        labs = _join([it["pt"]["label"] for it in pig])
        lr = len(pig) == 2 and {it["pt"]["label"][0] for it in pig} == {"L", "R"}
        if len(stems) == 1 and (len(pig) == 1 or lr):
            pt = pig[0]["pt"]
            two = lr
            both = "both " if two else ("the " if len(pig) == 1 else f"the {len(pig)} ")
            conn = pt["connector"]
            park = f"park {'each' if two else 'its'} {conn} ({pt['park']})" if conn != "solder" else "solder it into the ribbon's spare core"
            out.append(f"Pre-wire {both}{stems[0]}{'s' if len(pig) > 1 and not stems[0].endswith('s') else ''}: fit the lead, route it along its path, "
                       f"tie it down, {park} and label {'them' if two else 'it'} {labs}.")
        else:
            out.append(f"Pre-wire the {_join(stems)}: each lead is fitted, routed along its path and tied down, its connector parked and labelled ({labs}).")
    groups = {}
    for it in its:
        if it["kind"] == "trunk":
            nm = re.sub(r" \(.*\)$", "", it["tr"]["name"])
            key = re.sub(r"^[LR] ", "", nm)
            g = groups.setdefault(key, [it["seg"] is it["tr"]["segments"][0], set()])
            g[1].add(nm)
    for key, (is_first, names) in groups.items():
        two = len(names) == 2
        what = f"both {_lc(key)}s" if two else f"the {_lc(key)}"
        out.append(f"Lay {'' if is_first else 'the next run of '}{what} and tie {'them' if two else 'it'} down.")
    return " ".join(out)


def _lc(s):
    """Lower-case the first letter unless it starts an acronym (CAN, VBUS_B, L pitch ribbon)."""
    return s[0].lower() + s[1:] if s and not (len(s) > 1 and (s[1].isupper() or s[1] in "²_ -")) else s


def _prewire_chips(its):
    out = []
    for it in its:
        if it["kind"] == "pigtail":
            pt = it["pt"]
            conn = "soldered" if pt["connector"] == "solder" else pt["connector"]
            out.append(f"{pt['label']}: {conn}, cut {pt['cut_length_m'] * 1000:.0f} mm, {it['nties']} tie{'s' if it['nties'] != 1 else ''}. Test: {pt['test']}")
        elif it["seg"] is it["tr"]["segments"][0]:
            tr = it["tr"]
            out.append(f"{tr['id']} {tr['name']}: cut {tr['cut_length_m'] * 1000:.0f} mm; {tr['ends']}")
    return out


def _park(c):
    """Parked = backed off its mate along its own axis (never past the end of the cable it hides)."""
    d = max(8.0, min(25.0, 0.7 * c["dims"][0]))
    return [round(-d * a, 2) for a in c["axis"]]


def _clip(P, a, b):
    """The polyline P without its first a mm and last b mm (None if nothing is left)."""
    P = np.asarray(P, float)
    L = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    if L[-1] - a - b < 1.0:
        return None
    t = np.r_[a, L[(L > a) & (L < L[-1] - b)], L[-1] - b]
    return np.array([np.interp(t, L, P[:, k]) for k in range(3)]).T


def build_harness(specs):
    out = []
    for s in specs:
        if s["kind"] == "tube":
            sec = 10 if s["r"] > 2.0 else (8 if s["r"] > 1.2 else 6)
            runs = [r for r in (s.get("runs") or [s["P"]]) if len(r) > 1]   # v5: a trunk segment broken at its clock springs
            m = trimesh.util.concatenate([tube(r, max(0.8, s["r"]), sec=sec, smooth=1, caps=True) for r in runs])
            e = dict(name=s["name"], colour=s["colour"], mesh=m, cable=True)
            if s.get("skip") and any(s["skip"]):                  # the checker's copy: the lead's terminations (where it leaves its
                Pc = [_clip(r, s["skip"][0] if k == 0 else 0.0, s["skip"][1] if k == len(runs) - 1 else 0.0) for k, r in enumerate(runs)]
                Pc = [r for r in Pc if r is not None]             # module / enters its connector) trimmed as rnd/parts/harness_cad.py
                if Pc:                                            # trims them (Route.skip)
                    e["chk"] = trimesh.util.concatenate([tube(r, max(0.8, s["r"]), sec=sec, smooth=1, caps=True) for r in Pc])
            out.append(e)
        elif s["kind"] == "ties":
            parts = []
            for t in s["ties"]:
                ring = _cyl(t["r"] + 0.6, -1.25, 1.25, 12)
                T = trimesh.geometry.align_vectors([0, 0, 1], t["axis"])
                T[:3, 3] = t["pos"]
                ring.apply_transform(T)
                parts.append(ring)
            if s.get("label_end"):                                # the heat-shrink label sleeve just behind the connector
                P = np.asarray(s["label_end"], float)
                a = unit(P[-1] - P[max(0, len(P) - 4)])
                sl = _cyl(s["r"] + 0.5, -14.0, -4.0, 12)
                T = trimesh.geometry.align_vectors([0, 0, 1], a)
                T[:3, 3] = P[-1]
                sl.apply_transform(T)
                parts.append(sl)
            if parts:
                out.append(dict(name=s["name"], colour=s["colour"], mesh=trimesh.util.concatenate(parts), cable=True, ordered=True))
            else:                                                 # nothing to draw: a tiny marker so every name exists
                b = trimesh.creation.box((0.01, 0.01, 0.01))
                b.apply_translation(s["at"])
                out.append(dict(name=s["name"], colour=s["colour"], mesh=b, cable=True, ordered=True))
        elif s["kind"] in ("conn", "mate"):
            c = s["c"]
            L, w, h = c["dims"]
            if s["kind"] == "mate":                               # the socket the plug goes into: its front half, a little larger
                b = trimesh.creation.box((0.5 * L, 1.14 * w, 1.14 * h))
                b.apply_translation([0.25 * L, 0, 0])
            else:
                b = trimesh.creation.box((L, w, h))
            ax = unit(c["axis"])
            ref = np.array([0, 0, 1.0]) if abs(ax[2]) < 0.9 else np.array([1.0, 0, 0])
            y = unit(np.cross(ref, ax))
            R = np.eye(4)
            R[:3, 0], R[:3, 1], R[:3, 2] = ax, y, np.cross(ax, y)
            R[:3, 3] = c["pos"]
            b.apply_transform(R)
            e = dict(name=s["name"], colour=s["colour"], mesh=b, harness=True)
            if s.get("park"):
                e["park"] = s["park"]
            out.append(e)
    return out



def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def rot_y(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


FRAMES = {"pitch": ("pitch",), "elbow": ("pitch", "elbow"), "wrist": ("pitch", "elbow", "wrist")}


def to_world(v, side, frame, poses):
    """A direction given in an arm frame (robot.py: mirror(y) for the right arm, then the pitch / elbow / wrist
    rotations, all about y while roll and yaw are 0 as in the export) -> world."""
    v = np.array(v, float) * [1, -1.0 if side == "r" else 1.0, 1]
    if frame:
        v = rot_y(sum(poses[side or "l"][k] for k in FRAMES[frame])) @ v
    return v


def stage_dir(f, side, frames):
    """A direction in a cartridge's stage frame (rnd/out/web/frames.json: +Z = its axis, out on the cartridge side;
    +X / +Y = the exit-slot angles 0° / 90° of rnd/assembly_seq.py) -> world."""
    key = f["stage"].replace("{s}", side) if side else f["stage"]
    fr = frames[key]
    return sum(c * np.array(fr[a]) for c, a in zip(f["dir"], ("x", "y", "z")))


def _side_pat(p, side):
    return p.replace("{s}", side).replace("{S}", side.upper()) if side else p


def resolve(steps_def, parts, poses, frames=None, plugs_out=None):
    """plugs_out (dict, optional) receives {part name: dict(v=park vector, s=step, j=sub, t=[t0, t1])} for every parked
    connector: it sits offset by v from its first appearance until its plug move eases it home."""
    names = [p["name"] for p in parts]
    by_name = {p["name"]: p for p in parts}
    step_of = {}
    for si, st in enumerate(steps_def):
        pats = []
        for pat in st["parts"]:
            pats += [_side_pat(pat, s) for s in ("l", "r")] if ("{s}" in pat or "{S}" in pat) else [pat]
        for n in names:
            if n not in step_of and any(fnmatch.fnmatchcase(n, pat) for pat in pats):
                step_of[n] = si
    missing = [n for n in names if n not in step_of]
    if missing:
        raise SystemExit(f"parts in no step: {missing}")
    steps = []
    plugs = {} if plugs_out is None else plugs_out
    for si, st in enumerate(steps_def):
        mine = [n for n in names if step_of[n] == si]
        moved = set()
        moves = []
        subs = []
        st_plugs = []
        named = {n for sub in st["subs"] for mv in sub["moves"] if "plug" not in mv and not mv.get("rest")
                 for side in (("l", "r") if any("{s}" in p or "{S}" in p for p in mv["parts"]) else (None,))
                 for n in mine if any(fnmatch.fnmatchcase(n, _side_pat(p, side)) for p in mv["parts"])}
        for ki, sub in enumerate(st["subs"]):
            focus = []                                            # the parts this sub-step moves (camera framing)
            for mv in sub["moves"]:
                if "plug" in mv:                                  # a parked connector (any earlier sub-step) eases into its mate
                    for n in mv["plug"]:
                        if n not in by_name or "park" not in by_name[n]:
                            raise SystemExit(f"step {si + 1}.{ki + 1}: plug {n}: no such parked connector")
                        if (step_of[n], 0) > (si, ki) or n in plugs:
                            raise SystemExit(f"step {si + 1}.{ki + 1}: plug {n} comes before its connector is placed, or twice")
                        plugs[n] = dict(v=by_name[n]["park"], s=si, j=ki, t=[round(x, 3) for x in mv["t"]])
                        st_plugs.append(names.index(n))
                        focus.append(("plug", n))
                    continue
                sides = ("l", "r") if any("{s}" in p or "{S}" in p for p in mv["parts"]) else (None,)
                for side in sides:
                    pats = [_side_pat(p, side) for p in mv["parts"]]
                    sel = [n for n in mine if any(fnmatch.fnmatchcase(n, p) for p in pats)]
                    if mv.get("rest"):                            # "the rest": what no other move of the step names (new CAD parts)
                        sel = [n for n in sel if n not in named]
                    if not sel:
                        raise SystemExit(f"step {si + 1}.{ki + 1}: move {mv['parts']} ({side}) matches nothing in the step")
                    t0, t1 = mv.get("t", (0.0, 1.0))
                    if side == "r":
                        t0, t1 = t0 + mv.get("rdelay", 0.0), t1 + mv.get("rdelay", 0.0)
                    groups = {}
                    if mv.get("grow"):                            # cables: drawn along their route, no travel
                        moves.append(dict(p=[names.index(n) for n in sel], v=[0, 0, 0], s=ki, g=1, t=[round(t0, 3), round(t1, 3)]))
                        moved.update(sel)
                        focus += sel
                        continue
                    if mv["from"] == "axis":                      # fasteners: each along its own axis, out by dist + its length
                        for gi, n in enumerate(sel):
                            v = unit(by_name[n]["ax"]) * (mv["dist"] + by_name[n]["L"])
                            dt = mv.get("stagger", 0.0) * gi
                            m = dict(p=[names.index(n)], v=[round(float(x), 2) for x in v], s=ki, t=[round(t0 + dt, 3), round(min(1.0, t1 + dt), 3)])
                            if mv.get("spin"):
                                m["spin"] = mv["spin"]
                            moves.append(m)
                        moved.update(sel)
                        focus += sel
                        continue
                    if "per" in mv:                               # one vector per regex group (e.g. per wheel module)
                        for n in sel:
                            k = re.match(mv["per"], n)
                            groups.setdefault(k.group(1) if k else n, []).append(n)
                    else:
                        groups[None] = sel
                    frame = mv.get("frame")
                    for gi, g in enumerate(groups.values()):
                        f = mv["from"]
                        bb = np.vstack([by_name[n]["mesh"].bounds for n in g])
                        lo, hi = bb.min(axis=0), bb.max(axis=0)
                        if f in ("radial", "-radial"):
                            c = (lo + hi) / 2
                            v = unit([c[0], c[1], 0.0]) * (1 if f == "radial" else -1)
                        else:
                            v = unit(stage_dir(f, side, frames) if isinstance(f, dict) else to_world(f, side, frame, poses))
                        dist = mv["dist"]
                        if dist > 0 and not mv.get("exact"):      # travel at least about one part-length (capped), so it reads on a phone
                            corners = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
                            ext = float(np.ptp(corners @ v))
                            dist = max(dist, min(ext, MAX_STRETCH), MIN_TRAVEL)
                        dt = mv.get("stagger", 0.0) * gi
                        moves.append(dict(p=[names.index(n) for n in g], v=[round(float(x), 2) for x in v * dist], s=ki,
                                          t=[round(t0 + dt, 3), round(min(1.0, t1 + dt), 3)]))
                        moved.update(g)
                        focus += g
            subs.append(dict({k: v for k, v in sub.items() if k != "moves"}, dur=sub.get("dur", 2.0), focus=focus))
        still = [n for n in mine if n not in moved]
        if still:
            raise SystemExit(f"step {si + 1} ({st['title']}): parts with no move: {still}")
        # framing box per sub-step: the moving parts (left arm only when both arms move) at their start and end poses
        for ki, sub in enumerate(subs):
            foc = sub.pop("focus")
            if any(isinstance(n, str) and n.startswith("l_") or isinstance(n, tuple) and n[1].startswith("h_L-") for n in foc):
                foc = [n for n in foc if not (isinstance(n, str) and n.startswith("r_") or isinstance(n, tuple) and n[1].startswith("h_R-"))]
            boxes = []
            for n in foc:
                if isinstance(n, tuple):                          # a plug: its parked and its home pose
                    lo, hi = by_name[n[1]]["mesh"].bounds
                    v = np.asarray(by_name[n[1]]["park"])
                    boxes += [lo, hi, lo + v, hi + v]
                    continue
                i = names.index(n)
                lo, hi = by_name[n]["mesh"].bounds
                for first in (ki, ki + 1):                        # offset at the start (moves from this sub on) and the end
                    off = np.zeros(3)
                    for m in moves:
                        if i in m["p"] and m["s"] >= first:
                            off += m["v"]
                    boxes += [lo + off, hi + off]
            if not boxes and ki > 0:                              # nothing moves (a test): keep the last view
                sub["box"] = subs[ki - 1]["box"]
                continue
            if not boxes:                                         # the finished robot: the whole thing
                boxes = [b for p in parts for b in p["mesh"].bounds]
            bx = np.array(boxes)
            sub["box"] = [[round(float(x), 1) for x in bx.min(axis=0)], [round(float(x), 1) for x in bx.max(axis=0)]]
        gp = [_side_pat(g, x) for g in st.get("ghost", []) for x in (("l", "r") if ("{s}" in g or "{S}" in g) else ("",))]
        ghost = [names.index(n) for n in names if step_of[n] < si and any(fnmatch.fnmatchcase(n, p) for p in gp)]
        steps.append(dict(parts=[names.index(n) for n in mine], moves=moves, ghost=ghost, subs=subs, plugs=st_plugs))
    return step_of, steps


def crease_split(mesh):
    """trimesh.graph.smooth_shade with a different flat-face rule: faces join a smoothing patch across edges flatter
    than CREASE, but a coplanar facet of 3 or more triangles (a real flat CAD face, not one quad of a tessellated
    cylinder) stays its own patch, so flat faces next to a fillet don't pick up shading streaks."""
    if len(mesh.face_adjacency) == 0:
        return mesh.copy()
    adj = mesh.face_adjacency[mesh.face_adjacency_angles < CREASE]
    facets = [f for f in mesh.facets if len(f) >= 3]
    nodes = None
    if facets:
        mask = np.ones(len(mesh.faces), dtype=bool)
        mask[np.hstack(facets)] = False
        adj = adj[mask[adj].all(axis=1)]
        nodes = np.unique(adj)
    comps = tgraph.connected_components(adj, min_len=2, nodes=nodes) + list(facets)
    seen = np.unique(np.hstack(comps)) if comps else np.zeros(0, int)
    rest = np.setdiff1d(np.arange(len(mesh.faces)), seen)
    comps += list(rest.reshape((-1, 1)))
    return mesh.submesh(comps, only_watertight=False, append=True)


def encode(mesh, keep_order=False):
    """Crease-split, quantised: (int16 positions, uint16 indices, bbox min, bbox max). No normals are stored (v4, for size):
    the page computes them per vertex, which on the crease-split mesh gives the same smooth patches and crisp edges.
    keep_order: a cable tube keeps its ring-by-ring face order so the page can draw it growing along the route."""
    m = mesh if keep_order else crease_split(mesh)
    v = np.asarray(m.vertices, float)
    f = np.asarray(m.faces, np.int64)
    if len(v) > 65535:
        raise SystemExit("part over 65535 vertices: split it or use uint32")
    lo, hi = v.min(axis=0), v.max(axis=0)
    span = np.where(hi - lo > 1e-9, hi - lo, 1.0)
    q = np.round((v - lo) / span * 65535.0) - 32768.0
    return q.astype("<i2"), f.astype("<u2"), lo, hi


def pad4(b: bytes) -> bytes:
    return b + b"\0" * (-len(b) % 4)


def load_frames(src):
    f = Path(src) / "frames.json"
    return json.loads(f.read_text()) if f.exists() else {}


def load_all(src, lst, sd):
    """CAD parts (torso split), then the fasteners (fasteners.json), the harness (harness_guide.json: tubes, ties,
    connectors and their mates) and any simplified cables (web_steps.json "cables"). Expands sd first (prepare)."""
    prepare(sd, src)
    parts = split_parts(load_parts(src, lst, sd.get("poses")), sd.get("split", []))
    by_name = {p["name"]: p for p in parts}
    return parts + load_fasteners(src) + build_harness(sd.get("_harness", [])) + build_cables(sd.get("cables", []), by_name)


def main(argv):
    out, src, lst, steps_path = _args(argv)
    sd = json.loads(steps_path.read_text())
    parts = load_all(src, lst, sd)
    pk = {}
    step_of, steps = resolve(sd["steps"], parts, sd["poses"], load_frames(src), pk)
    for w in sd.get("_warnings", []):
        print("  warning:", w)
    (out / "models").mkdir(parents=True, exist_ok=True)
    for old in list((out / "models").glob("s*.bin")) + list((out / "models").glob("s*.txt")):
        old.unlink()
    manifest, geoms = [], []
    blobs = {si: bytearray() for si in range(len(steps))}
    tris = 0

    def add_geom(mesh, si, keep_order=False):
        nonlocal tris
        q, f, lo, hi = encode(mesh, keep_order=keep_order)
        buf = blobs[si]
        o = len(buf)
        buf += pad4(q.tobytes()) + pad4(f.tobytes())
        tris += len(f)
        geoms.append(dict(s=si, o=o, nv=int(len(q)), ni=int(f.size), lo=[round(float(x), 3) for x in lo], hi=[round(float(x), 3) for x in hi]))
        return len(geoms) - 1

    # fasteners share one geometry per kind and size, stored with the first step that uses it (files load in order); the
    # page places each copy at its head point, its +Z turned onto its axis
    tkey = lambda e: (e["kind"], e["d"], e["L"])
    first = {}
    for p in parts:
        if "fx" in p:
            k = tkey(p["fx"])
            first[k] = min(first.get(k, 99), step_of[p["name"]])
    tpl = {}
    for i, p in enumerate(parts):
        si = step_of[p["name"]]
        e = dict(n=p["name"], c=p["colour"], s=si)
        if "fx" in p:                                     # fasteners: pivot (head top) and axis for the drive-in turn
            k = tkey(p["fx"])
            if k not in tpl:
                tpl[k] = add_geom(fastener_local(p["fx"]), first[k])
            e.update(g=tpl[k], pv=[round(float(x), 3) for x in p["pv"]], ax=[round(float(x), 5) for x in p["ax"]])
        else:
            e["g"] = add_geom(p["mesh"], si, keep_order=p.get("cable", False))
        if p["name"] in pk:                               # parked connector: offset until its plug sub-step
            e["pk"] = pk[p["name"]]
        manifest.append(e)
    files = []
    for si, b in blobs.items():
        if not b:                                         # a step that adds no parts (the finished robot)
            files.append(dict(path=None, bytes=0))
            continue
        fn = f"models/s{si + 1:02d}.txt"                  # base64 text: artifacts don't serve raw .bin
        txt = base64.b64encode(bytes(b)).decode("ascii")
        (out / fn).write_text(txt)
        files.append(dict(path=fn, bytes=len(txt)))
    lo = np.min([p["mesh"].bounds[0] for p in parts], axis=0)
    hi = np.max([p["mesh"].bounds[1] for p in parts], axis=0)
    nfx = [p["fx"] for p in parts if "fx" in p]
    counts = dict(fasteners=sum(1 for e in nfx if e["kind"] not in ("insert", "nut")), inserts=sum(1 for e in nfx if e["kind"] in ("insert", "nut")),
                  base_screws=sum(1 for e in nfx if e["key"].startswith("base_") and e["kind"] not in ("insert", "nut")),
                  base_inserts=sum(1 for e in nfx if e["key"].startswith("base_") and e["kind"] in ("insert", "nut")),
                  harness_parts=sum(1 for p in parts if p["name"].startswith("h_")), plugs=len(pk))
    doc = dict(
        meta=dict({k: v for k, v in sd.get("meta", {}).items()}, source=lst, parts=len(parts), triangles=int(tris), counts=counts,
                  bounds=[[round(float(x), 1) for x in lo], [round(float(x), 1) for x in hi]]),
        colours=sd["colours"], files=files, geoms=geoms, parts=manifest,
        steps=[dict({k: v for k, v in st.items() if k not in ("parts", "subs")}, **r) for st, r in zip(sd["steps"], steps)])
    (out / "steps.json").write_text(json.dumps(doc, separators=(",", ":")))
    (out / "index.html").write_text(PAGE.read_text())                  # page content only: the host adds the skeleton
    print(f"{len(parts)} parts, {tris} triangles, {len(steps)} steps -> {out}")
    for si, b in blobs.items():
        print(f"  s{si + 1:02d} {len(b) / 1e6:6.2f} MB  {sd['steps'][si]['title']}")


if __name__ == "__main__":
    main(sys.argv[1:])
