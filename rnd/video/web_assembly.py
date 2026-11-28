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
* parts listed under "split" are cut by a plane into two pieces (the printed torso halves are one solid in the CAD).

Meshes are not decimated: the CAD's facets are kept, vertices are split at creases sharper than CREASE so curved
faces shade smoothly and edges stay crisp, positions are quantised to int16 inside each part's bounding box
(≤ 0.02 mm), normals to int8, indices uint16. One file per step: models/sNN.txt (base64 of the binary layout). The page (web_assembly_page.html,
copied to OUT_DIR/index.html) decodes them; three.js 0.147.0 from jsDelivr.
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


def load_parts(src: Path, lst: str):
    prefix = lst.rsplit(".", 1)[0] + "_"
    parts = []
    for line in (src / lst).read_text().splitlines():
        if not line.strip():
            continue
        n, c = line.split()
        m = trimesh.load(src / f"{n}.stl", force="mesh")
        parts.append(dict(name=n[len(prefix):] if n.startswith(prefix) else n, colour=c, mesh=m))
    return parts


def split_parts(parts, splits):
    out = []
    for p in parts:
        sp = next((s for s in splits if s["part"] == p["name"]), None)
        if sp is None:
            out.append(p)
            continue
        nrm = np.array(sp["normal"], float)
        org = np.array(sp.get("origin", [0, 0, 0]), float)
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
    elif k == "dowel":
        parts.append(_cyl(d / 2, -L, 0.0, 14))
    elif k == "insert":
        parts.append(_minus(_cyl(0.7 * d, -L, 0.0, 10), _cyl(d / 2, -L - 1, 1, 10)))
    elif k == "vband":
        ri, w = d / 2 + 0.5, L
        parts.append(_minus(_cyl(ri + 5.5, -w / 2, w / 2, 48), _cyl(ri, -w / 2 - 1, w / 2 + 1, 48)))
        latch = trimesh.creation.box((12.0, 14.0, w + 2))
        latch.apply_translation([ri + 9.0, 0, 0])
        parts.append(latch)
    m = trimesh.util.concatenate(parts)
    T = trimesh.geometry.align_vectors([0, 0, 1], e["axis"])
    T[:3, 3] = e["head"]
    m.apply_transform(T)
    return m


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


def tube(P, r, sec=8):
    """A tube swept ring by ring along the route: faces run in order along it (the page grows it with drawRange)."""
    P = _smooth(np.asarray(P, float))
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
    for i in range(len(P) - 1):
        for k in range(sec):
            a, b = i * sec + k, i * sec + (k + 1) % sec
            faces += [[a, b, b + sec], [a, b + sec, a + sec]]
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


def resolve(steps_def, parts, poses, frames=None):
    names = [p["name"] for p in parts]
    by_name = {p["name"]: p for p in parts}
    step_of = {}
    for si, st in enumerate(steps_def):
        pats = []
        for pat in st["parts"]:
            pats += [pat.replace("{s}", s) for s in ("l", "r")] if "{s}" in pat else [pat]
        for n in names:
            if n not in step_of and any(fnmatch.fnmatchcase(n, pat) for pat in pats):
                step_of[n] = si
    missing = [n for n in names if n not in step_of]
    if missing:
        raise SystemExit(f"parts in no step: {missing}")
    steps = []
    for si, st in enumerate(steps_def):
        mine = [n for n in names if step_of[n] == si]
        moved = set()
        moves = []
        subs = []
        for ki, sub in enumerate(st["subs"]):
            focus = []                                            # the parts this sub-step moves (camera framing)
            for mv in sub["moves"]:
                sides = ("l", "r") if any("{s}" in p for p in mv["parts"]) else (None,)
                for side in sides:
                    pats = [p.replace("{s}", side) if side else p for p in mv["parts"]]
                    sel = [n for n in mine if any(fnmatch.fnmatchcase(n, p) for p in pats)]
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
            if any(n.startswith("l_") for n in foc):
                foc = [n for n in foc if not n.startswith("r_")]
            boxes = []
            for n in foc:
                i = names.index(n)
                lo, hi = by_name[n]["mesh"].bounds
                for first in (ki, ki + 1):                        # offset at the start (moves from this sub on) and the end
                    off = np.zeros(3)
                    for m in moves:
                        if i in m["p"] and m["s"] >= first:
                            off += m["v"]
                    boxes += [lo + off, hi + off]
            if not boxes:                                         # the finished robot: the whole thing
                boxes = [b for p in parts for b in p["mesh"].bounds]
            bx = np.array(boxes)
            sub["box"] = [[round(float(x), 1) for x in bx.min(axis=0)], [round(float(x), 1) for x in bx.max(axis=0)]]
        gp = [g.replace("{s}", x) for g in st.get("ghost", []) for x in (("l", "r") if "{s}" in g else ("",))]
        ghost = [names.index(n) for n in names if step_of[n] < si and any(fnmatch.fnmatchcase(n, p) for p in gp)]
        steps.append(dict(parts=[names.index(n) for n in mine], moves=moves, ghost=ghost, subs=subs))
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
    """Crease-split, quantised: (int16 positions, int8 normals, uint16 indices, bbox min, bbox max). keep_order: a cable
    tube keeps its ring-by-ring face order (and its smooth normals) so the page can draw it growing along the route."""
    m = mesh if keep_order else crease_split(mesh)
    v = np.asarray(m.vertices, float)
    f = np.asarray(m.faces, np.int64)
    n = np.asarray(m.vertex_normals, float)
    if len(v) > 65535:
        raise SystemExit("part over 65535 vertices: split it or use uint32")
    lo, hi = v.min(axis=0), v.max(axis=0)
    span = np.where(hi - lo > 1e-9, hi - lo, 1.0)
    q = np.round((v - lo) / span * 65535.0) - 32768.0
    nq = np.clip(np.round(n * 127.0), -127, 127)
    return q.astype("<i2"), nq.astype("i1"), f.astype("<u2"), lo, hi


def pad4(b: bytes) -> bytes:
    return b + b"\0" * (-len(b) % 4)


def load_frames(src):
    f = Path(src) / "frames.json"
    return json.loads(f.read_text()) if f.exists() else {}


def load_all(src, lst, sd):
    """CAD parts (torso split), then the fasteners (fasteners.json) and the cables (web_steps.json "cables")."""
    parts = split_parts(load_parts(src, lst), sd.get("split", []))
    by_name = {p["name"]: p for p in parts}
    return parts + load_fasteners(src) + build_cables(sd.get("cables", []), by_name)


def main(argv):
    out, src, lst, steps_path = _args(argv)
    sd = json.loads(steps_path.read_text())
    parts = load_all(src, lst, sd)
    step_of, steps = resolve(sd["steps"], parts, sd["poses"], load_frames(src))
    (out / "models").mkdir(parents=True, exist_ok=True)
    for old in list((out / "models").glob("s*.bin")) + list((out / "models").glob("s*.txt")):
        old.unlink()
    manifest = []
    blobs = {si: bytearray() for si in range(len(steps))}
    tris = 0
    for i, p in enumerate(parts):
        si = step_of[p["name"]]
        q, nq, f, lo, hi = encode(p["mesh"], keep_order=p.get("cable", False))
        buf = blobs[si]
        o = len(buf)
        buf += pad4(q.tobytes()) + pad4(nq.tobytes()) + pad4(f.tobytes())
        tris += len(f)
        e = dict(n=p["name"], c=p["colour"], s=si, o=o, nv=int(len(q)), ni=int(f.size),
                 lo=[round(float(x), 3) for x in lo], hi=[round(float(x), 3) for x in hi])
        if "pv" in p:                                     # fasteners: pivot (head top) and axis for the drive-in turn
            e.update(pv=[round(float(x), 3) for x in p["pv"]], ax=[round(float(x), 5) for x in p["ax"]])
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
    doc = dict(
        meta=dict(sd.get("meta", {}), source=lst, parts=len(parts), triangles=int(tris),
                  bounds=[[round(float(x), 1) for x in lo], [round(float(x), 1) for x in hi]]),
        colours=sd["colours"], files=files, parts=manifest,
        steps=[dict({k: v for k, v in st.items() if k not in ("parts", "subs")}, **r) for st, r in zip(sd["steps"], steps)])
    (out / "steps.json").write_text(json.dumps(doc, separators=(",", ":")))
    (out / "index.html").write_text(PAGE.read_text())                  # page content only: the host adds the skeleton
    print(f"{len(parts)} parts, {tris} triangles, {len(steps)} steps -> {out}")
    for si, b in blobs.items():
        print(f"  s{si + 1:02d} {len(b) / 1e6:6.2f} MB  {sd['steps'][si]['title']}")


if __name__ == "__main__":
    main(sys.argv[1:])
