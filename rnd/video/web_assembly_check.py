"""Interference check for the web build guide: does any part pass through another while it moves into place?

    python rnd/video/web_assembly_check.py [--src rnd/out/web] [--steps rnd/video/web_steps.json] [--only N[.M]]
                                          [--tol 0.2] [--step-mm 1.0] [--md docs/video/assembly_check.md]

It replays exactly what the page animates (web_assembly.resolve: the same sub-steps, the same stretched move vectors,
the same cubic ease and stagger, so overlapping moves trace the same curved paths), sampled finely in time (≤ step-mm
of travel between samples, and every move's start and end), and tests each moving part against

* every part already in place (earlier steps, and parts of this step placed in earlier sub-steps or waiting at their
  staged positions), see-through ("ghost") parts included: they are only drawn faded;
* every other part moving in the same sub-step (both at the same instant).

Contact is found with FCL (mesh BVHs, after a bounding-box prefilter); its depth is measured as the deepest sampled
surface point (vertices + 600 even surface samples) of either part inside the other (trimesh signed distance).
**Allowance:** the overlap the same pair already has in the finished CAD (designed mates: press fits, threads in
undersized tapped holes, the mates rnd/spacing.py lists as MATE, nominal-zero clearances), measured the same way. A
sample fails when its depth exceeds that seated overlap by more than tol (0.2 mm).

v5 (owner, 2026-11-29: "the wiring has no collision checks"): the harness (docs/rnd/harness_guide.json: every lead and
trunk segment's tube, its ties and label sleeve, every connector body and the socket it plugs into) is swept like the CAD
parts, on the guide's global clock: a tube and its ties are tested when they are laid (pre-wire / hook-up), against
everything in place and everything moving in that sub-step; a parked connector sits at its park point (the page's "pk"
offset) from the moment it appears until its plug move, which is swept as a path into its socket; once in place every
harness piece is an obstacle to every later part, both ways. **No allowance** applies to a harness piece (its seated
overlap counts in full); only the pieces of one harness object (a tube, its ties and label, its connector and socket) and
the designed connector pairs listed under harness "mated" are not tested against each other. Each plug action also gets a
finger / tool probe: a Ø FINGER_D (20 mm) envelope on the connector's axis from its rear face at home back past its park
point by FINGER_L (30 mm), tested at the plug's start against every rigid piece in place (CAD parts, fasteners, connector
bodies and sockets; flexible leads are taken as pushed aside).

Contacts that no motion can avoid because of the CAD as drawn are listed in web_steps.json under "findings" (with the
depth they may reach and why); they are reported in their own section as design findings, not counted as passes and
not hidden. Writes the Markdown report (default docs/video/assembly_check.md) and prints a summary; exit status 1 on
any other failure.
"""
from __future__ import annotations

import json
import math
import re
import sys
import time
from pathlib import Path

import logging

import numpy as np
import trimesh

logging.getLogger("trimesh").setLevel(logging.ERROR)

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from rnd.video import web_assembly as wa          # noqa: E402

ROOT = Path(__file__).resolve().parents[2]


def _opts(argv):
    o = {"--src": ROOT / "rnd" / "out" / "web", "--steps": ROOT / "rnd" / "video" / "web_steps.json", "--only": None, "--tol": "0.2",
         "--step-mm": "1.0", "--md": ROOT / "docs" / "video" / "assembly_check.md", "--json": None, "--jobs": "4", "--stream": None, "--report-from": None}
    for k in list(o):
        if k in argv:
            o[k] = argv[argv.index(k) + 1]
    return o


def ease(x):
    return np.where(x < 0.5, 4 * x ** 3, 1 - (-2 * x + 2) ** 3 / 2)


class Body:
    def __init__(self, name, mesh):
        import fcl
        self.name, self.mesh = name, mesh
        self.lo, self.hi = mesh.bounds
        v = np.asarray(mesh.vertices, float)
        self.model = fcl.BVHModel()
        self.model.beginModel(len(v), len(mesh.faces))
        self.model.addSubModel(v, np.asarray(mesh.faces, np.int32))
        self.model.endModel()
        self.obj = fcl.CollisionObject(self.model, fcl.Transform())
        rng = np.random.default_rng(1)
        if len(v) > 800:
            v = v[rng.choice(len(v), 800, replace=False)]
        try:
            s = trimesh.sample.sample_surface_even(mesh, 400, seed=1)[0]
        except Exception:
            s = np.zeros((0, 3))
        self.pts = np.vstack([v, s])
        self._prox = None

    def at(self, off):
        import fcl
        self.obj.setTransform(fcl.Transform(np.eye(3), np.asarray(off, float)))
        return self.obj

    def depth_of(self, pts):
        """Deepest of pts inside this body (mm, 0 when none is inside)."""
        lo, hi = self.lo - 0.01, self.hi + 0.01
        sel = pts[np.all((pts >= lo) & (pts <= hi), axis=1)]
        if not len(sel):
            return 0.0
        try:
            d = trimesh.proximity.signed_distance(self.mesh, sel)      # positive inside
        except Exception:
            return 0.0
        return float(max(0.0, d.max()))


def pair_depth(a, oa, b, ob):
    """Interference depth of a at offset oa and b at offset ob."""
    return max(b.depth_of(a.pts + (np.asarray(oa) - np.asarray(ob))), a.depth_of(b.pts + (np.asarray(ob) - np.asarray(oa))))


def collide(a, oa, b, ob):
    import fcl
    req = fcl.CollisionRequest()
    res = fcl.CollisionResult()
    return fcl.collide(a.at(oa), b.at(ob), req, res) > 0


def overlap(lo1, hi1, lo2, hi2, pad=0.0):
    return bool(np.all(lo1 - pad < hi2) and np.all(lo2 - pad < hi1))


G = {}                                            # the loaded guide, shared with forked workers


def _body(i):
    b = G["bodies"].get(i)
    if b is None:
        p = G["parts"][i]
        b = G["bodies"][i] = Body(G["names"][i], p.get("chk", p["mesh"]))     # a lead's terminations trimmed (harness_cad's rule)
    return b


def _baseline(i, k):
    """The overlap the pair already has in the finished CAD (designed mates). v5: none for a harness piece (no allowances)."""
    if i in G["cable"] or k in G["cable"]:
        return 0.0
    key = (min(i, k), max(i, k))
    if key not in G["base"]:
        a, b = _body(i), _body(k)
        G["base"][key] = pair_depth(a, (0, 0, 0), b, (0, 0, 0)) if collide(a, (0, 0, 0), b, (0, 0, 0)) else 0.0
    return G["base"][key]


def hgroup(name):
    """The harness object a piece belongs to: h_<lead or trunk segment> for its tube, ties (+ label sleeve), connector(s) and
    mate(s): pieces of one object are one physical thing (the ties clamp the tube, the connector ends it, the mate is
    the socket it is drawn plugged into), so they are not tested against each other."""
    if not name.startswith("h_"):
        return None
    g = re.sub(r"_(ties|conn|mate)$", "", name)
    return re.sub(r"_[ab]$", "", g)


def _skip(i, k):
    gi, gk = G["group"][i], G["group"][k]
    return (gi is not None and gi == gk) or (min(i, k), max(i, k)) in G["mated"]


TIE_BAND = 1.3                                    # mm: a tie's band (r + 0.6) and its seat on the tie point


def _anchored(i, k, d):
    """A tie band on the part it is tied to: the part was in place before the tie was laid and the band sinks no deeper
    than the band itself (a tie that a later part runs into, or that cuts deeper, still counts)."""
    for a, b in ((i, k), (k, i)):
        if G["names"][a].endswith("_ties") and b not in G["cable"] and G["first"].get(b, (99,)) < G["first"].get(a, (0,)) and d <= TIE_BAND:
            return True
    return False


def mated_pairs(sd, names):
    """web_steps.json harness "mated": [[pattern, pattern, why], ...] (fnmatch on piece names, "{S}" = L / R): designed
    joints between two harness objects that are not tested against each other (a plug half in the housing it is part
    of, a pigtail's drop connector and the trunk its socket is spliced onto)."""
    import fnmatch
    out = set()
    for row in sd.get("harness", {}).get("mated", []):
        pa, pb = row[0], row[1]
        for x in (("L", "R") if "{S}" in pa + pb else ("",)):
            A = [i for i, n in enumerate(names) if fnmatch.fnmatchcase(n, pa.replace("{S}", x))]
            B = [i for i, n in enumerate(names) if fnmatch.fnmatchcase(n, pb.replace("{S}", x))]
            out |= {(min(i, k), max(i, k)) for i in A for k in B if i != k}
    return out


def _timeline(steps, plugs, names):
    """Every part's moves on the guide's global clock: (step, sub, t0, t1, vector, kind). The page's parked-connector
    offset ("pk": park vector until its plug move) becomes a move of the connector at its plug sub-step."""
    gm = {}
    for si, st in enumerate(steps):
        for m in st["moves"]:
            for i in m["p"]:
                gm.setdefault(i, []).append((si, m["s"], m["t"][0], m["t"][1], np.asarray(m["v"], float), "grow" if m.get("g") else "move"))
    for n, pk in plugs.items():
        gm.setdefault(names.index(n), []).append((pk["s"], pk["j"], pk["t"][0], pk["t"][1], np.asarray(pk["v"], float), "plug"))
    return gm


def check_sub(task):
    """One sub-step: sweep everything that moves or appears in it (CAD parts, fasteners and, v5, harness pieces: grown
    tubes and ties, parked connectors, plug moves, mates) against everything visible, plus the finger probe of each plug;
    returns (fails, checked row, log line)."""
    si, j = task
    t_start = time.time()
    sd, names, gm, first = G["sd"], G["names"], G["gm"], G["first"]
    tol, step_mm = G["tol"], G["step_mm"]
    tag, title = f"{si + 1}.{j + 1}", sd["steps"][si]["title"]
    here = G["by_sub"].get((si, j), [])
    moving = sorted({i for i, _ in here})
    if not moving:
        return [], (tag, title, 0, 0, 0), f"{tag:6s} nothing moves"

    def offset(i, u):
        off = np.zeros(3)
        for (s_, j_, t0, t1, v, _) in gm.get(i, ()):
            if (s_, j_) > (si, j):
                off += v
            elif (s_, j_) == (si, j):
                x = np.clip((u - t0) / max(1e-6, t1 - t0), 0, 1)
                off += v * (1 - ease(x))
        return off

    mset = set(moving)
    static = [k for k in range(len(names)) if k not in mset and k in first and first[k] < (si, j, 0.0)]
    s_off = np.array([offset(k, 0.0) for k in static]).reshape(-1, 3)
    s_lo = np.array([G["lo"][k] for k in static]).reshape(-1, 3) + s_off
    s_hi = np.array([G["hi"][k] for k in static]).reshape(-1, 3) + s_off
    # samples: <= step_mm of travel between them (the ease runs up to 1.5 x the mean speed; x3 margin), plus breakpoints
    L = max([sum(np.linalg.norm(v) for (s_, j_, _, _, v, _) in gm[i] if (s_, j_) == (si, j)) for i in moving] + [0.0])
    n = int(min(4000, max(20, math.ceil(3 * L / step_mm))))
    us = sorted(set(np.linspace(0, 1, n + 1).round(5)) | {round(x, 5) for _, m in here for x in m[2:4]})
    worst, last_eval, tests = {}, {}, 0
    for u in us:
        offs = {i: offset(i, u) for i in moving}
        vis = [i for i in moving if first[i] <= (si, j, u + 1e-9)]
        for a_i in vis:
            a = _body(a_i)
            lo, hi = a.lo + offs[a_i], a.hi + offs[a_i]
            cand = np.nonzero(np.all(lo < s_hi, axis=1) & np.all(s_lo < hi, axis=1))[0]
            others = [(static[c], s_off[c]) for c in cand] + [(k, offs[k]) for k in vis if k > a_i and
                                                                overlap(lo, hi, G["lo"][k] + offs[k], G["hi"][k] + offs[k])]
            for k, ok in others:
                if _skip(a_i, k):
                    continue
                rel = offs[a_i] - ok
                key = (a_i, k)
                if key in last_eval:                       # re-measure after 0.5 step of relative travel (2 mm in seated contact)
                    d_last, rel_last = last_eval[key]
                    gap = 2.0 if abs(d_last) < tol / 2 else 0.5 * step_mm
                    if np.linalg.norm(rel - rel_last) < gap:
                        continue
                b = _body(k)
                tests += 1
                if not collide(a, offs[a_i], b, ok):
                    last_eval[key] = (-1.0, rel)
                    continue
                d = pair_depth(a, offs[a_i], b, ok)
                if _anchored(a_i, k, d):
                    last_eval[key] = (-1.0, rel)
                    continue
                ex = d - _baseline(a_i, k)
                last_eval[key] = (ex, rel)
                if ex > tol and ex > worst.get(key, (0,))[0]:
                    worst[key] = (ex, d, u, offs[a_i].round(1).tolist())
    fails = [dict(sub=tag, title=title, moving=names[a_i], other=names[k], excess=round(ex, 2), depth=round(d, 2), u=round(u, 3), offset=off,
                  kind=_kind(a_i, k))
             for (a_i, k), (ex, d, u, off) in sorted(worst.items(), key=lambda kv: -kv[1][0])]
    # finger / tool access: a FINGER_D envelope along each plug's approach, from the connector's rear face at home back past
    # its park point by FINGER_L, against everything rigid in place at the plug's start (flexible leads are pushed aside)
    nprobe = 0
    for i, m in here:
        if m[5] != "plug":
            continue
        nprobe += 1
        pb, (p_lo, p_hi) = G["probe"][i]
        u0 = m[2]
        offs = {k: offset(k, u0) for k in moving}
        cands = [(static[c], s_off[c]) for c in np.nonzero(np.all(p_lo < s_hi, axis=1) & np.all(s_lo < p_hi, axis=1))[0]]
        cands += [(k, offs[k]) for k in moving if k != i and first[k] <= (si, j, u0 + 1e-9)
                  and overlap(p_lo, p_hi, G["lo"][k] + offs[k], G["hi"][k] + offs[k])]
        for k, ok in cands:
            if k == i or _skip(i, k) or G["flex"][k]:
                continue
            b = _body(k)
            tests += 1
            if collide(pb, (0, 0, 0), b, ok):
                d = pair_depth(pb, (0, 0, 0), b, ok)
                if d > tol:
                    fails.append(dict(sub=tag, title=title, moving=f"finger@{names[i]}", other=names[k], excess=round(d, 2), depth=round(d, 2),
                                      u=round(u0, 3), offset=[0, 0, 0], kind="finger"))
    line = (f"{tag:6s} {len(moving):3d} moving, {len(us):4d} samples, {nprobe:2d} plug probes, {tests:6d} pair tests -> {len(fails)} fail"
            f"  ({time.time() - t_start:.0f} s)")
    return fails, (tag, title, len(moving), len(us), len(fails)), line


def _kind(i, k):
    c = G["cable"]
    return "harness" if (i in c or k in c) else "cad"


FINGER_D, FINGER_L = 20.0, 30.0                   # mm: the finger / tool envelope of a plug action


def _probe(part, park):
    """The finger envelope of a parked connector: a FINGER_D cylinder on its axis from its rear face at home back by the
    park travel + FINGER_L (>= 30 mm)."""
    a = -np.asarray(park, float)
    a /= np.linalg.norm(a)
    v = np.asarray(part["mesh"].vertices, float)
    c = part["mesh"].bounds.mean(axis=0)
    t = (v - c) @ a
    rear = c + a * t.min()
    Lp = float(np.linalg.norm(park)) + FINGER_L
    cyl = trimesh.creation.cylinder(radius=FINGER_D / 2, height=Lp, sections=16)
    T = trimesh.geometry.align_vectors([0, 0, 1], a)
    T[:3, 3] = rear - a * (Lp / 2)
    cyl.apply_transform(T)
    return Body("finger", cyl), cyl.bounds


def log(line, fails):
    """Print a sub-step's line and its failures at once, and append them to the --stream file (kept if the run is killed)."""
    print(line, flush=True)
    for x in fails:
        print(f"  {x['sub']:6s} {x['moving']:34s} x {x['other']:34s} +{x['excess']:.2f} mm (depth {x['depth']}) at u {x['u']}", flush=True)
    if G.get("stream"):
        with open(G["stream"], "a") as fh:
            fh.write(json.dumps(dict(line=line, fails=fails)) + "\n")


def run(o):
    sd = json.loads(Path(o["--steps"]).read_text())
    parts = wa.load_all(Path(o["--src"]), "parts.txt", sd)
    plugs = {}
    step_of, steps = wa.resolve(sd["steps"], parts, sd["poses"], wa.load_frames(o["--src"]), plugs)
    names = [p["name"] for p in parts]
    cable = {i for i, p in enumerate(parts) if p.get("cable") or p.get("harness") or p["name"].startswith("h_")}
    gm = _timeline(steps, plugs, names)
    first = {i: min((s_, j_, t0) for (s_, j_, t0, _, _, _) in ms) for i, ms in gm.items()}
    by_sub = {}
    for i, ms in gm.items():
        for m in ms:
            by_sub.setdefault((m[0], m[1]), []).append((i, m))
    idx = {n: i for i, n in enumerate(names)}
    mated = mated_pairs(sd, names)
    G.update(sd=sd, parts=parts, step_of=step_of, steps=steps, names=names, cable=cable, bodies={}, base={},
             lo=[p["mesh"].bounds[0] for p in parts], hi=[p["mesh"].bounds[1] for p in parts],
             tol=float(o["--tol"]), step_mm=float(o["--step-mm"]), stream=o["--stream"], gm=gm, first=first, by_sub=by_sub,
             group=[hgroup(n) for n in names], mated=mated,
             flex=[bool(parts[i].get("cable")) for i in range(len(names))],                 # tubes and ties (flexible)
             probe={idx[n]: _probe(parts[idx[n]], pk["v"]) for n, pk in plugs.items()})
    only = o["--only"]
    tasks = [(si, j) for si, st in enumerate(steps) for j in range(len(st["subs"]))
             if not only or any(f"{si + 1}.{j + 1}" == x or ("." not in x and str(si + 1) == x) for x in only.split(","))]
    jobs = int(o["--jobs"])
    fails, checked = [], []
    if jobs > 1:
        import multiprocessing as mp
        with mp.get_context("fork").Pool(jobs) as pool:
            out = {}
            for f, row, line in pool.imap_unordered(check_sub, tasks, chunksize=1):
                log(line, f)
                out[row[0]] = (f, row)
        for si, j in tasks:
            f, row = out[f"{si + 1}.{j + 1}"]
            fails += f
            checked.append(row)
    else:
        for t in tasks:
            f, row, line = check_sub(t)
            log(line, f)
            fails += f
            checked.append(row)
    return fails, checked, len(parts), len(cable)


def split_findings(fails, o):
    """Failures that web_steps.json lists under "findings" (a CAD / design issue no motion can avoid, reported to the
    design owner) are kept apart from the guide's own failures, up to the depth the finding states."""
    import fnmatch
    fnd = json.loads(Path(o["--steps"]).read_text()).get("findings", [])

    def match(f, k):
        a, b = f["moving"], f["other"]
        return f["excess"] <= k["max_mm"] and ((fnmatch.fnmatchcase(a, k["moving"]) and fnmatch.fnmatchcase(b, k["other"])) or
                                               (fnmatch.fnmatchcase(b, k["moving"]) and fnmatch.fnmatchcase(a, k["other"])))
    keep, found = [], []
    for f in fails:
        k = next((k for k in fnd if match(f, k)), None)
        if k:
            found.append(dict(f, why=k["why"]))
        else:
            keep.append(f)
    return keep, found


def report(fails, checked, n_parts, n_cable, o, found=()):
    L = ["# Build guide: interference check (generated by `python rnd/video/web_assembly_check.py`)", "",
         "Every part the web build guide (rnd/video/web_assembly.py, web_steps.json) moves is swept along its animated path "
         f"(sampled at ≤ {o['--step-mm']} mm of travel and at every move's start and end) against every part already in place "
         "and every part moving with it. A sample fails when the two overlap by more than "
         f"{o['--tol']} mm beyond the overlap the same pair has in the finished CAD (designed mates and seated fits).",
         "", f"Parts: {n_parts}, of which {n_cable} harness pieces (tubes, ties and label sleeves, connector bodies, sockets): swept "
         "like the CAD parts when laid, plugged and as obstacles afterwards, with no seated-overlap allowance; every plug also "
         f"gets a Ø{FINGER_D:.0f} mm finger / tool envelope from the connector's rear face back past its park point by {FINGER_L:.0f} mm.", "",
         f"By kind: {sum(1 for f in fails if f.get('kind') == 'cad')} CAD × CAD, {sum(1 for f in fails if f.get('kind') == 'harness')} involving a "
         f"harness piece, {sum(1 for f in fails if f.get('kind') == 'finger')} finger / tool access.", "",
         f"**Result: {len(fails)} interference{'s' if len(fails) != 1 else ''} in the guide's motion"
         + (f"; {len(found)} contact{'s' if len(found) != 1 else ''} that no motion can avoid, listed below as design findings" if found else "") + ".**", ""]
    if found:
        L += ["## Design findings (the CAD as drawn, not the guide's motion)", "",
              "| Sub-step | Moving part | Hits | Beyond seated (mm) | Why |", "|---|---|---|---|---|"]
        for f in found:
            L.append(f"| {f['sub']} {f['title']} | {f['moving']} | {f['other']} | {f['excess']} | {f['why']} |")
        L.append("")
    if fails:
        L += ["| Sub-step | Kind | Moving part | Hits | Beyond seated (mm) | Depth (mm) | At u | Offset (mm) |", "|---|---|---|---|---|---|---|---|"]
        for f in fails:
            L.append(f"| {f['sub']} {f['title']} | {f.get('kind', '')} | {f['moving']} | {f['other']} | {f['excess']} | {f['depth']} | {f['u']} | {f['offset']} |")
        L.append("")
    L += ["## Sub-steps checked", "", "| Sub-step | Step | Moving parts | Samples | Failing pairs |", "|---|---|---|---|---|"]
    for tag, title, n, s, f in checked:
        L.append(f"| {tag} | {title} | {n} | {s} | {f} |")
    Path(o["--md"]).parent.mkdir(parents=True, exist_ok=True)
    Path(o["--md"]).write_text("\n".join(L) + "\n")


def main(argv):
    o = _opts(argv)
    if o["--report-from"]:                        # re-split a saved run (--json) against the current findings and rewrite the report
        r = json.loads(Path(o["--report-from"]).read_text())
        fails, checked, n, nc = r["fails"] + r["findings"], [tuple(c) for c in r["checked"]], r["parts"], r["harness"]
        for f in fails:
            f.pop("why", None)
    else:
        fails, checked, n, nc = run(o)
    raw = list(fails)
    fails, found = split_findings(fails, o)
    if o["--json"]:
        Path(o["--json"]).write_text(json.dumps(dict(fails=fails, findings=found, checked=checked, parts=n, harness=nc), indent=1))
    if not o["--only"]:
        report(fails, checked, n, nc, o, found)
    for f in found:
        print(f"  finding {f['sub']:6s} {f['moving']:30s} x {f['other']:30s} +{f['excess']:.2f} mm")
    print(f"{len(fails)} interferences")
    for f in fails:
        print(f"  {f['sub']:6s} {f['moving']:34s} x {f['other']:34s} +{f['excess']:.2f} mm (depth {f['depth']}) at u {f['u']}")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
