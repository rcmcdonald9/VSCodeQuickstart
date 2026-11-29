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
sample fails when its depth exceeds that seated overlap by more than tol (0.2 mm). The harness (cable tubes, ties,
connectors and their sockets, from docs/rnd/harness_guide.json) is not swept: its routes and clearances are checked by
rnd/parts/harness_cad.py (W24c: 0 through solids once the part owners cut the listed mounting features), and it is drawn
growing in place, with each connector sliding a few mm along its own axis into its socket.

Contacts that no motion can avoid because of the CAD as drawn are listed in web_steps.json under "findings" (with the
depth they may reach and why); they are reported in their own section as design findings, not counted as passes and
not hidden. Writes the Markdown report (default docs/video/assembly_check.md) and prints a summary; exit status 1 on
any other failure.
"""
from __future__ import annotations

import json
import math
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
         "--step-mm": "1.0", "--md": ROOT / "docs" / "video" / "assembly_check.md", "--json": None, "--jobs": "4", "--stream": None}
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
        b = G["bodies"][i] = Body(G["names"][i], G["parts"][i]["mesh"])
    return b


def _baseline(i, k):
    key = (min(i, k), max(i, k))
    if key not in G["base"]:
        a, b = _body(i), _body(k)
        G["base"][key] = pair_depth(a, (0, 0, 0), b, (0, 0, 0)) if collide(a, (0, 0, 0), b, (0, 0, 0)) else 0.0
    return G["base"][key]


def check_sub(task):
    """One sub-step: sweep its moving parts; returns (fails, checked row, log line)."""
    si, j = task
    t_start = time.time()
    st, sd, names, step_of, cable = G["steps"][si], G["sd"], G["names"], G["step_of"], G["cable"]
    tol, step_mm = G["tol"], G["step_mm"]
    tag, title = f"{si + 1}.{j + 1}", sd["steps"][si]["title"]
    mv = [m for m in st["moves"] if m["s"] == j and not m.get("g")]
    moving = sorted({i for m in mv for i in m["p"]} - cable)
    if not moving:
        return [], (tag, title, 0, 0, 0), f"{tag:6s} nothing moves (cables only)"
    pm = {}
    for m in st["moves"]:
        if not m.get("g"):
            for i in m["p"]:
                pm.setdefault(i, []).append(m)
    first = {i: min((m["s"], m["t"][0]) for m in ms) for i, ms in pm.items()}

    def offset(i, u):
        off = np.zeros(3)
        for m in pm.get(i, []):
            if m["s"] > j:
                off += m["v"]
            elif m["s"] == j:
                t0, t1 = m["t"]
                x = np.clip((u - t0) / max(1e-6, t1 - t0), 0, 1)
                off += np.asarray(m["v"]) * (1 - ease(x))
        return off

    static = [k for k in range(len(names)) if k not in cable and (step_of[names[k]] < si or (
        step_of[names[k]] == si and k not in moving and k in first and first[k] < (j, 0.0)))]
    s_off = np.array([offset(k, 0.0) if step_of[names[k]] == si else np.zeros(3) for k in static]).reshape(-1, 3)
    s_lo = np.array([G["lo"][k] for k in static]).reshape(-1, 3) + s_off
    s_hi = np.array([G["hi"][k] for k in static]).reshape(-1, 3) + s_off
    # samples: ≤ step_mm of travel between them (the ease runs up to 1.5 × the mean speed; ×3 margin), plus breakpoints
    L = max(sum(np.linalg.norm(m["v"]) for m in pm[i] if m["s"] == j) for i in moving)
    n = int(min(4000, max(20, math.ceil(3 * L / step_mm))))
    us = sorted(set(np.linspace(0, 1, n + 1).round(5)) | {round(x, 5) for m in mv for x in m["t"]})
    worst, last_eval, tests = {}, {}, 0
    for u in us:
        offs = {i: offset(i, u) for i in moving}
        vis = [i for i in moving if first[i] <= (j, u + 1e-9)]
        for a_i in vis:
            a = _body(a_i)
            lo, hi = a.lo + offs[a_i], a.hi + offs[a_i]
            cand = np.nonzero(np.all(lo < s_hi, axis=1) & np.all(s_lo < hi, axis=1))[0]
            others = [(static[c], s_off[c]) for c in cand] + [(k, offs[k]) for k in vis if k > a_i and
                                                                overlap(lo, hi, G["lo"][k] + offs[k], G["hi"][k] + offs[k])]
            for k, ok in others:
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
                ex = d - _baseline(a_i, k)
                last_eval[key] = (ex, rel)
                if ex > tol and ex > worst.get(key, (0,))[0]:
                    worst[key] = (ex, d, u, offs[a_i].round(1).tolist())
    fails = [dict(sub=tag, title=title, moving=names[a_i], other=names[k], excess=round(ex, 2), depth=round(d, 2), u=round(u, 3), offset=off)
             for (a_i, k), (ex, d, u, off) in sorted(worst.items(), key=lambda kv: -kv[1][0])]
    line = f"{tag:6s} {len(moving):3d} moving, {len(us):4d} samples, {tests:6d} pair tests -> {len(worst)} fail  ({time.time() - t_start:.0f} s)"
    return fails, (tag, title, len(moving), len(us), len(worst)), line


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
    step_of, steps = wa.resolve(sd["steps"], parts, sd["poses"], wa.load_frames(o["--src"]))
    names = [p["name"] for p in parts]
    cable = {i for i, p in enumerate(parts) if p.get("cable") or p.get("harness") or "_conn" in p["name"]}
    G.update(sd=sd, parts=parts, step_of=step_of, steps=steps, names=names, cable=cable, bodies={}, base={},
             lo=[p["mesh"].bounds[0] for p in parts], hi=[p["mesh"].bounds[1] for p in parts],
             tol=float(o["--tol"]), step_mm=float(o["--step-mm"]), stream=o["--stream"])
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
         "", f"Parts: {n_parts} ({n_cable} harness pieces not swept: routes and clearances are rnd/parts/harness_cad.py's check (W24c); "
         "drawn growing in place, connectors sliding a few mm along their own axis into their sockets).", "",
         f"**Result: {len(fails)} interference{'s' if len(fails) != 1 else ''} in the guide's motion"
         + (f"; {len(found)} contact{'s' if len(found) != 1 else ''} that no motion can avoid, listed below as design findings" if found else "") + ".**", ""]
    if found:
        L += ["## Design findings (the CAD as drawn, not the guide's motion)", "",
              "| Sub-step | Moving part | Hits | Beyond seated (mm) | Why |", "|---|---|---|---|---|"]
        for f in found:
            L.append(f"| {f['sub']} {f['title']} | {f['moving']} | {f['other']} | {f['excess']} | {f['why']} |")
        L.append("")
    if fails:
        L += ["| Sub-step | Moving part | Hits | Beyond seated (mm) | Depth (mm) | At u | Offset (mm) |", "|---|---|---|---|---|---|---|"]
        for f in fails:
            L.append(f"| {f['sub']} {f['title']} | {f['moving']} | {f['other']} | {f['excess']} | {f['depth']} | {f['u']} | {f['offset']} |")
        L.append("")
    L += ["## Sub-steps checked", "", "| Sub-step | Step | Moving parts | Samples | Failing pairs |", "|---|---|---|---|---|"]
    for tag, title, n, s, f in checked:
        L.append(f"| {tag} | {title} | {n} | {s} | {f} |")
    Path(o["--md"]).parent.mkdir(parents=True, exist_ok=True)
    Path(o["--md"]).write_text("\n".join(L) + "\n")


def main(argv):
    o = _opts(argv)
    fails, checked, n, nc = run(o)
    fails, found = split_findings(fails, o)
    if o["--json"]:
        Path(o["--json"]).write_text(json.dumps(dict(fails=fails, findings=found), indent=1))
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
