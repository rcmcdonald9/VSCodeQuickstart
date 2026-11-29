"""docs/rnd/task_sim.md from docs/rnd/task_sim.json (python -m rnd.tasks_sim.report). The tables are generated; the
analysis text (root causes, implications) is written from those results and lives in ANALYSIS below."""
from __future__ import annotations

import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DOCS = ROOT / "docs" / "rnd"

TASK_ORDER = ["basket", "fetch", "floor", "kitchen", "shelf", "vacuum", "towel", "tshirt"]
TITLES = {"basket": "Laundry basket floor → bed (R2d, 9.07 kg, 2 hands)", "fetch": "Fetch / tidy: object table → counter",
          "floor": "Floor pickup: TV remote → toy bin", "kitchen": "Kitchen: plate, dish rack → dishwasher lower rack",
          "shelf": "High shelf: box 1.40 m → 0.80 m shelf", "vacuum": "Stick vacuum, 2 hands, 4 lanes",
          "towel": "Fold a hand towel (flex cloth, 2 hands)", "tshirt": "Fold a T-shirt (flex cloth, 2 hands)"}


def fmt_fail(f):
    if not f:
        return "—"
    k, why = f
    why = why.replace("|", "/")
    return f"**{k}**: {why[:170]}"


def row_for(key, r):
    n = r.get("nominal", {})
    mc = r.get("mc")
    mc_s = f"{mc['ok']}/{mc['n']}" if mc else "—"
    if mc and mc.get("fails"):
        mc_s += " (" + ", ".join(f"{k} {v}" for k, v in mc["fails"].items()) + ")"
    cyc = f"{n.get('cycle', 0):.0f}" if n.get("ok") else f"({n.get('cycle', 0):.0f})"
    if mc and mc.get("cycle_med"):
        cyc += f", MC median {mc['cycle_med']:.0f}"
    wj = n.get("worst_joint")
    tq = f"{wj} {n.get('worst_peak_use', 0):.0%} of peak / {n.get('worst_rated_use', 0):.0%} of rated" if wj else "—"
    over = n.get("over_rated_s") or {}
    if over:
        tq += "; > rated: " + ", ".join(f"{k} {v:.0f} s" for k, v in list(over.items())[:3])
    z = n.get("zmp_oct_mm")
    zd = n.get("zmp_dia_mm")
    tip = "—" if z is None else f"{z:.0f} / {zd:.0f}"
    return f"| {r.get('label', key)} | {'✅ pass' if n.get('ok') else '❌ fail'} | {fmt_fail(n.get('fail'))} | {mc_s} | {cyc} | {tq} | {tip} |"


# task: (hands, as-designed run, limiting factor in words, (variant run, what it changes) or None, human time s ESTIMATE)
SUMMARY = {
    "basket": (2, "basket/d20", "reach: with the hands down on the end bars, the elbows meet the basket rim at handles ≈ 0.74–0.77 m (lift at its 1.05 m top); a 0.55 m bed needs ≥ 0.83 m; LOAD_WS z ≤ 0.80 also blocks it",
               ("basket/d20_lift", "lift + mast +0.10 m, load box z ≤ 0.85 m"), 15),
    "fetch": (1, "fetch/as", "gripper opening for ≥ 50 mm objects (a Ø66 can is knocked over); counter placement only ≈ 8 cm deep (elbow vs counter edge)",
              None, 8),
    "floor": (1, "floor/as", "top-down floor reach has ≈ 1 cm to spare at the lift's 0.35 m bottom; the D21 hook foot sets the grasp height",
              ("floor/nohook", "without the hook foot"), 5),
    "kitchen": (1, "kitchen/as", "the elbow hits the lower rack's front when the plate goes down into it from beyond the open door",
                ("kitchen/nohook", "without the hook foot"), 6),
    "shelf": (1, "shelf/as", "the D21 hook foot (9 mm proud at the fingertip) stops the fingers closing on the box; 1.45 m is at the edge of reach",
              ("shelf/nohook", "without the hook foot"), 5),
    "vacuum": (2, "vacuum/as", "LOAD_WS x ≤ 0.45 m (> 1 kg declared) puts the handle 0.19 m out, against the torso: the right hand cannot reach it",
               ("vacuum/wide", "load box x ≤ 0.65 m for a floor-supported tool"), 20),
    "towel": (2, "towel/as", "reach: laying the far half at 0.35 m into a 0.75 m table puts the elbow on the table top; with the lift raised the open-loop fold drags the towel",
              ("towel/nohook_lift20", "no hook foot, lift + mast +0.20 m"), 10),
    "tshirt": (2, "tshirt/nohook", "reach: the bottom-up fold carries the hem 0.62 m away from the robot; 0.12 m short even with the lift +0.20 m",
               ("tshirt/nohook_lift20", "no hook foot, lift + mast +0.20 m"), 15),
}


def summary(runs):
    L = ["## Summary", "",
         "| Task | Hands | As designed | Limiting factor | Cheapest fix simulated | With the fix | Monte Carlo (noise) | Cycle (s) / human (ESTIMATE) |",
         "|---|---|---|---|---|---|---|---|"]
    for t in TASK_ORDER:
        if t not in SUMMARY:
            continue
        h, k0, why, fix, hum = SUMMARY[t]
        r0 = runs.get(k0, {}).get("nominal", {})
        as_ok = "✅ feasible" if r0.get("ok") else "❌ not feasible"
        fx, fx_ok, mc_s, cyc = "—", "—", "—", "—"
        best = runs.get(k0, {})
        if fix:
            k1, what = fix
            r1 = runs.get(k1, {})
            fx = what
            fx_ok = ("✅ pass" if r1.get("nominal", {}).get("ok") else "❌ still fails: " + (r1.get("nominal", {}).get("fail") or ["?"])[0]) if r1 else "not run"
            if r1.get("nominal", {}).get("ok"):
                best = r1
        if best.get("nominal", {}).get("ok"):
            cyc = f"{best['nominal']['cycle']:.0f} / {hum}"
        mc = best.get("mc") or runs.get(k0, {}).get("mc")
        if mc:
            mc_s = f"{mc['ok']}/{mc['n']}"
        L.append(f"| {TITLES[t]} | {h} | {as_ok} | {why} | {fx} | {fx_ok} | {mc_s} | {cyc} |")
    return L


def main():
    data = json.loads((DOCS / "task_sim.json").read_text())
    for extra in sorted(DOCS.glob("task_sim_batch_*.json")):    # batches run in parallel (cloth, dexterity map): merged into one
        e = json.loads(extra.read_text())
        data["runs"].update(e.get("runs", {}))
        if e.get("dexmap"):
            data["dexmap"] = e["dexmap"]
        extra.unlink()
    (DOCS / "task_sim.json").write_text(json.dumps(data, indent=1))
    runs = data["runs"]
    L = []
    L.append(Path(__file__).with_name("task_sim_head.md").read_text().rstrip())
    L += [""] + summary(runs)
    L.append(Path(__file__).with_name("task_sim_findings.md").read_text().rstrip())
    L += ["", "## Results by task (generated from docs/rnd/task_sim.json)", "",
          "Columns: nominal run (no noise) pass / fail and the first limiting factor; Monte Carlo success (pose, object, mass, "
          "friction, base start and joint-zero noise; perception σ 10 mm head / 3 mm wrist); cycle time of the scripted run "
          "(s, timed by the supervisor's caps; in brackets when the run failed part-way); the worst arm joint's torque; the "
          "minimum dynamic ZMP margin to the locked-caster octagon / the wheels-only diamond (mm).", ""]
    for t in TASK_ORDER:
        keys = [k for k in runs if k.startswith(t + "/")]
        if not keys:
            continue
        L += [f"### {TITLES[t]}", "", "| Configuration | Nominal | Limiting factor (first failure) | Monte Carlo | Cycle (s) | Worst joint torque | ZMP oct / dia (mm) |",
              "|---|---|---|---|---|---|---|"]
        for k in keys:
            L.append(row_for(k, runs[k]))
        ex = [runs[k]["nominal"].get("extra") for k in keys if runs[k].get("nominal", {}).get("extra")]
        for k in keys:
            e = runs[k].get("nominal", {}).get("extra") or {}
            if e:
                L.append(f"\n{runs[k]['label']}: " + ", ".join(f"{a} {b:.2f}" if isinstance(b, float) else f"{a} {b}" for a, b in e.items()))
        pngs = [runs[k].get("png") for k in keys if runs[k].get("png")]
        L.append("")
        for p in pngs[:3]:
            L.append(f"![{t}](../../{p})")
        L.append("")
    if data.get("dexmap"):
        L += ["## Dexterity map: what each task needs vs what the arm reaches", "",
              "Approach directions reachable at each task's key hand position (right arm, any wrist roll, joint limits − 3°, "
              "self-collision, no furniture), and whether the direction the task needs is among them. Margin = angle from the "
              "needed direction to the nearest unreachable one on the 22.5° / 45° grid.", "",
              "| Task | Key pose | Directions reachable | Needed direction reachable | Margin | Wrist at the solution (pitch / roll) |", "|---|---|---|---|---|---|"]
        for r in data["dexmap"]:
            w = r.get("wrist")
            ws = f"{w['wpitch']:.0f}° / {w['wroll']:.0f}°" if w else "—"
            L.append(f"| {r['task']} | {r['label']} | {r['frac']:.0%} | {'✅' if r['req_ok'] else '❌'} | {r['margin']:.0f}° | {ws} |")
        L += ["", "![dexterity map](../../rnd/out/tasks_sim/dexterity_map.png)", ""]
    L.append(Path(__file__).with_name("task_sim_tail.md").read_text().rstrip())
    (DOCS / "task_sim.md").write_text("\n".join(L) + "\n")
    print("wrote", DOCS / "task_sim.md")


if __name__ == "__main__":
    main()
