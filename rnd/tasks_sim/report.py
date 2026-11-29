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


def main():
    data = json.loads((DOCS / "task_sim.json").read_text())
    extra = DOCS / "task_sim_cloth.json"
    if extra.exists():                                   # a second batch run in parallel (cloth): merged here
        data["runs"].update(json.loads(extra.read_text()).get("runs", {}))
    runs = data["runs"]
    L = []
    L.append(Path(__file__).with_name("task_sim_head.md").read_text().rstrip())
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
