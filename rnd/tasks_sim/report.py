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


# W25a before / after. W23b: docs/rnd/task_sim_w23b.json (the as-designed run, and the configuration its Monte Carlo
# was run on); W25a: this run (planner rules + load-box modes as designed; study variants no hook foot / lift +0.10 m).
HUMAN = {"basket": 15, "fetch": 8, "floor": 5, "kitchen": 6, "shelf": 5, "vacuum": 20, "towel": 10, "tshirt": 15}
W23B = {"basket": ("basket/d20", "basket/d20_lift"), "fetch": ("fetch/as", "fetch/as"), "floor": ("floor/as", "floor/as"),
        "kitchen": ("kitchen/as", None), "shelf": ("shelf/as", "shelf/nohook"), "vacuum": ("vacuum/as", "vacuum/wide"),
        "towel": ("towel/as", None), "tshirt": ("tshirt/nohook", None)}
W25A = {"basket": ("basket/d20", "basket/d20_nohook", "basket/d20_lift"), "towel": ("towel/as", "towel/nohook", "towel/nohook_lift10"),
        "tshirt": ("tshirt/as", "tshirt/nohook", None)}


def cell(runs, k):
    """'✅ 41/50' / '✅ (no MC)' / '❌ kind' for a run key."""
    r = runs.get(k) if k else None
    if not r:
        return "—"
    n = r.get("nominal", {})
    if not n:
        return "error"
    if not n.get("ok"):
        return "❌ " + (n.get("fail") or ["?"])[0]
    mc = r.get("mc")
    return "✅ " + (f"MC {mc['ok']}/{mc['n']}" if mc else "(no MC)")


def summary(runs, before):
    L = ["## Summary: before (W23b) → after (W25a: $0 planner rules + supervisor load-box modes)", "",
         "Nominal run pass / fail (the first limiting factor when it fails) and, on a passing configuration, the 50-trial Monte "
         "Carlo (pose, object, mass, friction, base start, joint zeros, perception noise). W23b ran its Monte Carlo on one "
         "configuration per task (named); W25a runs it on every configuration that passes. Default motor set unless named.", "",
         "| Task | W23b as designed | W23b Monte Carlo (on) | **W25a as designed** | W25a without the D21 hook foot | W25a lift + mast +0.10 m | Cycle (s) / human (ESTIMATE) |",
         "|---|---|---|---|---|---|---|"]
    for t in TASK_ORDER:
        b0, bmc = W23B[t]
        mc = before.get(bmc, {}).get("mc") if bmc else None
        mc_s = f"{mc['ok']}/{mc['n']} ({before[bmc]['label'][:48]})" if mc else "—"
        a0, a1, a2 = W25A.get(t, (f"{t}/as", f"{t}/nohook", f"{t}/lift10"))
        cyc = "—"
        for k in (a0, a1, a2):
            n = runs.get(k, {}).get("nominal", {}) if k else {}
            if n.get("ok"):
                cyc = f"{n['cycle']:.0f} / {HUMAN[t]}"
                break
        L.append(f"| {TITLES[t]} | {cell(before, b0)} | {mc_s} | **{cell(runs, a0)}** | {cell(runs, a1)} | {cell(runs, a2)} | {cyc} |")
    return L


def tip_section():
    f = DOCS / "task_sim_tip.json"
    if not f.exists():
        return []
    d = json.loads(f.read_text())
    L = ["## Tip re-check of the load-box modes (rnd/tasks_sim/tipcheck.py, docs/rnd/tip.md method)", "",
         d["method"], "",
         "| Mode (box) | Loads | ZMP reserve worst (cases ≥ 30 mm) | Load toward a wheel (0°), braking 0.3 m/s² | E-stop: decel to 30 mm reserve vs the ramp | Snag at the locked cap (energy / force per foot) | SW-T6 transition → radius (≤ 3.5 m) | Gate |",
         "|---|---|---|---|---|---|---|---|"]
    for m in d["modes"]:
        wheel = [r for r in m["rows"] if r["az"] == 0 and r["a"] > 0]
        w_s = ", ".join(f"{r['load']:g} kg {r['reserve'] * 1000:.0f} mm" for r in wheel)
        est = ", ".join(f"{e['load']:g} kg {e['a30']:.2f} vs {e['ramp']:.2f}" for e in m["estop"])
        sn = ", ".join(f"{x['load']:g} kg{' hung' if 'hung' in x['conv'] else ''} {x['frac'] * 100:.0f} % / {x['F']:.0f} N at {x['v']:.2f} m/s" for x in m["snag"])
        tr = m["transition"]
        box = f"x ≤ {m['box'][1][0]:.2f}, z ≤ {m['box'][1][2]:.2f} m"
        L.append(f"| {m['name']} ({box}) | {', '.join(f'{x:g}' for x in m['loads'])} kg | {m['worst'] * 1000:.0f} mm ({m['n_ok']}/{m['n']}) | {w_s} | {est} | {sn} | "
                 f"{tr['t']:.2f} s → {tr['R']:.1f} m{' (basket: stop + set down, SW-T7)' if 'basket' in m['name'] else ''} | {'✅' if m['ok'] else '❌'} |")
    for m in d["modes"]:
        for r in m.get("info", []):
            L.append(f"\n*{m['name']}*: {r['what']}: reserve {r['reserve'] * 1000:.0f} mm.")
    return L + [""]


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
    bf = DOCS / "task_sim_w23b.json"
    before = json.loads(bf.read_text())["runs"] if bf.exists() else {}
    if not data.get("dexmap") and bf.exists():                 # dexmap.py is unchanged since W23b: its map is kept, not re-run
        data["dexmap"] = json.loads(bf.read_text()).get("dexmap")
    L = []
    L.append(Path(__file__).with_name("task_sim_head.md").read_text().rstrip())
    L += [""] + summary(runs, before)
    L.append(Path(__file__).with_name("task_sim_findings.md").read_text().rstrip())
    L += [""] + tip_section()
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
