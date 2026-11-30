"""docs/rnd/task_sim.md from docs/rnd/task_sim.json (python -m rnd.tasks_sim.report). The tables are generated; the
analysis text (root causes, implications) is written from those results and lives in ANALYSIS below."""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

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


HUMAN = {"basket": 15, "fetch": 8, "floor": 5, "kitchen": 6, "shelf": 5, "vacuum": 20, "towel": 10, "tshirt": 15}
# W28b before / after: W25a = docs/rnd/task_sim_w25a.json (the pivot jaw with the D21 hook foot), W28b = this run (rack1).
W25A = {"basket": "basket/d20", "fetch": "fetch/as", "floor": "floor/as", "kitchen": "kitchen/as", "shelf": "shelf/as",
        "vacuum": "vacuum/as", "towel": "towel/as", "tshirt": "tshirt/as"}
W28B = dict(W25A)
EXTRA_ROWS = [("Fetch: 355 ml can Ø66 mm", "fetch/can66", "fetch/can66"),
              ("Kitchen (W25a: without the hook foot, study)", "kitchen/nohook", "kitchen/as"),
              ("Laundry basket, fallback: on the floor by the bed (b) + set-down box (a)", None, "basket/b_floor"),
              ("Basket, lift + mast +0.10 m (comparison)", "basket/d20_lift", "basket/lift"),
              ("Stick vacuum, push + pull side posture (W25a's design; breaks W25b's pull rule)", "vacuum/as", "vacuum/pushpull")]


def cell(runs, k):
    """'✅ MC 41/50' / '✅ (no MC)' / '❌ kind' for a run key."""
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


def cyc(runs, k):
    n = (runs.get(k) or {}).get("nominal", {}) if k else {}
    return f"{n['cycle']:.0f}" if n.get("ok") else "—"


def summary(runs, before):
    L = ["## Summary: W25a (pivot jaw, D21 hook foot) → W28b (the drawn rack1 parallel jaw)", "",
         "Nominal run pass / fail (the first limiting factor when it fails) and, on a passing configuration, the 50-trial Monte "
         "Carlo (pose, object, mass, friction, base start, joint zeros, perception noise). Same planner rules, supervisor and "
         "pass criteria in both columns (W28b adds the planner rules listed below); D20 motors for the basket, default motors "
         "elsewhere.", "",
         "| Task | W25a as designed | **W28b as designed (rack1)** | Cycle W25a → W28b (s) / human (ESTIMATE) |", "|---|---|---|---|"]
    for t in TASK_ORDER:
        L.append(f"| {TITLES[t]} | {cell(before, W25A[t])} | **{cell(runs, W28B[t])}** | {cyc(before, W25A[t])} → {cyc(runs, W28B[t])} / {HUMAN[t]} |")
    for lab, kb, ka in EXTRA_ROWS:
        L.append(f"| {lab} | {cell(before, kb)} | {cell(runs, ka)} | {cyc(before, kb)} → {cyc(runs, ka)} |")
    return L


def _zmp(n):
    z, zd = (n or {}).get("zmp_oct_mm"), (n or {}).get("zmp_dia_mm")
    return "—" if z is None else f"{z:.0f} / {zd:.0f}"


def _worst_mc(r):
    tr = [t for t in (r or {}).get("mc", {}).get("trials", []) if t.get("zmp_dia") is not None]
    zs = [t["zmp_dia"] for t in tr if t["ok"]]
    za = [t["zmp_dia"] for t in tr]
    return "—" if not za else f"{min(zs) if zs else '—'} ({min(za)})"


def rerun_section(runs, w29b, w45a):
    """W46a: every configuration in W29b's full Monte Carlo, W45a's (the tree before W46a: no ZMP fail rule, the basket
    set-down gap, the D20-hull regressions) and this run. Worst MC = the lowest trial's diamond margin."""
    L = ["## W46a re-run: W29b → W45a → W46a (ZMP fail rule, basket set-down rule, D20-hull planner rules)", "",
         "Every configuration, with the full 50-trial Monte Carlo on each one that passes nominally. W29b = docs/rnd/task_sim_w29b.json "
         "(the last run before W30a–W43); W45a = docs/rnd/task_sim_w45a.json (W44a's tree: docs/rnd/task_sim_w44a.json); "
         "W46a = this run, under the stricter ZMP rule (W47a re-ran vacuum/as and vacuum/pushpull with the pull ease-off rule: "
         "their W46a cells are the W47a results). ZMP = the nominal run's minimum margin to the locked-caster octagon / "
         "the wheels-only diamond (mm), with where it falls; worst MC = the lowest diamond margin over the passing Monte "
         "Carlo trials, in brackets over all trials (failed trials include simulation faults).", "",
         "| Configuration | W29b | W45a | **W46a** | ZMP W45a | **ZMP W46a** (at) | Worst MC dia W45a | **Worst MC dia W46a**, passing (all) (mm) |",
         "|---|---|---|---|---|---|---|---|"]
    tot = {k: [0, 0, 0, 0] for k in ("w29b", "w45a", "w46a")}
    for key, r in runs.items():
        n = r.get("nominal") or {}
        at = n.get("zmp_at")
        at_s = f" ('{at[0]}', {at[1]:.1f} s)" if at else ""
        L.append(f"| {key} | {cell(w29b, key)} | {cell(w45a, key)} | **{cell(runs, key)}** | {_zmp((w45a.get(key) or {}).get('nominal'))} | "
                 f"**{_zmp(n)}**{at_s} | {_worst_mc(w45a.get(key))} | **{_worst_mc(r)}** |")
        for tag, src in (("w29b", w29b), ("w45a", w45a), ("w46a", runs)):
            rr = src.get(key) or {}
            if rr.get("nominal"):
                tot[tag][0] += 1
                tot[tag][1] += bool(rr["nominal"].get("ok"))
                if rr.get("mc"):
                    tot[tag][2] += rr["mc"]["ok"]
                    tot[tag][3] += rr["mc"]["n"]
    L += ["", "Totals: " + "; ".join(f"{t.upper()} nominal {a}/{b}, Monte Carlo {c}/{d}" for t, (b, a, c, d) in tot.items()) + "."]
    return L


def basket_section(runs):
    keys = [k for k in runs if k.startswith("basket/")]
    if not keys:
        return []
    L = ["## Laundry basket: the $0 options before any lift change (W28b)", "",
         "| Configuration | Nominal | First limit | Monte Carlo (50) | Cycle (s) | Wrist pitch peak / p90 (N·m) |", "|---|---|---|---|---|---|"]
    for k in keys:
        r = runs[k]
        n = r.get("nominal", {})
        mc = r.get("mc")
        mc_s = "—"
        if mc:
            mc_s = f"{mc['ok']}/{mc['n']}" + (" (" + ", ".join(f"{a} {b}" for a, b in mc["fails"].items()) + ")" if mc.get("fails") else "")
        j = n.get("joints", {})
        wp = max((j.get(f"wpitch_{s}", {}).get("peak", 0) for s in "rl"), default=0)
        w9 = max((j.get(f"wpitch_{s}", {}).get("p90", 0) for s in "rl"), default=0)
        L.append(f"| {r.get('label', k)} | {'✅' if n.get('ok') else '❌'} | {fmt_fail(n.get('fail'))} | {mc_s} | "
                 f"{n.get('cycle', 0):.0f} | {wp:.2f} / {w9:.2f} |")
    return L + [""]


WRIST = [("basket", "basket/b_floor"), ("fetch", "fetch/as"), ("fetch Ø66", "fetch/can66"), ("floor", "floor/as"), ("kitchen", "kitchen/as"),
         ("shelf", "shelf/as"), ("vacuum (push-only, W25b rule)", "vacuum/as"), ("vacuum push + pull (side)", "vacuum/pushpull"),
         ("vacuum 'under'", "vacuum/under"), ("towel", "towel/as"), ("T-shirt", "tshirt/as")]


def wrist_section(runs):
    L = ["## Wrist torque with the rack1 hand (+51 g, l_hand 0.156 m)", "",
         "Wrist pitch (DM-J4310, 3 N·m rated) and wrist roll (STS3215, 0.98 N·m rated): the joint torque over the whole run, the "
         "worse hand; nominal run peak / 90th percentile, and over the passing Monte Carlo trials the worst peak and the median "
         "p90 (a failed trial ends in a fault or a collision with the joint saturated, so it is left out). The roll is the "
         "servo's own position-loop torque.", "",
         "| Task (run) | Pitch peak / p90 nominal | Pitch: MC (passing) worst peak / median p90 | Roll peak / p90 nominal | Roll: MC (passing) worst peak / median p90 | Passing trials with roll > 0.98 | … with pitch > 3 (peak, transient) |",
         "|---|---|---|---|---|---|---|"]
    for lab, k in WRIST:
        r = runs.get(k)
        if not r or not r.get("nominal"):
            continue
        j = r["nominal"].get("joints", {})
        f = lambda jn, q: max((j.get(f"{jn}_{s}", {}).get(q, 0) for s in "rl"), default=0)   # noqa: E731
        mc = r.get("mc") or {}
        tr = [t for t in mc.get("trials", []) if t.get("wrist") and t.get("ok")]   # passing trials (a failed one ends saturated)
        if tr:
            pk = lambda jn: max(t["wrist"][jn]["peak"] for t in tr)                         # noqa: E731
            p9 = lambda jn: float(np.median([t["wrist"][jn]["p90"] for t in tr]))         # noqa: E731
            mcp = f"{pk('wpitch'):.2f} / {p9('wpitch'):.2f}"
            mcr = f"{pk('wroll'):.2f} / {p9('wroll'):.2f}"
            over = f"{sum(t['wrist']['wroll']['peak'] > 0.98 for t in tr)}/{len(tr)}"
            overp = f"{sum(t['wrist']['wpitch']['peak'] > 3.0 for t in tr)}/{len(tr)}"
        else:
            mcp = mcr = over = overp = "—"
        L.append(f"| {lab} | {f('wpitch', 'peak'):.2f} / {f('wpitch', 'p90'):.2f} | {mcp} | {f('wroll', 'peak'):.2f} / {f('wroll', 'p90'):.2f} | {mcr} | {over} | {overp} |")
    return L + [""]


def people_section():
    f = DOCS / "task_sim_people_cost.json"
    if not f.exists():
        return []
    d = json.loads(f.read_text())
    sc = d["scenarios"]
    L = ["## People in the room: task time lost to the 3.5 m pauses (rules unchanged: the owner's call)", "", d["method"], "",
         "Household scenarios (ESTIMATE): " + "; ".join(f"**{s['name']}**: {s['approaches_per_h']} approaches within 3.5 m per hour, "
                                                        f"{s['dwell_s']:.0f} s dwell, someone within 9.5 m {s['frac_within_9m5']:.0%} of the time" for s in sc) + ".", "",
         "| Task (as designed) | Cycle (s) | Hands outside PERSON_WS (s) | Base > 0.1 m/s (s) | Heavy carry (s) | " + " | ".join(s["name"].split(":")[0] for s in sc) + " |",
         "|---|---|---|---|---|" + "---|" * len(sc)]
    for r in d["tasks"]:
        L.append(f"| {r['task']}{'' if r['ok'] else ' (run fails part-way: its timeline so far)'} | {r['cycle']:.0f} | {r['out_pws_s']:.0f} | {r['base_fast_s']:.0f} | {r['heavy_move_s']:.0f} | "
                 + " | ".join(f"+{x['mean']:.0f} s ({x['frac']:.0%}), p90 +{x['p90']:.0f} s" for x in r["scen"]) + " |")
    return L + [""]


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
        wheel = [r for r in m["rows"] if r["az"] == 0 and r["a"] > 0] or [r for r in m["rows"] if r["az"] == 0]
        w_s = ", ".join(f"{r['load']:g} kg {r['reserve'] * 1000:.0f} mm" for r in wheel)
        est = ", ".join(f"{e['load']:g} kg {e['a30']:.2f} vs {e['ramp']:.2f}" for e in m["estop"])
        sn = ", ".join(f"{x['load']:g} kg{' hung' if 'hung' in x['conv'] else ''} {x['frac'] * 100:.0f} % / {x['F']:.0f} N at {x['v']:.2f} m/s" for x in m["snag"]) or "— (base stopped)"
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
    for extra in sorted(DOCS.glob("task_sim_batch_*.json")):    # batches run in parallel (rigid, basket + vacuum, cloth): merged into one
        e = json.loads(extra.read_text())
        data["runs"].update(e.get("runs", {}))
        if e.get("dexmap"):
            data["dexmap"] = e["dexmap"]
        extra.unlink()
    (DOCS / "task_sim.json").write_text(json.dumps(data, indent=1))
    runs = data["runs"]
    bf = DOCS / "task_sim_w25a.json"
    before = json.loads(bf.read_text())["runs"] if bf.exists() else {}
    if not data.get("dexmap") and bf.exists():                 # dexmap.py is unchanged since W23b (l_hand unchanged): kept, not re-run
        data["dexmap"] = json.loads(bf.read_text()).get("dexmap")
    L = []
    L.append(Path(__file__).with_name("task_sim_head.md").read_text().rstrip())
    w29b = json.loads((DOCS / "task_sim_w29b.json").read_text())["runs"] if (DOCS / "task_sim_w29b.json").exists() else {}
    w45a = json.loads((DOCS / "task_sim_w45a.json").read_text())["runs"] if (DOCS / "task_sim_w45a.json").exists() else {}
    if w29b or w45a:
        L += [""] + rerun_section(runs, w29b, w45a) + [""]
    L += [""] + summary(runs, before)
    L.append(Path(__file__).with_name("task_sim_findings.md").read_text().rstrip())
    L += [""] + basket_section(runs) + wrist_section(runs) + people_section()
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
