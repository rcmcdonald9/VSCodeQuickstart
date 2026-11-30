"""Run the task simulations (W23b; W25a planner rules + load modes): python -m rnd.tasks_sim [--only basket,fetch] [--var as,nohook] [--trials N] [--jobs 3] [--no-dexmap]

Per task: the nominal run "as designed" (default motor set and the D20 set where it matters), the design / rule variants
that show what the cheapest fix buys, and a Monte Carlo (pose, object and actuator noise) on one configuration.
Writes docs/rnd/task_sim.json, filmstrips to rnd/out/tasks_sim/, and (with the report step) docs/rnd/task_sim.md.
"""
from __future__ import annotations

import json
import math
import sys
import time
import traceback
from pathlib import Path

import numpy as np

from . import robot as RB
from . import tasks as T
from .runner import PlanFail, Run

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "rnd" / "out" / "tasks_sim"
DOCS = ROOT / "docs" / "rnd"
NOISE = dict(base_xy=0.02, base_yaw_deg=2.0, calib_deg=0.2)

# (task, variant key, label, config, Monte Carlo trials: run only when the nominal run passes)
# W28b: every task runs with the drawn rack1 gripper (robot.GRIPPER, the default; cfg gripper="pivot" restores W25a's model),
# the W25a planner rules and the supervisor load-box modes. W25a's results: docs/rnd/task_sim_w25a.json (the "before").
MC = 50
_D20 = dict(motors="d20")
RUNS = [
    ("basket", "d20", "as designed (rack1 hook lip, basket mode z ≤ 0.85), D20 motors", dict(_D20), MC),
    ("basket", "default", "as designed (rack1 hook lip, basket mode z ≤ 0.85), default motors (GIM6010-8)", dict(motors="gim6010"), MC),
    ("basket", "a_setdown", "(a) set-down box x ≤ 0.50 with the base stopped + ramped capture check, D20",
     dict(_D20, attrs=dict(SETDOWN_MODE="basket_setdown", REACH_X=0.50, CAPTURE=True)), MC),
    ("basket", "b_floor", "(b) on the floor by the bed (fallback task definition) + (a), D20",
     dict(_D20, attrs=dict(FLOOR_BY_BED=True, CAPTURE=True, SETDOWN_MODE="basket_setdown", REACH_X=0.50, carry_z=0.65)), MC),
    ("basket", "c_elbows", "(c) elbows out: shoulder roll ≥ 4° (abducted) from the carry on + (a), D20",
     dict(_D20, attrs=dict(ELBOWS_OUT=4.0, SETDOWN_MODE="basket_setdown", REACH_X=0.50, CAPTURE=True)), MC),
    ("basket", "c_tilt_in", "(c) wrists pitched 10° (fingertips toward the basket centre, forearms out over the rim) + (a), D20",
     dict(_D20, attrs=dict(TILT_OUT=10.0, SETDOWN_MODE="basket_setdown", REACH_X=0.50, CAPTURE=True)), MC),
    ("basket", "c_tilt_out", "(c) wrists pitched 10° the other way (fingertips toward the end walls) + (a), D20",
     dict(_D20, attrs=dict(TILT_OUT=-10.0, SETDOWN_MODE="basket_setdown", REACH_X=0.50, CAPTURE=True)), MC),
    ("basket", "c_bar20", "(c) W25a's 20° tilt along the bar (wrist flexion saved) + (a), D20",
     dict(_D20, attrs=dict(tilt=20.0, SETDOWN_MODE="basket_setdown", REACH_X=0.50, CAPTURE=True)), MC),
    ("basket", "lift", "D20 + lift and mast +0.10 m (comparison only)", dict(_D20, lift_plus=0.10), MC),
    ("basket", "lift_a", "D20 + lift +0.10 m + (a) (comparison only)",
     dict(_D20, lift_plus=0.10, attrs=dict(SETDOWN_MODE="basket_setdown", REACH_X=0.50, CAPTURE=True)), MC),
    ("fetch", "as", "as designed (45° grasp, place 8 cm into the counter)", dict(), MC),
    ("fetch", "can66", "355 ml can Ø66 mm (45° grasp)", dict(attrs=dict(W_OBJ=0.066, H_OBJ=0.122, M_OBJ=0.37)), MC),
    ("floor", "as", "as designed (top-down, the remote between the 2 mm tips)", dict(), MC),
    ("kitchen", "as", "as designed (45° pinch of the rim, top-down into the rack)", dict(), MC),
    ("shelf", "as", "as designed (side grasp at 1.45 m)", dict(), MC),
    ("vacuum", "as", "as designed (W25b pole rule: across the jaw, side posture, push-only strokes; 5 lanes × 0.15 m)",
     dict(attrs=dict(LANES=5, SHIFT=0.15)), MC),
    ("vacuum", "push4", "push-only, W25a's 4 lanes × 0.20 m", dict(), 0),
    ("vacuum", "pushpull", "side posture, push + pull strokes, 4 lanes (W25a; breaks W25b's pull rule: comparison)", dict(attrs=dict(PUSH_ONLY=False)), MC),
    ("vacuum", "under", "'under' posture both hands, push + pull (the posture W25b allows pulls in)",
     dict(attrs=dict(POSTURE="under", PUSH_ONLY=False)), MC),
    ("towel", "as", "as designed", dict(), MC),
    ("tshirt", "as", "as designed", dict(), MC),
]


def run_one(task_key, cfg, seed=0, noisy=False, video=False):
    task = T.TASKS[task_key]
    saved = {k: getattr(task, k) for k in cfg.get("attrs", {})}
    hook0, grip0 = RB.HOOK_FITTED, RB.GRIPPER
    try:
        for k, v in cfg.get("attrs", {}).items():
            setattr(task, k, v)
        RB.HOOK_FITTED = cfg.get("hook", True)
        RB.set_gripper(cfg.get("gripper", "rack1"))
        # W46a: no motor set named = the robot as designed (params BASELINE, D20 since W35a). Until W45a the default here was
        # "gim6010", which since W35a ran GIM6010 masses and motors on the D20 collision hulls (twin.COLL follows BASELINE):
        # a hybrid; per Monte Carlo seed it gives the same outcomes as D20 (W46a check), but it is not the design
        d = RB.design(cfg.get("motors", RB.BASELINE.arm.arm_motors), cfg.get("lift_plus", 0.0))
        rng = np.random.default_rng(seed)
        sc = task.scene(rng, noisy)
        sc["noisy"] = noisy
        R = Run(d, sc["furn"], sc["objs"], base0=sc["base0"], q0=sc.get("q0"), video=video, cam=task.cam, allow_hand=task.allow_hand,
                rng=rng, noise=NOISE if noisy else None, extra_root=sc.get("root", ""), timestep=task.timestep)
        R.ws_zmax = cfg.get("ws_zmax")
        R.ws_xmax = cfg.get("ws_xmax")
        err = None
        try:
            task.script(R, sc)
        except PlanFail as e:
            err = e
        except Exception as e:                                  # a simulation blow-up is a failed trial, reported
            err = PlanFail("simulation", f"{type(e).__name__}: {e}")
        ok, why = task.check(R, sc)
        mt = R.metrics()
        viol = mt["ws_viol"]
        rule = None
        if viol:
            v = viol[0]
            rule = f"supervisor load box: hand at {v['p']} outside {np.round(v['box'][1], 2).tolist()} in '{v['seg']}'"
        fail = None
        if err is not None:
            fail = (err.kind, err.why)
        elif mt.get("track_fault"):                              # W25a: a run the supervisor would have stopped is a fail
            fail = ("supervisor fault", f"tracking error {mt['track_max_deg']:.0f}° > TRACK_FAULT {math.degrees(RB.Caps().S.TRACK_FAULT):.0f}° "
                                        f"({mt['track_at'][0]} in '{mt['track_at'][1]}': a latched stop)")
        elif rule:
            fail = ("supervisor workspace rule", rule)
        elif mt["fcontacts"]:
            fail = ("furniture contact", f"{mt['fcontacts'][0]}")
        elif mt.get("zmp_out"):                                  # W46a (lead decision): the ZMP left the support polygon
            at = mt.get("zmp_at") or ("?", float("nan"))
            fail = ("tipping (ZMP outside)", f"ZMP margin {mt['zmp_oct_mm']:.0f} / {mt['zmp_dia_mm']:.0f} mm (octagon / diamond) < 0 "
                                             f"in '{at[0]}' at {at[1]:.2f} s")
        elif not ok:
            fail = ("task outcome", why)
        res = dict(task=task_key, ok=fail is None, fail=fail, check=why, metrics=mt, events=R.events,
                   extra={k: sc[k] for k in ("coverage", "on_floor", "s_per_m2", "stroke_time", "fold_err_cm", "area_ratio", "recaptures") if k in sc})
        return res, R
    finally:
        for k, v in saved.items():
            setattr(task, k, v)
        RB.HOOK_FITTED = hook0
        RB.set_gripper(grip0)


def mc_trial(job):
    task_key, cfg, seed = job
    try:
        r, _ = run_one(task_key, cfg, seed=seed, noisy=True, video=False)
        jt = r["metrics"]["joints"]
        wrist = {j: dict(peak=round(max(jt.get(f"{j}_{s}", {}).get("peak", 0.0) for s in "rl"), 3),
                         p90=round(max(jt.get(f"{j}_{s}", {}).get("p90", 0.0) for s in "rl"), 3)) for j in ("wpitch", "wroll")}
        return dict(ok=r["ok"], fail=r["fail"][0] if r["fail"] else None, why=(r["fail"][1][:160] if r["fail"] else ""),
                    cycle=round(r["metrics"]["cycle"], 1), zmp=r["metrics"]["zmp_oct_mm"], zmp_dia=r["metrics"]["zmp_dia_mm"],
                    zmp_peak=r["metrics"].get("zmp_dia_peak_mm"), zmp_at=r["metrics"].get("zmp_at"), track=round(r["metrics"]["track_max_deg"], 1),
                    peak=max((v["peak_use"] for v in jt.values()), default=0), extra=r.get("extra", {}), wrist=wrist,
                    out_pws_s=round(r["metrics"].get("out_pws_s", 0.0), 1))
    except Exception as e:
        return dict(ok=False, fail="simulation", why=str(e)[:160])


JOBS = 1


def slim(res):
    """JSON-friendly summary of a run."""
    mt = res["metrics"]
    jt = mt["joints"]
    worst = max(jt.items(), key=lambda kv: kv[1]["peak_use"]) if jt else (None, {})
    over = {k: round(v["over_rated_s"], 1) for k, v in jt.items() if v["over_rated_s"] > 0.05}
    hot = max((v["winding_C"] for v in jt.values() if not math.isnan(v["winding_C"])), default=float("nan"))
    return dict(ok=res["ok"], fail=res["fail"], check=res["check"], cycle=round(mt["cycle"], 1),
                worst_joint=worst[0], worst_peak_use=round(worst[1].get("peak_use", 0), 2), worst_rated_use=round(worst[1].get("rated_use", 0), 2),
                over_rated_s=over, hottest_winding_C=round(hot, 1), lift_use=round(mt["lift_use"], 2), track_max_deg=round(mt["track_max_deg"], 1), track_at=mt.get("track_at"),
                out_pws_s=round(mt.get("out_pws_s", 0.0), 1), base_fast_s=round(mt.get("base_fast_s", 0.0), 1), carry_heavy_s=round(mt.get("carry_heavy_s", 0.0), 1),
                people_iv=dict(out_pws=mt.get("out_pws_iv", []), base_fast=mt.get("base_fast_iv", []), heavy=mt.get("heavy_iv", [])),
                zmp_dia_mm=round(mt["zmp_dia_mm"], 0) if not math.isnan(mt["zmp_dia_mm"]) else None,
                zmp_oct_mm=round(mt["zmp_oct_mm"], 0) if not math.isnan(mt["zmp_oct_mm"]) else None,
                zmp_at=mt.get("zmp_at"),
                zmp_dia_peak_mm=None if math.isnan(mt.get("zmp_dia_peak_mm", float("nan"))) else round(mt["zmp_dia_peak_mm"], 0),
                fcontacts=mt["fcontacts"][:3], ocontacts=mt["ocontacts"][:3], ws_walkin=len(mt["ws_walkin"]),
                segs=mt["segs"], joints={k: {a: round(b, 2) for a, b in v.items()} for k, v in jt.items()}, extra=res.get("extra", {}),
                events=res.get("events", [])[-6:])


def main(argv):
    only = None
    if "--only" in argv:
        only = set(argv[argv.index("--only") + 1].split(","))
    ntr = int(argv[argv.index("--trials") + 1]) if "--trials" in argv else None
    global JOBS
    JOBS = int(argv[argv.index("--jobs") + 1]) if "--jobs" in argv else 1
    only_var = set(argv[argv.index("--var") + 1].split(",")) if "--var" in argv else None
    OUT.mkdir(parents=True, exist_ok=True)
    jf = DOCS / (argv[argv.index("--json") + 1] if "--json" in argv else "task_sim.json")
    data = json.loads(jf.read_text()) if jf.exists() else {}
    data.setdefault("runs", {})
    if "--check-cad" in argv:                                        # the rack1 constants against the CAD (build123d; slow)
        data["r1_cad_check"] = RB.check_r1()
        print("rack1 constants vs CAD:", data["r1_cad_check"] or "consistent")
    for task_key, var, label, cfg, n_mc in ([] if "--dexmap-only" in argv else RUNS):
        if only and task_key not in only:
            continue
        if only_var and var not in only_var:
            continue
        key = f"{task_key}/{var}"
        t0 = time.time()
        try:
            res, R = run_one(task_key, cfg, seed=0, noisy=False, video=True)
        except Exception:
            traceback.print_exc()
            data["runs"][key] = dict(label=label, error=traceback.format_exc()[-800:])
            continue
        task = T.TASKS[task_key]
        png = OUT / f"{task_key}__{var}.png"
        R.filmstrip(png, f"{task.name} [{label}]: {'PASS' if res['ok'] else 'FAIL: ' + res['fail'][0]}", n=8)
        row = dict(label=label, cfg={k: v for k, v in cfg.items()}, nominal=slim(res), png=str(png.relative_to(ROOT)))
        print(f"{key:22s} {'PASS' if res['ok'] else 'FAIL'} {res['fail'] or ''} cycle {res['metrics']['cycle']:.1f} s  ({time.time() - t0:.0f} s wall)", flush=True)
        n = n_mc if ntr is None else min(n_mc, ntr)
        if not res["ok"]:
            n = 0                                                    # Monte Carlo only on a configuration that passes nominally
        if n:
            jobs = [(task_key, cfg, 1000 + k) for k in range(n)]
            if JOBS > 1:
                from multiprocessing import get_context
                with get_context("spawn").Pool(JOBS) as pool:
                    import importlib                         # by module name: spawned workers cannot load "__main__" under -m
                    trials = pool.map(importlib.import_module("rnd.tasks_sim.__main__").mc_trial, jobs)
            else:
                trials = [mc_trial(j) for j in jobs]
            for k, tr in enumerate(trials):
                print(f"   trial {k + 1}/{n}: {'ok' if tr['ok'] else tr['fail'] + ': ' + tr['why'][:90]}", flush=True)
            fails = {}
            for t in trials:
                if not t["ok"]:
                    fails[t["fail"]] = fails.get(t["fail"], 0) + 1
            cyc = [t["cycle"] for t in trials if t["ok"]]
            row["mc"] = dict(n=n, ok=sum(t["ok"] for t in trials), fails=fails, cycle_med=float(np.median(cyc)) if cyc else None,
                             cycle_p90=float(np.percentile(cyc, 90)) if cyc else None,
                             examples=[t for t in trials if not t["ok"]][:4],
                             trials=[dict(ok=t["ok"], fail=t["fail"], why=t["why"][:110], track=t.get("track"), cycle=t.get("cycle"), wrist=t.get("wrist"),
                                          zmp=None if t.get("zmp") is None or math.isnan(t["zmp"]) else round(t["zmp"]),
                                          zmp_dia=None if t.get("zmp_dia") is None or math.isnan(t["zmp_dia"]) else round(t["zmp_dia"]),
                                          zmp_peak=None if t.get("zmp_peak") is None or math.isnan(t["zmp_peak"]) else round(t["zmp_peak"]),
                                          zmp_at=t.get("zmp_at"),
                                          out_pws_s=t.get("out_pws_s")) for t in trials])
        data["runs"][key] = row
        jf.write_text(json.dumps(data, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o)))
    if "--dexmap-only" in argv or ("--no-dexmap" not in argv and not only):
        from . import dexmap
        dm = dexmap.run()
        dexmap.figure(dm, OUT / "dexterity_map.png")
        data["dexmap"] = [{k: v for k, v in r.items() if k != "grid"} for r in dm]
        jf.write_text(json.dumps(data, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o)))


if __name__ == "__main__":
    main(sys.argv[1:])
