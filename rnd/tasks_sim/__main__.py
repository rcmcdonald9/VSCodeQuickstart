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

# (task, variant key, label, config, Monte Carlo trials)
# (task, variant key, label, config, Monte Carlo trials: run only when the nominal run passes)
# W25a: every task runs with the planner rules (runner.py / tasks.py) and its supervisor load-box mode (sw/safety.py
# LOAD_MODES) as designed; the study switches are the D21 hook foot off (robot.HOOK_FITTED) and the lift / mast +0.10 m.
MC = 50
RUNS = [
    ("basket", "d20", "as designed (basket mode z ≤ 0.85), D20 motors", dict(motors="d20"), MC),
    ("basket", "default", "as designed (basket mode z ≤ 0.85), default motors (GIM6010-8)", dict(motors="gim6010"), MC),
    ("basket", "d20_lift", "D20 + lift and mast +0.10 m (study)", dict(motors="d20", lift_plus=0.10), MC),
    ("basket", "default_lift", "default motors + lift and mast +0.10 m (study)", dict(motors="gim6010", lift_plus=0.10), 0),
    ("fetch", "as", "as designed (45° grasp, place 8 cm into the counter)", dict(), MC),
    ("fetch", "nohook", "without the D21 hook foot (study)", dict(hook=False), MC),
    ("fetch", "lift10", "lift and mast +0.10 m (study)", dict(lift_plus=0.10), MC),
    ("fetch", "can66", "355 ml can Ø66 mm (side grasp)", dict(attrs=dict(W_OBJ=0.066, H_OBJ=0.122, M_OBJ=0.37)), 0),
    ("floor", "as", "as designed (the remote clamped on the D21 hook foot)", dict(), MC),
    ("floor", "nohook", "without the D21 hook foot (study)", dict(hook=False), MC),
    ("floor", "lift10", "lift and mast +0.10 m (study)", dict(lift_plus=0.10), MC),
    ("kitchen", "as", "as designed", dict(), MC),
    ("kitchen", "nohook", "without the D21 hook foot (study)", dict(hook=False), MC),
    ("kitchen", "lift10", "lift and mast +0.10 m (study)", dict(lift_plus=0.10), MC),
    ("shelf", "as", "as designed (D21 hook fitted)", dict(), MC),
    ("shelf", "nohook", "without the D21 hook foot (study)", dict(hook=False), MC),
    ("shelf", "lift10", "lift and mast +0.10 m (study)", dict(lift_plus=0.10), MC),
    ("vacuum", "as", "as designed (floor_tool mode: hands to x ≤ 0.65 m, head 0.95 m out)", dict(), MC),
    ("vacuum", "carry", "default carry box (x ≤ 0.45 m with > 1 kg declared, head 0.80 m out: W23b)", dict(attrs=dict(MODE="carry", head_x=0.80)), 0),
    ("vacuum", "d20", "floor_tool mode, D20 motors", dict(motors="d20"), 0),
    ("vacuum", "pushonly", "push-only strokes, head lifted for the return (W25c rule)", dict(attrs=dict(PUSH_ONLY=True)), MC),
    ("vacuum", "under", "'under' posture, both hands (W25c rule)", dict(attrs=dict(POSTURE="under")), MC),
    ("vacuum", "under_handle", "'under' posture on the handle only (from below)", dict(attrs=dict(POSTURE="under_up@vac_handle")), MC),
    ("vacuum", "nohook", "without the D21 hook foot (study)", dict(hook=False), MC),
    ("vacuum", "lift10", "lift and mast +0.10 m (study)", dict(lift_plus=0.10), MC),
    ("towel", "as", "as designed (D21 hook fitted)", dict(), MC),
    ("towel", "nohook", "without the D21 hook foot (study)", dict(hook=False), MC),
    ("towel", "nohook_lift10", "no hook foot + lift and mast +0.10 m (study)", dict(hook=False, lift_plus=0.10), MC),
    ("towel", "nohook_lift20", "no hook foot + lift and mast +0.20 m (study)", dict(hook=False, lift_plus=0.20), 0),
    ("tshirt", "as", "as designed (D21 hook fitted)", dict(), MC),
    ("tshirt", "nohook", "without the D21 hook foot (study)", dict(hook=False), MC),
    ("tshirt", "nohook_lift20", "no hook foot + lift and mast +0.20 m (study)", dict(hook=False, lift_plus=0.20), 0),
]


def run_one(task_key, cfg, seed=0, noisy=False, video=False):
    task = T.TASKS[task_key]
    saved = {k: getattr(task, k) for k in cfg.get("attrs", {})}
    hook0 = RB.HOOK_FITTED
    try:
        for k, v in cfg.get("attrs", {}).items():
            setattr(task, k, v)
        RB.HOOK_FITTED = cfg.get("hook", True)
        d = RB.design(cfg.get("motors", "gim6010"), cfg.get("lift_plus", 0.0))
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
        elif not ok:
            fail = ("task outcome", why)
        res = dict(task=task_key, ok=fail is None, fail=fail, check=why, metrics=mt, events=R.events,
                   extra={k: sc[k] for k in ("coverage", "on_floor", "s_per_m2", "stroke_time", "fold_err_cm", "area_ratio") if k in sc})
        return res, R
    finally:
        for k, v in saved.items():
            setattr(task, k, v)
        RB.HOOK_FITTED = hook0


def mc_trial(job):
    task_key, cfg, seed = job
    try:
        r, _ = run_one(task_key, cfg, seed=seed, noisy=True, video=False)
        return dict(ok=r["ok"], fail=r["fail"][0] if r["fail"] else None, why=(r["fail"][1][:160] if r["fail"] else ""),
                    cycle=round(r["metrics"]["cycle"], 1), zmp=r["metrics"]["zmp_oct_mm"], track=round(r["metrics"]["track_max_deg"], 1),
                    peak=max((v["peak_use"] for v in r["metrics"]["joints"].values()), default=0), extra=r.get("extra", {}))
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
                zmp_dia_mm=round(mt["zmp_dia_mm"], 0) if not math.isnan(mt["zmp_dia_mm"]) else None,
                zmp_oct_mm=round(mt["zmp_oct_mm"], 0) if not math.isnan(mt["zmp_oct_mm"]) else None,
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
                             trials=[dict(ok=t["ok"], fail=t["fail"], why=t["why"][:110], track=t.get("track"), cycle=t.get("cycle")) for t in trials])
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
