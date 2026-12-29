"""D37: tipping, laundry basket, collisions, heat, stalls / bumps, and flex for the arm with our forearm and an ORCA hand.
python -m rnd.orca_loads.  Same methods and pass marks as the gripper arm (rnd/tip.py, basket.py, thermal.py, stiffness.py), on
rnd/orca_twin.py. Writes docs/rnd/orca_loads.json. Hand mass: the maker's 1.30 kg (the heavier of the two figures)."""
from __future__ import annotations

import json
import math
from multiprocessing import get_context
from pathlib import Path

import numpy as np

from . import forearm_orca as fj
from . import orca_twin as ot
from .params import BASELINE, G

ROOT = Path(__file__).resolve().parent.parent
PROCS = 4
KG = 1.30 / 1.1253
HANDED = 4.54                                              # kg per arm, 20 lb basket in two hands


def tipping():
    """rnd/tip.py's 16 cases (A10 v2 hardware and speed rules) with this arm, and bags on both hooks."""
    from . import tip
    ot.SCALE = KG
    out = {}
    d = fj.design(1.0, KG)
    rules = tip.sw_rules()
    with ot.orca():
        from . import twin
        real, twin.Reacher = twin.Reacher, ot.Reach
        try:
            P, B = tip.poses(d, rules.box), tip.Body(d)
        finally:
            twin.Reacher = real
        cas = tip.casters(d, "D18b")
        rows = tip.run_cases(d, B, P, cas, tip.requested, rules)
        out["cases"] = dict(worst=min(r["reserve"] for r in rows), ok=sum(r["reserve"] >= tip.NEED for r in rows), n=len(rows),
                            rows=[{k: r[k] for k in ("load", "az", "brake", "push", "pose", "reserve")} for r in rows])
        # bags: forearms level straight ahead, upper arms hanging, lift mid; one or both hooks
        q = np.array([B.lift_mid, 0, math.radians(8), 0, math.radians(-90), 0, 0])
        M0, c0, _ = B.com(q, 0.0)
        hk = [B.d.site_xpos[B.m.site(f"hook_{s}").id].copy() for s in "rl"]
        for name, (r, l) in {"two bags, 4.5 kg each": (4.54, 4.54), "two bags, 6.5 kg each": (6.5, 6.5), "one bag, 6.5 kg": (6.5, 0.0)}.items():
            c = (M0 * c0 + r * hk[0] + l * hk[1]) / (M0 + r + l)
            for bk in (0.0, rules_a(rules, tip)):
                res, at = tip.reserve(d, cas, c[:2], c[2], c[2] * bk / G)
                out.setdefault("bags", []).append(dict(case=name, brake=bk, com=float(np.linalg.norm(c[:2])), reserve=float(res), at=float(at)))
    return out


def rules_a(rules, tip):
    return float(tip.requested(rules, 2.5, False)[1])


def basket():
    """20 lb basket, fingers hooked through the end slots (hands pointing down), rnd/basket.py's rules and poses."""
    from . import basket as bk
    ot.SCALE = KG
    d = fj.design(HANDED, KG)
    R = ot.Reach(d)
    R.tau = math.degrees(math.atan2(*ot.PINCH))              # the hand hangs with the load straight under the wrist axis
    sols = [(n, x, z, r, R.solve(np.array([x, -bk.HALF_SPAN, z]), [0, 0, -1.0], seeds=10)) for n, z, xs, r in bk.POSES for x in xs]
    rows, cap = bk._evaluate(d, R, sols, HANDED, HANDED)
    keep = ("pose", "x", "z", "worst", "tip_wheel", "per", "t")
    out = [{k: r[k] for k in keep} for r in rows]
    # the wrist servo, not the placeholder in the load model, carries wpitch
    servo = fj.SERVOS["HLS3950M (same case)"]
    k = fj.KGCM * fj.WRIST_RATIO * fj.EFF
    for r in out:
        if r["t"]:
            r["wrist_rated"] = servo[0] * k / max(r["t"]["wpitch"], 1e-6)
            r["arm_worst"] = min(v for j, v in r["per"].items() if j != "wpitch")
    return out


def collisions():
    """Share of random joint poses (either arm, inside the joint limits) that hit the body or the other arm: gripper arm and this arm."""
    import mujoco
    from . import twin
    out = {}
    for name in ("gripper", "orca"):
        d = BASELINE if name == "gripper" else fj.design(1.0)
        if name == "orca":
            with ot.orca():
                m = mujoco.MjModel.from_xml_string(twin.build_xml(d))
        else:
            m = mujoco.MjModel.from_xml_string(twin.build_xml(d))
        dat, rng = mujoco.MjData(m), np.random.default_rng(1)
        arm = lambda b: m.body(b).name.rsplit("_", 1)
        cnt = dict(any=0, body=0, own=0, arms=0)
        pairs = {}
        N = 6000
        for _ in range(N):
            dat.qpos[:] = rng.uniform(m.jnt_range[:, 0], m.jnt_range[:, 1])
            for s in "rl":                                                    # shoulders where work happens: not behind the back
                dat.qpos[m.joint(f"pitch_{s}").qposadr[0]] = math.radians(rng.uniform(-120, 30))
            mujoco.mj_kinematics(m, dat); mujoco.mj_collision(m, dat)
            seen = set()
            for c in dat.contact[:dat.ncon]:
                if c.dist < -0.002:
                    a, b = arm(m.geom_bodyid[c.geom1]), arm(m.geom_bodyid[c.geom2])
                    k = "body" if min(len(a), len(b)) < 2 else ("own" if a[1] == b[1] else "arms")
                    seen.add(k)
                    if k == "own":
                        pairs["-".join(sorted((a[0], b[0])))] = pairs.get("-".join(sorted((a[0], b[0]))), 0) + 1
            for k in seen:
                cnt[k] += 1
            cnt["any"] += bool(seen)
        out[name] = dict({k: v / N for k, v in cnt.items()}, own_pairs=dict(sorted(pairs.items(), key=lambda t: -t[1])[:4]))
    return out


def heat():
    """Arm joints: rnd/thermal.py's network at the worst 1 kg hold and the bag hold. Roll motor: hand offset torque, in the closed
    can. ORCA forearm: heat balance of its box with the servos holding a grip."""
    from . import spring, thermal, twin
    from .arm_sizing import capacity
    from .payload_study import torques
    d = fj.design(1.0, KG)
    spring.JR["elbow"] = twin.JR["elbow"] = (-fj.FOLD, 0)
    wm = spring.workspace_margins(d)
    out = dict(limit=thermal.T_LIMIT, joints=[])
    for j in ("shoulder_pitch", "shoulder_roll", "upper_yaw", "elbow"):
        mount, cap = thermal.mount_of(d, j)
        rated = capacity(d, j)[2]
        cases = [("worst 1 kg pose, held", wm[j]["max"])]
        if j in ("shoulder_pitch", "elbow"):
            for kg in (4.54, 6.5):
                cases.append((f"{kg} kg bag on the hook, held", torques(d, 0.0, math.pi / 2, kg, 0.112)[j]))
        for c, tq in cases:
            b = thermal.band(d.arm.joints[j][0], (tq / rated) ** 2, mount, cap)
            out["joints"].append(dict(joint=j, case=c, torque=float(tq), rated=float(rated), nom=b["nom"], hot=b["hot"], t_nom=b["t_nom"], t_lo=b["t_lo"]))
    # roll motor: 1 kg 50 mm + the hand's own offset (≈ 10 mm), forearm level, rolled 90°
    t_roll = G * (1.0 * ot.PINCH[0] + 1.30 * 0.010)
    for c, tq in (("1 kg in the fingers, held", t_roll), ("bag of 2.5 kg hanging from the fingers", G * (2.5 * ot.PINCH[0] + 0.013))):
        b = thermal.band("DM-J4310-2EC_V1.1", (tq / 3.0) ** 2, "sleeve", False)
        out["joints"].append(dict(joint="roll motor", case=c, torque=tq, rated=3.0, nom=b["nom"], hot=b["hot"], t_nom=b["t_nom"], t_lo=b["t_lo"]))
    # ORCA's forearm box. Per servo: P = 12 V × quiescent + I²R; Kt 12.5 kg·cm/A, stall 35 kg·cm at 2.8 A → 4.3 Ω (Feetech HL-3930
    # listings; they disagree on R and rated current). Wrist at 1 kg: 7.2 kg·cm.
    KT, RM, IQ = 12.5, 12 / 2.8, 0.06                                             # IQ holding, ESTIMATE
    area = 2 * (0.105 * 0.122 + 0.094 * 0.122) + 0.105 * 0.094                     # m², sides + top
    load = {"idle, powered": (0.0, 0), "light grip, 6 motors at 25 % of rated": (0.25 * 8.7, 6), "firm grip, 10 motors at 60 % of rated": (0.6 * 8.7, 10),
            "maximum grip, 12 motors at rated": (8.7, 12)}
    wrist_kgcm = 1.05 / (fj.KGCM * fj.WRIST_RATIO * fj.EFF)
    box = []
    for n, (tq, k) in load.items():
        w = 17 * 12 * IQ + k * (tq / KT) ** 2 * RM + (0 if k == 0 else (wrist_kgcm / KT) ** 2 * RM)
        one = 12 * IQ + (tq / KT) ** 2 * RM
        r = dict(case=n, watts=w, per_motor=one)
        for f, (flow, h) in {"fans": (2 * 0.0012, 25.0), "fans half blocked": (2 * 0.0006, 15.0), "no fans": (0.0002, 6.0)}.items():
            ua = 1.2 * 1005 * flow + area / (1 / 8 + 0.002 / 0.2 + 1 / max(h, 6.0))          # air exchange + 2 mm wall
            air = 30.0 + w / ua
            case_ = air + one / (h * 0.0052)                                      # servo case, half its 104 cm² skin free
            r[f] = dict(air=air, motor=case_)
        box.append(r)
    out["orca_box"] = box
    return out


def fea_case(name):
    """Forearm part under a fault or for stiffness: (stress, seat motion). Hand blocked: elbow at peak torque; roll stall; side bump."""
    from . import fea
    from .parts import forearm_orca as fo
    m = fea.mesh_part(fo.forearm(), 5.0)
    fixed = lambda x: (np.hypot(x[0], x[2]) < 20.6) & (x[1] > 79)
    zc, L = -(fo.Z_CAN + fo.CAN_END) / 2, 0.036
    lo = lambda ax, sg: (lambda x: (np.hypot(x[0], x[1]) < 29) & (x[2] < zc) & (x[2] > -fo.CAN_END + 0.2) & (sg * x[ax] > 10))
    up = lambda ax, sg: (lambda x: (np.hypot(x[0], x[1]) < 29) & (x[2] > zc) & (x[2] < -fo.Z_MOT - 0.2) & (sg * x[ax] > 10))
    couple = lambda F, arm, ax: [(lo(ax, -1), tuple(-(F * arm / L + F) if i == ax else 0 for i in range(3))), (up(ax, 1), tuple(F * arm / L if i == ax else 0 for i in range(3)))]
    tip_ = fj.GRASP                                                              # can → contact at the fingers, m (from ORCA's base)
    if name == "hand blocked, elbow at peak torque":
        loads = couple(42.7 / (fj.BASE + fj.GRASP), tip_, 0)
    elif name == "side bump, 60 N at the fingers":
        loads = couple(60.0, tip_, 1)
    else:                                                                       # 1 kg level, static
        F = G * (1.0 + 1.30 * 0.103 / tip_)
        loads = couple(F, tip_, 0)
    r = fea.solve2(m, fixed, loads, order=2)
    w = float(np.mean([np.linalg.norm(g["w"]) for g in r["regions"]]))
    t = float(np.mean([np.linalg.norm(g["t"]) for g in r["regions"]]))
    return dict(vm99=float(r["vm99"]), vmax=float(r["vmax"]), rot=w, trans=t)


def stalls():
    """ORCA's wrist belt and servo when the hand is blocked, and the arm forces at the fingertips."""
    k = fj.KGCM * fj.WRIST_RATIO * fj.EFF
    out = {}
    for n, (r, s) in fj.SERVOS.items():
        out[n] = dict(stall_Nm=s * k, belt_N=s * k / fj.PR42, finger_N=s * k / (fj.GRASP - fj.WRIST))
    need = fj.wrist(1.0, KG)["need"]
    out["need_Nm"], out["cap_frac"] = need, 1.3 * need / (fj.SERVOS["HLS3950M (same case)"][1] * k)
    out["elbow_peak_finger_N"] = 42.7 / (fj.BASE + fj.GRASP)
    return out


def flex(fore):
    """Droop at the fingers, 1 kg straight out: stiffness.json's chain rescaled to this arm + forearm FEA + ORCA's wrist belt."""
    st = json.loads((ROOT / "docs/rnd/stiffness.json").read_text())
    from .arm_sizing import point_masses
    a0, a1 = BASELINE.arm, fj.design(1.0, KG).arm
    mom = lambda d, x0: sum(m * max(x - x0, 0) for _, m, x in point_masses(d)[0])
    L0, L1 = a0.l_upper + a0.l_fore + a0.l_hand, a0.l_upper + fj.BASE + fj.GRASP
    d1 = fj.design(1.0, KG)
    kp = mom(d1, 0) / mom(BASELINE, 0) * L1 / L0
    ke = mom(d1, a0.l_upper) / mom(BASELINE, a0.l_upper) * (fj.BASE + fj.GRASP) / (a0.l_fore + a0.l_hand)
    rows = {r["part"]: r["hand"] * (ke if "elbow" in r["part"] else kp) for r in st["rows"]}
    rows["carbon tubes (scaled whole; the forearm no longer has one)"] = st["tube"] * kp
    rows["bearings"] = sum(b[2] for b in st["bearings"]) * L1 / L0
    rows["our forearm"] = fore["rot"] * (fj.GRASP + 0.02) * 1000 + fore["trans"]
    rows["roll motor bearing"] = 0.0005 * fj.GRASP * 1000                          # 0.5 mrad under ≈ 4 N·m (ESTIMATE: no published figure)
    need = fj.wrist(1.0, KG)["need"]
    # wrist belt: 6 mm GT2 glass-cord, ≈ 0.10 % stretch per 10 N (ESTIMATE), 71 mm tight side
    belt = need / fj.PR42 / 10 * 0.0010 * 71
    rows["ORCA wrist belt stretch"] = belt / (fj.PR42 * 1000) * (fj.GRASP - fj.WRIST) * 1000
    rows["ORCA plastic (tower, palm; ESTIMATE)"] = 1.0
    tot = sum(rows.values())
    return dict(rows=rows, total=tot, gripper_total=st["total_mm"], after=tot * 0.2, gripper_after=st["after_mm"], moment_ratio=dict(shoulder=kp * L0 / L1))


FEA = ("hand blocked, elbow at peak torque", "side bump, 60 N at the fingers", "1 kg level")


def _job(a):
    return a, (fea_case(a[1]) if a[0] == "fea" else globals()[a[0]]())


def main():
    jobs = [("tipping",), ("basket",), ("collisions",), ("heat",)] + [("fea", f) for f in FEA]
    out = {"fea": {}}
    with get_context("spawn").Pool(PROCS) as P:
        for a, r in P.imap_unordered(_job, jobs):
            if a[0] == "fea":
                out["fea"][a[1]] = r
            else:
                out[a[0]] = r
    out["stalls"], out["flex"] = stalls(), flex(out["fea"]["1 kg level"])
    (ROOT / "docs/rnd/orca_loads.json").write_text(json.dumps(out, indent=1, default=float))
    rd = lambda o: {k: rd(v) for k, v in o.items()} if isinstance(o, dict) else [rd(v) for v in o] if isinstance(o, list) else round(o, 3) if isinstance(o, float) else o
    t = rd(json.loads(json.dumps(out, default=float)))
    print("TIP", t["tipping"]["cases"]["worst"], t["tipping"]["cases"]["ok"], [r for r in t["tipping"]["cases"]["rows"] if r["reserve"] < 0.03]); print(*t["tipping"]["bags"], sep="\n")
    print("BASKET"); [print({k: v for k, v in r.items() if k not in ("t", "z")}) for r in t["basket"]]
    print("COLL", t["collisions"]); print("HEAT"); print(*t["heat"]["joints"], sep="\n"); print(*t["heat"]["orca_box"], sep="\n")
    print("FEA", t["fea"]); print("STALL", t["stalls"]); print("FLEX", t["flex"])


if __name__ == "__main__":
    main()
