"""Static + dynamic joint torque sizing for the 6-DOF arm (T05).

Worst gravity case for the pitch joints is the arm held horizontal. The
'spec' case is R2: 1 kg payload at 0.45 m horizontal reach from the shoulder.
Required torque is compared with each cartridge's rated (continuous) and peak
torque after its in-bone reduction (belt efficiency 0.95).
"""
from __future__ import annotations

import math

from .params import BASELINE, Design, act, G

BELT_EFF = 0.95
ALPHA = 6.0          # rad/s² joint acceleration for the dynamic check (ESTIMATE: brisk, human-like)


def point_masses(d: Design, reach: float | None = None):
    """(name, mass, x from shoulder pitch axis) for a straight horizontal arm.
    If reach is given, the grasp point sits `reach` out horizontally in the worst pose that reaches it: the upper arm
    horizontal (every mass as far out as it can be) and the forearm + hand angled down until the grasp is at `reach`.
    x is the horizontal moment arm. (Until 2026-11-27 the arm was *shortened* proportionally instead, which moved every
    motor inward with the hand and made the R2 spec-case margin look 2.2×; Fable review M7.)"""
    a = d.arm
    m = {j: act(n)["mass"] for j, (n, _) in a.joints.items()}
    lu, lf, lh = a.l_upper, a.l_fore, a.l_hand
    l2 = lf + lh
    c2 = 1.0 if reach is None else max(-1.0, min(1.0, (reach - lu) / l2))     # forearm cosine to the horizontal
    fx = lambda t: lu + t * c2                                                 # t along the forearm from the elbow
    # W32a: the upper-arm and forearm covers (params.ARM_COVERS, carried in bone_mass_upper / bone_mass_fore) stand at their
    # CAD centroids along the arm instead of at the bones' midpoints; the roll covers stay in the roll stage.
    from .params import ARM_COVERS
    cu = [(f"cover: {n}", mc, a.yaw_drop - z / 1000) for n, mc, (_, _, z) in ARM_COVERS["upper"]]
    cf = [(f"cover: {n}", mc, fx(-z / 1000)) for n, mc, (_, _, z) in ARM_COVERS["fore"]]
    pts = [("roll stage", a.roll_stage_mass, 0.03), ("shoulder_roll", m["shoulder_roll"], a.roll_offset_y * 0.5),
           ("yaw stage", a.yaw_stage_mass, a.yaw_drop * 0.8), ("upper_yaw", m["upper_yaw"], a.yaw_drop * 0.6),
           ("upper bone", a.bone_mass_upper - sum(p[1] for p in cu), 0.5 * lu), *cu,
           # W44a: a belt set's elbow motor at its CAD place in the upper-arm housing (params Arm.elbow_motor_at); the elbow
           # pulley hub + bearings are in bone_mass_upper (elbow_hub_mass 0, listed only if a set books extra there)
           *((("elbow", m["elbow"], lu),) if a.elbow_motor_at is None else
             (("elbow motor (upper-arm housing)", m["elbow"], a.elbow_motor_at),
              *((("elbow hub", a.elbow_hub_mass, lu),) if a.elbow_hub_mass else ()))),
           ("fore bone", a.bone_mass_fore - sum(p[1] for p in cf), fx(0.5 * lf)), *cf, ("wrist_pitch", m["wrist_pitch"], fx(lf)),
           ("wrist_roll", m["wrist_roll"], fx(lf + 0.04)),
           # D36 (W48a, params.with_hand): a fingered hand on the tool plane replaces the gripper, its servo and camera
           ("gripper", (0.0 if a.hand_mass > 0 else m["gripper"]) + a.gripper_mech_mass + a.wrist_cam_mass, fx(lf + 0.08)),
           *((("hand (D36)", a.hand_mass, fx(lf + a.hand_com)),) if a.hand_mass > 0 else ()),
           ("payload", a.payload, fx(l2))]
    return pts, {"shoulder_pitch": 0.0, "elbow": lu, "wrist_pitch": fx(lf)}


def joint_loads(d: Design, reach=None):
    pts, axes = point_masses(d, reach)
    out = {}
    for j, x0 in axes.items():
        outboard = [(n, m, x - x0) for n, m, x in pts if x > x0 + 1e-9]
        grav_self = sum(m * G * r for n, m, r in outboard if n != "payload")
        grav_pay = sum(m * G * r for n, m, r in outboard if n == "payload")
        inertia = sum(m * r * r for n, m, r in outboard)
        if j == "shoulder_pitch":                  # horizontal arm: the balancer gives its full K (sin 90° = 1)
            net = abs(grav_self + grav_pay - d.arm.spring_k_nm)
            out[j] = {"static": net, "dynamic": net + inertia * ALPHA}
            continue
        out[j] = {"static": grav_self + grav_pay, "dynamic": grav_self + grav_pay + inertia * ALPHA}
    # shoulder roll with the arm held out sideways = same gravity moment, no spring help
    sp = joint_loads_raw(pts)
    out["shoulder_roll"] = {"static": sp, "dynamic": sp + out["shoulder_pitch"]["dynamic"] - out["shoulder_pitch"]["static"]}
    return out


def joint_loads_raw(pts):
    return sum(m * G * x for n, m, x in pts)


def motor_peak(name: str) -> float:
    """Motor-side peak torque the drive can give: the listed peak / stall, capped by the drive limit sw/config/can_map.yaml
    sets for the model (W37b: GIM8108-8 14 N·m, flashed into the drive at bring-up)."""
    from sw.can_map import torque_cap
    p, cap = act(name)["peak"], torque_cap(name)
    return p if cap is None else min(p, cap)


def capacity(d: Design, joint: str):
    name, ratio = d.arm.joints[joint]
    a = act(name)
    eff = BELT_EFF if ratio != 1.0 else 1.0
    return name, ratio, a["rated"] * ratio * eff, motor_peak(name) * ratio * eff, a["speed"] / ratio


def report(d: Design = BASELINE) -> str:
    L = ["# Arm sizing (auto-generated by `python -m rnd.run_all`)", "",
         f"Arm {d.arm.l_upper:.2f} + {d.arm.l_fore:.2f} + {d.arm.l_hand:.2f} m, payload {d.arm.payload} kg, "
         f"shoulder balancer K = {d.arm.spring_k_nm:.1f} N·m (τ = K·sin pitch; whole-workspace check in [spring](spring.md)), dynamic check at {ALPHA} rad/s².", ""]
    for title, reach in (("Worst case: arm straight out horizontally, full reach", None),
                         ("Spec case R2: payload at 0.45 m horizontal reach", 0.45)):
        loads = joint_loads(d, reach)
        L += [f"## {title}", "", "| Joint | Cartridge × ratio | Need static / dynamic (N·m) | Rated / peak available | Margin rated (static) | Margin peak (dynamic) | Joint speed (rad/s) |",
              "|---|---|---|---|---|---|---|"]
        for j in ("shoulder_pitch", "shoulder_roll", "elbow", "wrist_pitch"):
            name, ratio, rated, peak, spd = capacity(d, j)
            st, dy = loads[j]["static"], loads[j]["dynamic"]
            mr, mp = rated / st, peak / dy
            flag = "✅" if mr >= 1.5 and mp >= 1.5 else ("⚠️" if mr >= 1.0 and mp >= 1.0 else "❌")
            L.append(f"| {j} | {name} × {ratio:g} | {st:.2f} / {dy:.2f} | {rated:.1f} / {peak:.1f} | {mr:.2f} | {mp:.2f} {flag} | {spd:.1f} |")
        L.append("")
    g_force = d.arm.payload * G / (2 * 0.5) * 2
    L += ["## Gripper", "", f"Holding {d.arm.payload} kg with friction 0.5 on two fingers, safety ×2 → **{g_force:.0f} N** grip.",
          f"STS3215 (0.98 N·m rated) on a 10 mm pinion gives ≈ {0.98/0.01:.0f} N → ✅.", "",
          "✅ ≥ 1.5× margin on both, ⚠️ ≥ 1.0×, ❌ < 1.0×. The worst case (full horizontal reach with 1 kg) is beyond the R2 spec; it shows how the arm degrades."]
    return "\n".join(L)
