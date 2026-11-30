"""S0.2 robot description (sw/export_description.py): read-only checks of the committed export.  python -m pytest -q sw/test_description.py

The CAD meshes (sw/description/meshes/) are generated, not committed: the mesh tests skip until
`python -m sw.export_description` has been run in this checkout.
"""
from __future__ import annotations

import json
import xml.etree.ElementTree as ET

import pytest

from sw.export_description import HOME, MESHES, OUT, check_joints, check_mass_unchanged, start_contacts


def test_joints_match_can_map():
    """joints.json: D20 ratios, device kinds and the GIM8108-8 motor torque cap as in can_map.yaml; limits = bring-up stops ∓ 5°."""
    rows = json.loads((OUT / "joints.json").read_text())
    assert check_joints(rows) == []
    caps = {r["name"]: r.get("motor_torque_cap_nm") for r in rows}
    assert caps["pitch"] == caps["elbow"] == 14.5                     # D20: GIM8108-8 at shoulder pitch and elbow


needs_meshes = pytest.mark.skipif(not (MESHES / "manifest.json").exists(), reason="no meshes: python -m sw.export_description")


@needs_meshes
def test_meshed_description():
    """The meshed MJCF loads in BenchEnv with the primitive model's masses / inertias, the URDF's mesh files exist, and no
    collision mesh starts in contact at the zero or home pose."""
    import mujoco
    from sw.bench_env import BenchEnv, xml
    env = BenchEnv(render=False, xml_path=OUT / "pip_bench_arm.xml")
    assert check_mass_unchanged(mujoco.MjModel.from_xml_string(xml()), env.m) == []
    assert sum(env.m.geom_group == 3) >= 15 and sum(env.m.geom_group == 2) >= 6
    for q in ({}, HOME):
        assert start_contacts(env.m, q) == []
    env.reset(0)
    for _ in range(5):
        env.step([0, 0, 0, 0, 0, 0, 0])
    r = ET.fromstring((OUT / "pip_bench_arm.urdf").read_text())
    files = [e.get("filename") for e in r.iter("mesh")]
    assert files and all((OUT / f).exists() for f in files)


def test_gripper_matches_cad():
    """W43a: the bench gripper (sw/bench_env.GRIP) is the CAD rack1 jaw: geometry, stroke and TCP from
    rnd/parts/gripper_rack.py, the moving mass from rnd/tasks_sim (FROM CAD); the grasp site sits on the fixed pad face."""
    pytest.importorskip("build123d")
    import mujoco
    import numpy as np
    from rnd.params import BASELINE
    from rnd.parts import gripper_rack as gr
    from rnd.tasks_sim.robot import R1_F_HOLD, R1_MOV
    from sw.bench_env import GRIP, BenchEnv
    g = gr.r1_geom()
    for k in ("F", "zb", "zp", "z_rod", "c_top", "c_bot", "c_len", "x0", "x1", "z_pitch", "garage"):
        assert abs(GRIP[k] - g[k]) < 0.05, k
    for k in ("y_plate", "c_y", "z_sh", "y_sh", "y_pin", "rod_y"):
        assert max(abs(a - b) for a, b in zip(GRIP[k], g[k])) < 0.05, k
    F, H = gr.FINGER, gr.HOOK
    assert (GRIP["t"], GRIP["w"], GRIP["tip"], GRIP["chamfer"]) == (F["t"], F["w"], F["tip"], F["chamfer"])
    assert (GRIP["hook_proud"], GRIP["hook_h"], GRIP["hook_above"]) == (H["proud"], H["h"], H["above_tip"])
    assert (GRIP["stroke"], GRIP["z_tip"], GRIP["grasp_above_tip"], GRIP["rail_x1"]) == (gr.STROKE, gr.Z_TIP, gr.GRASP_ABOVE_TIP, g["rod_x1"])
    assert (GRIP["cam_c"], GRIP["cam_target"], GRIP["cam_size"]) == (gr.CAMS["rack1"]["c"], gr.CAMS["rack1"]["target"], gr.CAM["size"])
    assert (GRIP["mov_mass"], GRIP["mov_com"], GRIP["f_hold"]) == (R1_MOV["mass"], R1_MOV["com"], R1_F_HOLD)
    env = BenchEnv(render=False)
    m = env.m
    assert np.allclose(m.site_pos[env.site], [GRIP["F"] / 1000, 0, -(BASELINE.arm.l_hand - 0.04)])     # fixed pad face, pad centre
    j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "jaw")
    assert np.allclose(m.jnt_range[j], [0, GRIP["stroke"] / 1000])
    env.reset(0)
    for a6 in (0.0, 1.0):                                             # 0 = 110 mm open, 1 = closed (no object)
        for _ in range(20):
            o, *_ = env.step([0, 0, 0, 0, 0, 0, a6])
        assert abs(o["gripper"] - a6) < 0.02, (a6, o["gripper"])


def _expert_fails(xml_path, seeds):
    from sw.bench_env import BenchEnv, rollout_expert
    env = BenchEnv(render=False, xml_path=xml_path)
    return [s for s in seeds if not rollout_expert(env, s)[0]]


def test_expert_primitive():
    """SW6 on the primitive model: the scripted expert places the cube on ≥ 95 % of 20 seeds."""
    fails = _expert_fails(None, range(20))
    assert len(fails) <= 1, fails


@needs_meshes
def test_expert_meshed():
    """SW6 on the meshed model (W43a): the CAD jaw hulls grasp the cube (no hand × cube exclusion); ≥ 95 % of 20 seeds."""
    import mujoco
    from sw.bench_env import BenchEnv
    env = BenchEnv(render=False, xml_path=OUT / "pip_bench_arm.xml")
    m = env.m
    assert all(int(s) & 0xFFFF != env.cube and int(s) >> 16 != env.cube for s in m.exclude_signature[:m.nexclude])
    o = env.reset(0)                                                  # grasp and lift: the cube rides between the two jaw hulls
    phase, hold = 0, 0
    while phase < 4 and env.t < 200:
        a, ok = env.expert_action(o, phase)
        if phase == 2:
            hold += 1
            ok = hold > env.GRIP_HOLD
        phase += bool(ok)
        o, *_ = env.step(a)
    touch = set()
    for c in env.d.contact[:env.d.ncon]:
        if env.cube in (m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]):
            touch |= {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) for g in (c.geom1, c.geom2)}
    assert {"c_hand_jawfixed", "c_jaw_moving_finger"} <= touch and o["cube_pos"][2] > 0.80, (touch, o["cube_pos"])
    fails = _expert_fails(OUT / "pip_bench_arm.xml", range(20))
    assert len(fails) <= 1, fails
