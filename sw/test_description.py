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
