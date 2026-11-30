# W42a progress: S0.2 CAD meshes in the robot description

Base commit: 132c414 (main with D20). Files: sw/export_description.py, sw/bench_env.py (`xml_path`), sw/test_description.py,
sw/description/*, .gitignore (sw/description/meshes/), docs/SOFTWARE_PLAN.md (S0.2 row).

## Done
- [x] `python -m sw.export_description` writes sw/description/meshes/ (gitignored, ≈ 14 MB, ≈ 6 min from CAD):
      visual/<link>_<colour>.stl (the parts rnd/parts/collision.HULLS assigns to each link, from collision.sources(), twin body
      frames, right arm, metres) and collision/<link>_<piece>.stl (rnd/out/collision_inline_d20 hulls, metres). `--reuse-meshes`
      skips the CAD rebuild; `--no-meshes` gives the old primitive export.
- [x] MJCF / URDF reference the meshes (relative paths); static link torso_pitch_module (HULLS "torso") on the bench.
- [x] Meshes are massless; masses / inertias = the bench_env primitives (rnd/params.py), asserted unchanged.
- [x] joints.json checked against can_map.yaml (D20 ratios 3.15 / 3.1, kinds, 14.5 N·m cap) and the bring-up stops ∓ 5°.
- [x] No start contact at zero / home pose (closest: pitch module ↔ ferrule 2.2 mm). Frame check: 95–100 % of each link's CAD
      visual vertices lie inside its hulls (sh 94.8 %: the whole pitch_hub vs its y ≥ −5 clip).
- [x] `BenchEnv(xml_path=sw/description/pip_bench_arm.xml)` loads, resets and steps; sw/test_description.py.
- [x] `python -m pytest -q sw`: 31 passed (9 min 43 s); the regenerated docs/sw soak / stop / sysid JSON+MD (timing, loadavg, worktree path only) reverted.

## Findings for others
- Bench gripper ≠ CAD rack gripper: the gripbase hull spans the bench grasp zone. The meshed MJCF excludes hand ↔ cube; the
  expert then passes 6/10 seeds (failures: gripper base hull ↔ forearm link hull at folded wrist poses) vs 5/5 primitive.
- rnd/params.py keeps elbow_motor_at = None for D20, so the 0.396 kg GIM8108-8 elbow motor is lumped on the forearm at the
  elbow axis; the CAD puts it in the upper housing ≈ 84 mm above the elbow axis (elbow_belt_c 0.08367).
- Visual meshes leave out internal parts no hull names (pulleys, bearings, yaw_motor, shafts): hidden inside cans / covers.
