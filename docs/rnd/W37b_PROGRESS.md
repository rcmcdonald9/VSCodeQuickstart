# W37b: D20 motor torque cap, CAN map, stow approach (progress)

Software / controls track on the D20 default (W35a merged at 31c5567). Files: sw/*, rnd/belts.py + rnd/arm_sizing.py (cap
plumbing), rnd/stow.py, rnd/thermal.py, rnd/hand_speed.py, docs. No CAD parts, no params masses.

## Done
- **Stow approach (dad8c0d).** No stow motion exists in sw (no planner yet); the door-mode path is specified in rnd/stow.py /
  stow.md, so that is what changed. The straight line twin.TUCK → stow swings the right hand's jaws through the base shell
  (−13 mm at t ≈ 0.7); the best of all 720 joint-group orders reaches only 0.2 mm. `plan_via()`: one via pose = the
  joint-space midpoint with the lift +50 mm and the shoulder rolls +30° / +10° (right / left; inside the people-near bounds).
  Path park → via → stow: gated gap 25.0 mm (= the stow pose's own fore_wrist × hand_gripbase pair; no path can raise it),
  every other pair ≥ 36 mm (the hand × base shell pair −13 → ≥ 36), ≥ 159 mm off the floor ✅. `python -m rnd.stow --path`
  re-plans only the approach on the published stow. The R5 scorecard row now also needs the approach to clear.
- **Motor torque cap, 14 N·m motor side at the four GIM8108-8 (pitch + elbow, both arms).** Single source:
  sw/config/can_map.yaml `torque_caps_nm: {GIM8108-8: 14.0}` (driver config), read by `sw.can_map.torque_cap()`.
  - Where it applies: **in the drive's firmware limit** and in the supervisor. sw/export_description.py caps joints.json
    rated/peak at cap × ratio (pitch peak 69.3 → 44.1 N·m, elbow 68.2 → 43.4; rated 23.6 / 23.3 unchanged, under the cap);
    sw/bringup.py step_limits writes that joint limit / ratio into the drive's torque-limit register, saves it to flash and
    reads it back (bringup.yaml `limit: rated` by default = 7.5 N·m motor side; `peak` for strength tests = 14 N·m); the
    supervisor's allow_peak bound is the same joints.json number. `python -m sw.can_map` now fails if joints.json exceeds a
    cap (stale description) or a device kind does not match params (verified with a 10 N·m cap and a wrong kind).
    The GIM register map is still TODO (sw/drivers/gim.py TORQUE_LIMIT_REG): the firmware half lands when bring-up's
    limits step runs on the motor (written, read back, kept over a power cycle, holds at stall on the luggage scale).
  - Analyses read it: rnd/arm_sizing.motor_peak() (capacity(): basket, joints), rnd/belts.py stage() peak pull, the flange-ear
    table (flange_rows_capped(): cartridge_m rows re-evaluated at the limit; both T terms are linear), and every former
    "18 N·m flash limit" row (motor bearing, stub envelope, shaft joints) → D20_LIMIT = 14. Kept at 22 N·m: the stub
    first-cycle "fault: stall" row (a drive fault case) and the belt preload sizing (D26 tension spec unchanged).
  - Verified: ear 'now' D20 rows M_app 13.6 N·m (re-computed directly from direct_brg_load at 14: equal) → tipping at 30 %
    preload pitch 2.75× / elbow 2.78× (was 1.8×, rule 2×) ✅, friction 15.1 / 14 = 1.08× (was 0.69×) ✅, bolt load 839 N;
    belt peak vs ultimate 2.8× → 4.43× (pitch 20:63 and elbow 20:62, 880 N) ✅; joint peak pitch 41.9 / elbow 41.2 N·m
    (× 0.95 belt). Basket (equal shares): floor pick pitch 22.6–23.1 N·m → 1.82–1.85× (rule 1.5×) ✅; carry at 0.35 m
    15.7 N·m → 2.67×; R2c 14.5 N·m → 2.9×. **Knock-on:** the gated carry / bed rows at x 0.45 m need pitch 20.9 N·m → 2.005×
    against the 2× carry rule: R2d still passes, at 1.00 of the rule (pitch 3.15× uncapped). A 15 N·m cap would give 2.15× there,
    friction 1.007×, tipping ≈ 2.6×, belt 4.1×: the lead's call if the 0.5 % carry margin is too thin.
- **sw/config/can_map.yaml:** pitch kind gim8108, ratio 3.0 → 3.15; elbow kind gim8108, 2.2 → 3.1. The gim8108 kind uses the
  SteadyWin GIM table (protocol family ASSUMED same, as the roll's GIM8108-36 already does) in bringup / loop_jitter;
  virtual_arm MOTOR_PEAK gim8108 22 N·m (the unclamped drive). Description regenerated (the joints.json / URDF / MJCF were
  still the GIM6010 set); sw.can_map ✅ (bus load 46 % / 46 %).
- **sw/power.py:** ACTUATORS had no GIM8108-8, so every Supervisor on the D20 description raised KeyError (test_s1 / test_s2
  could not start once joints.json was current): added (7.5 / 7.0 N·m/A, R 0.25 ESTIMATE, as rnd/electrical MOTOR_CU).
- **sw/test_s1 test_power scenario 2:** the "burst was really used" premise asserted ≥ 69 A; the capped arm at its torque
  bounds peaks at 67.3 A at 24 V, so the premise is now ≥ 2 × the 28 A budget (scenario 1 still drives the 70 A cap itself
  at the sagged bus). A test premise, not a gate: the 70 A / 28 A limits and their asserts are unchanged.
- **Labels (W35a list):** rnd/thermal.designs() and rnd/hand_speed.study() "B0" = the GIM6010 set explicitly (was BASELINE,
  which is D20 since W35a, so B0 and B1 were the same arm), as W35a did for inline_study.
  hand_speed.json was already generated with B0 = GIM6010 (B0 ≠ B1 in it), so it needs no re-run; thermal re-run
  (ba593aa): section 1 task day 77 °C ✅ (BASELINE, unchanged), section 3 B0 rows now the GIM6010 set (its known pitch / elbow
  hug ❌ rows are back in the table, as before W35a); d29_stock_cap still FAIL (was FAIL).
- **Not fixed (not a label/test error):** inline_study.variants() asserts params ARM_MOTOR_SETS['inline'] bone_mass_upper
  0.701 vs MASS_LINES 0.718 (I2a 0.711 / 0.725, I2b 0.691 / 0.713): the inline sets' params masses were not updated with
  the W32a gim6010 deltas (+11 g 44T, +8 g STIFF_T); the fix is a params mass edit (params owner).

## Checks (merged tree, this worktree)
- `python -m rnd.check --since 31c5567` (once): ✅ sw.test_s1 (83 s), ✅ sw.test_s2 (473 s); no rnd check maps to belts /
  arm_sizing / stow / thermal / hand_speed, so those ran directly (belts report, stow --path, thermal) and in run_all.
- `python -m sw.can_map` ✅ (B1 46 %, B2 46 %).
- `python -m rnd.run_all --quick` (exit 0; SCORECARD.md left to the lead, not committed). Rows this track moves:
  - R2 belts sustained / peak vs ultimate: 1.6× / 4.4× ✅ (D20 uncapped 2.8× ❌).
  - belts.md flange ears, D20 pitch / elbow 'now': tipping 30 % 2.7× / 2.8×, friction 1.08×, ✅ both (were ❌).
  - R5 door stow: 563 mm, tip ≥ 95 mm, approach via 25 mm ✅ (the row now needs the approach; linear −13 mm).
  - R2d basket: d20 pass, worst 1.00 of the rule ✅ (the x 0.45 carry pitch row, 2.005× vs 2×: thin, see above).
  - arm_sizing peak margins (dynamic) pitch 3.50 → 2.23×, elbow 6.89 → 4.38× ✅; whole-workspace peak 2.76× ✅.
  - Rows red on this tree and not this track (W35a knock-ons, listed there): R1 92 %, R15 2 hard, R2b 6.5 mm, module
    clashes 4, R17 pinch 5 / 2, R4 threshold 1.4×.

## Open
1. Bench: bring-up `limits` on a GIM8108-8 once the SteadyWin register map is known (gim.py TORQUE_LIMIT_REG / UNIT TODO):
   the 14 N·m cap only holds in firmware once it is written, read back and survives a power cycle.
2. Lead: 14 vs 15 N·m (R2d carry at x 0.45 m: 1.00 vs 1.07 of the rule; friction 1.08 vs 1.007×).
3. Params owner: the inline sets' masses (inline_study assert).
4. Software: no planner exists yet; the door mode should take its waypoints from stow.json approach_via (park → via → stow).
