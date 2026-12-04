# W48a progress: D36 swappable-hand interface and budget

Base commit: 844733f (D36). Goal: tool-change interface + mass/inertia budget + cable room for a later fingered hand
(0.4–0.8 kg), behind a params switch whose default changes nothing.

Done:
- rnd/params.py: `PIP_HAND=none|h04|h06|h08` (default none), `HAND_TOOL`, `RACK_BELOW` (FROM CAD: 0.159 + 0.055 + 0.050 kg
  leave with the gripper), `with_hand(d, kg, grasp_below=None)`, Arm `hand_mass` / `hand_com`.
- rnd/arm_sizing.py, rnd/twin.py: book the hand at its COM when hand_mass > 0. Default verified bit-identical (twin XML md5
  and point_masses md5 unchanged).
- rnd/hand_interface.py: the study (gates at 0 / 0.4 / 0.6 / 0.8 kg, per-gate largest hand in 4 scenarios, payload left,
  cable room via harness / harness_cad helpers) → docs/rnd/hand_interface.md + .json. `--report` rewrites the md from the json.

Findings so far (quick run, no A10):
- Interface: the spindle's lower end face (z −100.4), 4 × M3 PCD 14, tool-side boss Ø20.4/Ø23 × 2.3 (clamps the lower 6804
  inner race; spigot), Ø8 bore. Already a clean plane: no CAD change.
- No hand of 0.4–0.8 kg passes at R2's 1.0 kg; binding: wrist pitch (workspace p95 margin + hold thermal, driven by the
  longer grasp lever), upper yaw workspace margin, R2c elbow (fails above ≈ 0.265 kg whatever the payload).
- Cable room: the hand-ready ribbon (22 AWG pair + TTL core + Qwiic + spare Qwiic stacked + USB) is 9.1 × 2.2 mm, fits;
  naive side-by-side 15.8 mm does not. Pre-existing: the roll cassette with W25b's USB (t 2.3) reaches 259° at the best S
  vs 288° needed; harness.py's wrist bundle is stale (still the CSI/1.2 mm set).

DONE (2026-12-04): full run in docs/rnd/hand_interface.md / .json. A10 16/16 at every mass (worst 41 mm at 0.8 kg); wrist
roll passes; R2 workspace (wrist pitch) + its thermal, R2c (elbow) and R2b raw fail at 0.4–0.8 kg. Largest hand on today's
motors ≈ 0.27 kg (R2c-bound, at payload 0.6); none at payload 1.0. `rnd.check --since 844733f`: hand_interface, basket,
test_params, run_all --quick all ✅ (run_all --quick's coarse-grid SCORECARD / twin.md rewrites were reverted, not real changes).
