# W42b progress: yaw-aft study (base 132c414)

Goal: build W41b's "yaw cartridge ≈ 16 mm aft" option behind a params switch (default off = main), measure it against the
current design (pinch full / people near, R2b, stow, R2 / R2c / R2d, belts, yaw block, mass / cost, clashes, spacing,
assembly_seq, harness_cad) and write docs/rnd/yaw_aft_study.md with a recommendation for the owner.

## Switch

`PIP_YAW_AFT=off|on` (rnd/params.py YAW_AFT / YAW_AFTS). on: stock 350-5M (70T), YAW_C 81.48 → 99.33 (+17.85 = YAW_DX;
exact 98.71 + the D26 target stretch 0.62). Follows it: roll.py YAW_C (plates, posts, cartridge, band), side walls' aft
end, NODE_SHELF, SND_WAY aft points, YAW_LEAD_RIB, roll_sweep_envelope; covers.py hood box front = can + 5.2 (hugs the can,
was squared to the rear plate), wedge skirt + pins shifted aft; harness_cad NODE_PLUGS + L-YAW / L-YEN / L-SND aft points;
belts.py STOCK_TEETH / D26_OFFSET / STAGES yaw centre. Off: every number bit-equal to main.

## Status

- [x] Switch + CAD plumbing
- [x] masses / hood volume on vs off: yaw block 192.0 → 209.8 mm long; printed block +18.6 g, band +3.2 g, belt +2.1 g
      (yaw_stage +23.9 g); hood 83.15 → 92.57 cm³ (+12.0 g: it hugs the can, so fewer swept cuts), skirt −1.5 g → +34 g/arm.
- [x] roll motor stack: roll.X_ARM_R was derived from the yaw cartridge's front; pinned to main's place under the switch.
- [x] belts: 350-5M exact 98.71, CAD 99.33, ring band 133–222 N ✅ (off 134–220), span f 237–318 Hz, TIM 8.75 → 8.98, sf same.
- [x] R2b stiffness on: 5.923 → 5.931 mm (yaw block 0.385 → 0.392) ✅ ≤ 6.
- [x] pinch roll on, --diag (scratch): box hood hugging the can: still 4 / 2 (people near) — its front-inboard box corner
      met the link 13.9 mm at 30°. Semicircular front: people near 0, but the can's ±50° flange ears (r 53.5) stood
      through it (2 exposed). Final (covers._round_front): round front above flange + 9 mm, rv 22.2 box skirt below over
      the ears (3.0 mm clear): **roll full range 3 (yaw_block, yaw_band, cover_yaw × ferrule 15.8 at −15° only), people
      near 0, 0 exposed** (main 4 / 2). The D31 skirt has nothing left to guard → off under the switch (−31 g).
- [x] full pinch on (all joints), final hood: 3 / 0 full range, **0 people near** (main 4 / 2); pitch / yaw rows unchanged.
- [x] on: R2 / R2c / R2d rows identical (R2 error w/o encoders 4.1 → 4.3); spacing 0 / 12 (main 0 / 13); swept, assembly_seq
      (roll + yaw swaps), integration identical; assembly_check no clashes, 98/98 prints fit; harness_cad 0/0/0 (L-YEN, L-SND
      +17.9 mm); test_params 36/36. Stow: stow.py's own search misses (559 mm, 5 mm wrist pair) but main's pose re-evaluated in
      the switch-on twin is 563 mm, gaps 25.0, approach via 25.0 ✅.
- [x] docs/rnd/yaw_aft_study.md written (recommendation: adopt, proposal 1 separately)
- [x] `python -m rnd.check --since 132c414`, switch off (50 min): 13/14 ✅; pinch ❌ 4 tier-1 / 0 exposed (people near 2) as
      on main. harness_cad first ❌ (4 static fails at the yaw can): rnd/out/web held meshes my switch-on run had exported, and
      ensure_web_meshes() dates the set by source mtimes only, not by PIP_* switches. Cleared rnd/out/web and re-ran the CAD
      checks for rnd/parts: 7/7 ✅, harness_cad 0/0/0 (json identical to main). A lead WIP snapshot (72b0494) had committed
      the stale docs; the corrected ones are committed after it.

## Log

- W42b (base 132c414): PIP_YAW_AFT switch (default off, main unchanged); on = 350-5M, YAW_C 99.33, round-front hood, no
  skirt: pinch 3 / 0 full range, 0 people near (main 4 / 2); R2b 5.931 ✅; stow (main's pose) 563 ✅; R2 / R2c / R2d same;
  net mass −0.1 g / arm, BOM $0. Recommendation in yaw_aft_study.md: adopt, proposal 1 (+5° hard limit) separately.
