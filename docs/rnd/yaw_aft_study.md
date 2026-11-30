# Yaw cartridge aft: study for the R17 roll rows (W42b, owner decision)

**Question (W41b, pinch_diag.md).** Main has 4 tier-1 pinch rows, all on the shoulder roll against the detach stack: the male
ferrule, the V-band and the roll link's Ø90 boss. That stack is round the pitch axis, so its gaps change with roll. With people
near, 2 rows stay (the yaw hood × link / ferrule, 7.6 … 14.0 mm). The yaw can itself is only 22–25 mm from the stack in
5…100°, so no hood round it can pass, and there is no $0 cover fix. W41b proposed moving the yaw cartridge ≈ 16 mm aft.

**What was built.** The option is behind `PIP_YAW_AFT=on` (rnd/params.py `YAW_AFT`). The default is `off`, and every
number with the switch off is unchanged from main (rnd.check below).

- **Cartridge.** It moves aft on the next stock belt, 315-5M → **350-5M**. The centre goes 81.48 → **99.33 mm (+17.85)**:
  the exact centre 98.71 plus the D26 target stretch, 0.62 mm (rnd/belts.py; the stretch scales with belt length).
- **Parts that move with it.** The yaw block, bottom plate and band, the node shelf, the yaw / node leads (harness_cad) and
  the collision hulls (its own set). The roll motor stack stays where main has it: `roll.X_ARM_R` used to follow the
  cartridge's front, so it is now pinned.
- **Hood reshape.** The hood's front no longer squares off to the rear plate. Its front half is **round in plan,
  concentric with the can**, 3 mm + a 2.2 mm wall off the can (covers._round_front). Below the flange plane + 9 mm it keeps
  a box with r 22.2 corners round the can's ±50° flange ears (3.0 mm clear). A full semicircle cut through the ears and
  left 2 exposed-can patches.
- **D31 skirt.** With the switch on, the TPU skirt has nothing left to guard with people near, so it is off
  (`PIP_WEDGE_GUARD` defaults to none under the switch).

## Gate table (switch off = main, on = this option; same checks, same rules)

| Gate | Off (main) | On (yaw aft + round hood) | |
|---|---|---|---|
| R17 pinch, full range (tier-1 / exposed) | 4 / 0 ❌ | **3 / 0** ❌ (all at roll −15° only) | better |
| … yaw_block × ferrule (V-band) | 2.4 … 12.2 | 2.4 … 12.3 | same |
| … yaw_band × ferrule (V-band) | 3.2 … 28.6 | 3.1 … 28.5 | same |
| … cover_yaw × ferrule | 11.6 … 34.7 (skirt-guarded) | 15.8 … 25.8: only at −15°, the ear-box corner against the V-band | better |
| … cover_yaw × roll_link | 4.1 … 21.0 | gone (15.3 constant: shear, not counted) | closed |
| **R17 pinch, people near (roll 5…100°)** | **2** ❌ (7.6 … 14.0, 12.0 … 32.0) | **0** ✅ (rigid, no skirt) | **closed** |
| R17 with W41b proposal 1 (hard roll limit +5°) | 2 left (the hood rows) | **0: the whole gate passes** | |
| R2b hand deflection, 1 kg out (≤ 6 mm) | 5.923 mm (yaw block 0.385) | 5.931 mm (yaw block 0.392) ✅ | −0.008 margin |
| R5 door stow (≤ 570 mm, gaps ≥ 25) | 563 mm, gap 25.0, approach via 25.0 ✅ | main's pose: 563 mm, gap 25.0, approach via 25.0 ✅ (wedge yaw-cart × torso 15.3 → 23.8 mm) ¹ | same |
| R2 joint margin, spec load / workspace rated / peak | 2.56× / 1.64× / 2.76× | same | same |
| R2 hand position error at 0.6 m (with / without joint encoders) | 0.9 (4.1) mm | 0.9 (4.3) mm | +0.2 without |
| R2c 20 lb hug / R2d basket | 1.52× / pass | 1.52× / pass (pick 51.4× → 51.3× roll) | same |
| Yaw belt | 315-5M, 81.48 mm, ring band 134–220 N, f 291–390 Hz, TIM 8.7 | **350-5M**, 99.33 mm, 133–222 N ✅, f 237–318 Hz, TIM 9.0; 1.7× / 5.6× same | stock length |
| Yaw block length (+ band) | 192.0 mm (x −129.5 … 62.5), band to −162 | **209.8 mm** (to −147.3), band to −179.8 | +17.8 |
| Prints (P2S 256 mm) | 99/99 fit; block 92 × 130 × 192 | 98/98 fit; block 130 × 207 × 207 (on a diagonal), bottom plate 200 | fits |
| Module clashes (assembly_check, lift 0.40 / 0.75 / 1.05) | none | none | same |
| Spacing R15 (hard / under target) | 0 / 13 | 0 / 12 (roll_arm_rear × yaw_can 0.98 gone) | same |
| Swept (roll / yaw min, pairs under target) | 0.3 / 1.0, 0 | 0.3 / 1.0, 0 | same |
| assembly_seq (incl. roll and yaw swaps) / integration | 7/7, report identical / 17/17 | identical / identical | same |
| harness_cad (static / bend / sweep) | 0 / 0 / 0 | 0 / 0 / 0; L-YEN, L-SND +17.9 mm per arm | same |
| test_params | 36/36 | 36/36 | same |

¹ The stow search (rnd/stow.py, 7 fixed seeds) did not find a pose with the switch on: its best landed at 559 mm with a 5 mm
wrist × gripper-base pair. Main's published stow pose, evaluated in the switch-on twin (same hull rules), keeps W 563 mm,
every gate gap ≥ 25.0 mm, the approach via 25.0 mm and the same tip reserves. So the stow exists, but stow.py needs that pose
as a seed if the switch is adopted. stow.py was not changed here.

## Mass and cost (per arm, FROM CAD; the robot is 2×)

| Item | Δ |
|---|---|
| Yaw block + plates + posts (printed, 60 % fill, roll.masses) | +18.6 g |
| Yaw band (+2.5 cm³) | +3.2 g |
| 350-5M vs 315-5M belt (60 g/m) | +2.1 g |
| Yaw hood 83.15 → 88.73 cm³ (round front; fewer swept cuts, because it keeps out of the stack) | +7.1 g |
| D31 TPU skirt removed | −31.0 g |
| **Net per arm** (yaw_stage +23.9 g, roll_stage −24.0 g) | **−0.1 g** (+31 g if a skirt were kept) |
| Yaw cartridge COM 17.85 mm further aft (≈ 0.49 kg) | ≤ 0.09 N·m about the pitch axis (hand estimate; the twin lumps the yaw stage at the yaw origin), < 0.5 % of the 22 N·m pitch rating |
| **BOM** | **$0**: the belts are the same price class ($9 line, ESTIMATE; 350-5M is a stock HTD 5M length, availability ESTIMATE until ordered). PETG +≈ 30 g / arm inside the bundles; TPU −31 g / arm. No purchases. |

## Knock-on costs

- **Gate.** The full-range gate still fails at −15°. The yaw block and band against the V-band (2.4 / 3.1 mm) are unchanged,
  as W41b predicted: no stage geometry clears them. The hood's lower ear-box corner is at 15.8 mm. Only a hard roll lower
  limit at +5° (proposal 1, D25 cost R16 71 → 49 %) closes these.
- **Margins.** R2b drops from 0.077 to 0.069 mm. The R2 positioning error without joint encoders goes from 4.1 to 4.3 mm,
  because the longer yaw belt is less stiff.
- **Bigger parts.** The yaw block grows 18 mm and now prints only on a diagonal of the P2S bed. The arm's roll body is
  18 mm longer aft (the stow pose still holds).
- **Follow-ups if adopted.**
  - New belt line: 350-5M; the m1_kit text and belts.md say 81.48 / 315.
  - Seed stow.py with the published pose.
  - Commit the switch-on collision hull set.
  - Regenerate the docs.
  - The build guide's hood / skirt steps: no skirt, and L-YEN now passes a foot notch in the hood's +Y lower corner.
- **D31 pin holes.** The D31 skirt's pin holes and design notes become dead under the switch.

## Recommendation

The yaw-aft option (`PIP_YAW_AFT=on`) closes both people-near hood rows rigidly (2 → 0) at no BOM cost and no net mass.
It also removes the D31 TPU skirt and its open "skirt + force limit" premise. Together with proposal 1 (a hard roll lower
limit at +5°), it is the only configuration found that passes the whole R17 gate (0 tier-1, 0 exposed). Its costs are
small and measured above: R2b margin −0.008 mm, a stock 350-5M belt, an 18 mm longer yaw block, and stow.py needs re-seeding.

**Recommended to the owner: adopt yaw-aft (flip the default), and decide proposal 1 separately.** Without proposal 1, the
gate is 3 rows at −15° only; the D25 people-near soft limit keeps the roll ≥ +5° whenever a person is near. If the owner keeps
today's geometry, nothing changes: the switch stays off.

## Reproduce

```
PIP_YAW_AFT=on python -m rnd.pinch --diag --out <dir>            # 21 min; the gate and the people-near scan
PIP_YAW_AFT=on python -m rnd.stiffness                           # then git checkout docs/rnd/stiffness.*
PIP_YAW_AFT=on python -m rnd.<swept|spacing|assembly_seq|integration|parts.harness_cad|stow|basket|payload_study|assembly_check>
```
The switch-on runs write into docs/rnd, so restore the docs afterwards. Also delete rnd/out/web after any run with the switch
on: harness_cad / fastener_audit read cached meshes there, and their staleness test looks at source mtimes, not at PIP_*
switches, so a later switch-off run would read the switch-on geometry. That happened once here (4 false static fails). The numbers above come from those runs, kept in the
W42b scratch directory.
