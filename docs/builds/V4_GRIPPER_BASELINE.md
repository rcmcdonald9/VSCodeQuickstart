# Baseline: Pip v4 with the rack gripper (recorded 2026-12-27)

The complete design before the dexterous-hand revision (D37).

- **Commit:** `3408c4422b3072d581e26760120feee9ae5584ed`. Everything (CAD, analyses, BOM, build guide) is reproducible from it: `git switch --detach 3408c44`.
- **Configuration (defaults):** `PIP_GRIPPER=rack1`, `PIP_HAND=none`, `PIP_ARM_MOTORS=d20`, inline shoulder roll. The gripper stays available behind these switches during the revision.
- **Numbers at that commit** ([scorecard](../rnd/SCORECARD.md)): arm 5.7 kg each; payload 1.0 kg at 1.64× the wrist motor's rating; itemised BOM $7,001.
- **It was never built, and it is not a finished design.** Open at this commit: R17 pinch hard gate (4 joint-nip fails), R1 reach 92 % (≥ 95), R2c 20 lb hug 1.34× (≥ 1.5), hand sag 2.0 mm (row marked failing), 15 mm threshold torque 1.4× (≥ 1.5), FEA row marked failing at 1.5×, BOM over the $5,500 limit.
