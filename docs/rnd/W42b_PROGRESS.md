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
- [ ] masses / hood volume on vs off
- [ ] pinch (roll, yaw, pitch) on, --diag
- [ ] R2b stiffness, stow, belts, R2 / R2c / R2d, spacing, assembly_seq, assembly_check, harness_cad, swept on
- [ ] yaw_aft_study.md, rnd.check --since 132c414 (switch off)

## Log
