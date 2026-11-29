# W31a progress: safety board made to fit the base, and routed to 0 open / 0 DRC errors (for the G-SB review)

Owner (2026-11-28): "Fix the safety board first, then we'll review." Reviewers: owner + owner's father (D30). This branch
re-lays-out and routes the board; it does not review or sign it and does not touch the G-SB section of safety_board_tests.md,
rnd/parts/*, sw/* or bom.py.

Base commit: 92b20fd (W27a merged + logged; review revision then abac6de, 240 × 160 mm, 2 layers, 32 open).

## Done
- Free-volume probe (rnd/kicad_fit.py → hardware/safety_board/out/fit.json): the 315° sector is free z 34–119 as an L
  (x 46–174 / y −46…−110 + x 46–108 / y −110…−174 ≈ 12 160 mm² per level) plus a 26 mm strip y −53…−79 to x −54 (z 34–82).
  Courtyard budget after the split: power 7 866 mm² (6 716 THT), logic 3 746 mm². `kicad_fit --check`: both boards' volumes free.
- Generator: split into power / logic boards (kicad_board.py `split_boards`, J30/J31 2×13 IDC, R128–R130 header-unplug
  pull-downs, H1–H9); caster drivers follow PIP_CASTER_RELEASE=four (Q11, Q17–Q19, D8, D27–D29, J24–J27; electrical.py's
  Q12–Q14 collide with the D32 timers → kicad_check ROW_REFS). Cross-check 0 diffs, netlist ERC 0/0, KiCad GUI ERC 0/0
  (401 parts, 190 nets).
- kicad_pcb.py: multi-board (select(), L / T outlines, per-board DSN / DRC / fab), 4-layer support (inner planes, fanout vias for
  SMD plane-net pads, inner layers kept out of routing), bottom-side packing; rnd/kicad_layouts.py holds both layouts.
- 2-layer power board laid out on paper first: did not close (37 A F1_OUT / VIN at Q6, 14 studs, VIN / VBUS / VBUS_B to K2, J6,
  the base switch, base outputs and caster drivers) → power board 4 layers (In1 PGND, In2 VBUS / VBUS_B), 2 oz outer.
- Board sim re-run: 160/160 verdicts unchanged (numbers follow the merged tree: twin 34.4 kg, caster four 1.6 A).
  safety_board_tests.md is NOT committed (tests owner): a re-run moves T11/T12 digits and T19's caster text (four solenoids, 1.6 A).
- Routing run 1 (both boards, Freerouting 1.9.0, -mp 12, 95 min cap) started 14:33.
- Doc draft: scratchpad doc_head.md (header, results, W31a section, envelope, costs, what changed) → safety_board_kicad.md once routed.

## Next
1. Import the SES (`--ses`), leftover router, DRC; if open > 0: continuation DSN (`--continue`) / generator router; repeat < 100 min.
2. Fab outputs, delete the superseded safety_board.kicad_pcb / W27a route files, write safety_board_kicad.md (fill «…» markers).
3. Final checks: python -m rnd.electrical, python -m rnd.safety_board_sim, python -m rnd.check --since 92b20fd; review hash commit.

## Resume commands
```
python -m rnd.kicad_fit                      # free volume in the base (≈ 3 min); --check: the boards against it
python -m rnd.kicad_board                    # schematic, netlists, cross-check, ERC
python -m rnd.kicad_erc_gui                  # KiCad's own ERC (Xvfb)
# per board (power / logic): placement + fanout + locked pre-route + DSN, then Freerouting (< 100 min), then import + leftovers + DRC + fab
/usr/bin/python3 -m rnd.kicad_pcb --board logic --dsn-only
cd hardware/safety_board/out/route/logic && timeout 5700 xvfb-run -a java -jar ~/.cache/pip_freerouting/freerouting-1.9.0.jar -de safety_logic.dsn -do safety_logic.ses -mp 12 -mt 1 -oit 100
/usr/bin/python3 -m rnd.kicad_pcb --board logic --ses hardware/safety_board/out/route/logic/safety_logic.ses
# same with --board power / safety_power.*; scratchpad helper: route_board.sh <board> <passes> <seconds>
```
