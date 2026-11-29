# W31a progress: safety board made to fit the base, and routed to 0 open / 0 DRC errors (for the G-SB review)

Owner (2026-11-28): "Fix the safety board first, then we'll review." Reviewers: owner + owner's father (D30). This branch
re-lays-out and routes the board; it does not review or sign it and does not touch the G-SB section of safety_board_tests.md,
rnd/parts/*, sw/* or bom.py.

Base commit: 92b20fd (W27a merged + logged; review revision then abac6de, 240 × 160 mm, 2 layers, 32 open).

## Done
- Free-volume probe (rnd/kicad_fit.py → hardware/safety_board/out/fit.json): the 315° sector is free z 34–119 as an L
  (x 46–174 / y −46…−110 + x 46–108 / y −110…−174 ≈ 12 160 mm² per level) plus a 26 mm strip y −53…−79 to x −54 (z 34–82).
  Courtyard budget after the split: power 7 866 mm² (6 716 THT), logic 3 746 mm².
- Generator: split into power / logic boards (kicad_board.py `split_boards`, J30/J31 2×13 IDC, R128–R130 header-unplug
  pull-downs, H1–H9); caster drivers follow PIP_CASTER_RELEASE=four (Q11, Q17–Q19, D8, D27–D29, J24–J27; electrical.py's
  Q12–Q14 collide with the D32 timers → kicad_check ROW_REFS). Cross-check 0 diffs, netlist ERC 0/0 (401 parts, 190 nets).
- kicad_pcb.py: multi-board (select(), L / T outlines, per-board DSN / DRC / fab); rnd/kicad_layouts.py holds the layouts.
- Logic board (2 layers, 1 oz, L 128 × 128 with the 66 × 64 notch): placed (gap 2.6), stop path pre-routed (6 locked),
  Freerouting 1.9.0 run 1 started (out/route/logic, -mp 12, 95 min cap).

## Next
1. Power board: 4 layers (In1 PGND, In2 VBUS / VBUS_B split, outer 2 oz) on the L + strip; layout in kicad_layouts.power().
2. New layout, pre-route the stop path (locked), Freerouting in passes < 100 min, leftovers with the generator's router.
3. Fab outputs, ERC, cross-check, board sim; review hash + "what changed since abac6de" in safety_board_kicad.md.

## Resume commands
```
python -m rnd.kicad_fit                      # free volume in the base (≈ 3 min)
python -m rnd.kicad_board                    # schematic, netlists, cross-check, ERC
/usr/bin/python3 -m rnd.kicad_pcb --board logic --dsn-only     # placement + locked pre-route + DSN
cd hardware/safety_board/out/route/logic && timeout 5700 xvfb-run -a java -jar ~/.cache/pip_freerouting/freerouting-1.9.0.jar -de safety_logic.dsn -do safety_logic.ses -mp 12 -mt 1 -oit 100
/usr/bin/python3 -m rnd.kicad_pcb --board logic --ses hardware/safety_board/out/route/logic/safety_logic.ses
```
