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
- Routing (Freerouting 1.9.0, fresh runs only, each < 100 min):
  - logic run 1 (-mp 12, 9 min): 5 open → run 2 (-mp 40, 31 min): 1 open (BT_X, 100 mm) → `--patch` (leftover router, wide
    rip-up): **0 open, 0 DRC errors** (final: `--ses out/route/logic/safety_logic_run2.ses` then `--patch`).
  - power run 1: Freerouting placed no via (whole-board wire keep-outs on In1/In2) → the 4-layer board is now exported as a
    2-layer DSN; run 2: 53 open; run 3: 31 (LM5069 pocket had no B.Cu); run 4: 33 (+ continuation 30); run 5 (B.Cu corridors in
    leg B, bottom spacing 2.6): 13; run 6 (U21 by R79, TP1 on VBUS, band-first packing): 3 → continuation: 2 (CASTER_REL from
    the strip's corner, a GND island); run 7 (strip ↔ pocket B.Cu corridor, caster block right half): 12 → continuation 10;
    run 8 (bottom parts kept out from under top power pours, regulators band-first) → continuation 8: 3 open, 0 errors (committed
    0df6d61: CASTER_REL R105 strip → J30, OV_B at R93, U1 VIN boxed in by Q6 / F1_OUT; the leftover router finds no path);
    run 9: layout fix — base output (F4, J20, J21) + R8 moved to the strip (VBUS_B plane), caster block (Q11, Q17–Q19, D8,
    D27–D29, J24–J27) fixed in leg B next to J30, U1 fixed right beside Q6 (VIN pin toward the drain finger).
    Run 9 → 6 open (TP4 / TP20 packed in the strip's corner, D24 in band A, VIN_SNS boxed in at NT3, U9 +12V, OVB_P);
    continuation 9: still 6 (and a continuation unlocks the stop path, so the final board comes from a fresh run + leftovers only).
    Run 10 (TP4 / TP18 / TP19 / TP20 by their nets, D24 by the DISC_B RC) → 7 open (VIN_SNS again, DISCB_X, U16_RC, U24_Q, +3V3).
    Run 12 (-mp 40): the U21 Kelvin pair drawn by hand and locked (fixed_tracks), VIN_SNS pre-routed with the stop path. All imports 0 DRC errors
    except where noted. Freerouting 2.1.0 tried once: 273 unrouted after 6 passes, not used. A continuation got OOM-killed once
    (shared machine): -Xmx900m–1200m now.
  - Import lessons: Freerouting's SES carries only part of the locked ("fix") wiring → `import_dsn_fixed` adds the routed DSN's
    fix wires / vias back (W27a's import had lost pieces of its pre-route: its open list held LATCH, U8_OUT, G_B); `--ses` no
    longer overwrites the routed DSN.
- safety_board_kicad.md rewritten (header, W31a section: free volume, options, costs, split + header pin map, unplugged = safe,
  caster drivers, envelope for the base engineer, what changed since abac6de; PCB for two boards; tooling); «…» markers left
  for the power figures and the review hash.
- electrical.md regenerated (merged tree: caster four rows; electrical.py unchanged). Logic placement reproduces (0 diffs).

## Next
1. Power run 12: import (`--ses out/route/power/safety_power_run12.ses`), then `--patch` if needed. Fallback: 0df6d61's board (3 open).
2. Fab outputs (`--fab-index`), delete the superseded safety_board.kicad_pcb / W27a route files, fill the «…» markers.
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
