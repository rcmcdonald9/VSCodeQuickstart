# W27a progress: safety board complete for the G-SB review (D32 board timers, routing to 0, harness electrical follow-ups)

Owner (2026-11-28): "Fix the safety board first, then we'll review." Reviewers: owner + owner's father (D30). This branch
draws and routes the revision; it does not review or sign it and does not touch the G-SB section of safety_board_tests.md
(only T4's "R3" → "R5").

Base commit: cce2ea6

## Done
- D32 board timer pair: electrical.py `BOARD_TIMER`, `board_timer_values()` (A 2.04–2.49 s RC, B 2.218–2.250 s crystal, W 0.31–0.37 s, POR 1.5–4.0 s;
  base off 1.85–2.25 s), `PIP_BASE_TIMER=board` default, `omron`/`g9sa` = G9SA. Netlist rows U20 + U73–U81; drawn (U35, U64–U81, Q12–Q16, Y1, TP30–TP34);
  381 parts / 186 nets; cross-check 0 diff, netlist ERC 0/0, KiCad GUI ERC 0/0. omron variant still generates (304 parts, 0 diff).
- Sim: Board `_bt_step` (two timers, XOR window, BT_PROVEN / BT_FAULT, POR, own rail); `board_timer_scenarios()` 8 rows (power-up healthy,
  A −35 %, A inside window, B dead, A stuck, inputs stuck, drift after power-up, logic rail lost); base sequences at the pair's corners.
  tests_md: T4 R3 → R5; T17 frozen on the G9SA numbers (tests owner).
- PCB: 240 × 160 mm (was 135), clamp gates U7/U8/U56/U57 under the channel, swap placement (HPWL 23.2 → 13.5 m).
- Harness follow-ups: electrical.py `harness_followups()` (+ section in electrical.md), connectors / buses tables.
- sw: bringup.yaml `pi_gpio` (GPIO26 caster, GPIO5 BT_OK, …), `pi_gpio()` / `estop_spec()`; can_map B2 `[adapter, wpitch]`, torso node (USB),
  termination check; test_s1 `test_pin_map`.
- Main merged (W25b gripper, 6902a3e).
- U21 VIN Kelvin: VIN_SNS via NT3 on R79 pad 1 (U21-2, its decoupling, R85).
- Routing: clamp / stop-path nets pre-routed + locked by the generator's own maze router (`patch_open`), Freerouting 1.9.0
  pass r1 (-mp 4, 50 min): 108 unconnected items after import + 22 generator routes; r2 = `--continue` (-mp 6) running;
  GND pads joined to the pour after the fill (fill-aware pass); close vias merged; NT pour margin 1.1 mm.
- sw.test_s1 ✅ (14. pin map), sw.test_s2 ✅.

## Next (as of 09:10)
0. Import r2: `/usr/bin/python3 -m rnd.kicad_pcb --ses hardware/safety_board/out/route/r2.ses`; if open items remain, `--continue` + another
   Freerouting run (< 100 min) + `--ses`; then `python -m rnd.kicad_erc_gui`, fill the numbers / hash in safety_board_kicad.md.
1. D32 board timer pair (electrical.py `BOARD_TIMER`, `PIP_BASE_TIMER=board` default, `omron`/`g9sa` = the G9SA U20); netlist, schematic, sim (power-up mismatch + failure), ERC, cross-check.
2. Routing to 0 unrouted / 0 DRC errors (Freerouting passes < 100 min, resume from the last .ses; clamp/stop nets first; Kelvin taps).
3. Harness electrical follow-ups (W24c) + wrist USB camera (W25b) in electrical.py/md.
4. sw: GPIO26 caster release (+ the timer GPIO) and can_map B2/C2 termination; sw tests.
5. BOM lines for the lead (report only).

## Resume commands
```
python -m rnd.electrical && python -m rnd.kicad_board && python -m rnd.safety_board_sim
/usr/bin/python3 -m rnd.kicad_pcb --dsn-only     # or --continue on a routed board; then the printed Freerouting command; then --ses <file>
python -m rnd.kicad_erc_gui
python -m sw.test_s1 && python -m sw.test_s2 && python -m rnd.check --since cce2ea6
```
