# W27a progress: safety board complete for the G-SB review (D32 board timers, routing to 0, harness electrical follow-ups)

Owner (2026-11-28): "Fix the safety board first, then we'll review." Reviewers: owner + owner's father (D30). This branch
draws and routes the revision; it does not review or sign it and does not touch the G-SB section of safety_board_tests.md
(only T4's "R3" → "R5").

Base commit: cce2ea6

## Done
- (starting)

## Next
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
