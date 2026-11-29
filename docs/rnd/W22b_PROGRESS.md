# W22b progress: safety board fixed at the source (N1–N13), routed, for the G-SB review

Owner (2026-11-28): "Fix the safety board first, then we'll review." Reviewers: owner + owner's father (D30). This branch
produces the revision; it does not review it and does not touch the G-SB section of safety_board_tests.md.

Base commit: 6d2bc0e

## Done
- electrical.py netlist v5: N1–N13 in the table itself; LM5069 values (R79 1.5 mΩ, R82 18.7 k, C56 100 nF, C55 33 nF) with checks; brown-out U34 (MCP120-300); TL431 R43 560 Ω / C44 470 pF; caster release GPIO26. electrical.md regenerated.
- kicad_board.py / kicad_check.py on v5: no N1–N13 patches; 304 parts, 153 nets; cross-check 0 differences (51 rows, 186/186 claims, 19/19 chains); netlist ERC 0/0; KiCad GUI ERC 0/0.
- Board sim re-run: same verdicts (111 ✅ / 49 ❌ counter-examples); tests_md() fixed to keep the D30 G-SB text (safety_board_tests.md byte-identical).
- PCB: rnd/kicad_pcb.py rewritten (layered power zones, Kelvin pocket, gate highway, keepout-guided Freerouting round trip, own SES importer, net classes kept, fab/). Routed: 0 DRC rule errors, 53 connections open (listed in safety_board_kicad.md *Routing status*).
- safety_board_kicad.md rewritten (what changed, For the reviewers, PCB, routing status, review hash).
- Review revision: 065df47489693fcafbb91978c7e75757a177cf94 (recorded in safety_board_kicad.md by the next commit).
- Final checks: rnd.electrical ✅, safety_board_sim ✅, sw.test_s1 ✅, rnd.check --since 6d2bc0e ✅.

## Next (not done here)
1. Finish the 53 open connections: `/usr/bin/python3 -m rnd.kicad_pcb --continue`, run the printed Freerouting command (≥ 1 h; this environment stops background jobs at 2 h), then `--ses <file>`; or by hand in pcbnew. The v3 placement idea (LM5069 passives in an enlarged pocket, narrower PGND band under the channel) is in the scratchpad only (not committed).
2. D32 board-timer pair in place of the G9SA U20; tests owner: T4 "R3" → R5; sw owner: GPIO26 caster release.

## Resume commands
```
python -m rnd.electrical && python -m rnd.kicad_board && /usr/bin/python3 -m rnd.kicad_pcb --ses hardware/safety_board/out/route/safety_board.ses
python -m rnd.kicad_erc_gui; python -m rnd.safety_board_sim
```
