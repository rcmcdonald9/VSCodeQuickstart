# W22b progress: safety board fixed at the source (N1–N13), routed, for the G-SB review

Owner (2026-11-28): "Fix the safety board first, then we'll review." Reviewers: owner + owner's father (D30). This branch
produces the revision; it does not review it and does not touch the G-SB section of safety_board_tests.md.

Base commit: 6d2bc0e

## Done
- electrical.py netlist v5 (N1–N13 rows, LM5069 values + checks, brown-out U34, TL431 470 pF / 560 Ω, CASTER GPIO26); electrical.md regenerated
- kicad_board.py / kicad_check.py on netlist v5: no "issue Nx" patches left; 304 parts, 153 nets; cross-check 0 differences (186/186 claims, 19/19 chains); netlist ERC 0/0; KiCad GUI ERC 0/0 (python -m rnd.kicad_erc_gui)

- PCB generator rewritten; trial route (Freerouting -mp 4, 25 min): 74 unconnected, 3 clearance; Kelvin taps OK. Net classes were lost by pcbnew's Save (also at base): fixed (restore_pro).
- Full route running in the background: `cd hardware/safety_board/out/route && xvfb-run -a java -jar ~/.cache/pip_freerouting/freerouting-1.9.0.jar -de safety_board.dsn -do safety_board.ses -mp 30 -mt 1 -oit 100` (≈ 1 h), then `/usr/bin/python3 -m rnd.kicad_pcb --ses hardware/safety_board/out/route/safety_board.ses`
- Doc drafts for safety_board_kicad.md in the scratchpad (w22b/*.md + build_doc.py); final doc assembled after routing.

- Routing history: old placement 87 → 70 open (two runs); spread placement (connectors along the bottom) 52 open in one run (committed 3127ddf).
  Structural blockers seen: the top-strip gate highway shared with the LM5069 pocket traffic, the PGND B.Cu band across the channel bottom.
  v3 placement: LM5069 passives in an enlarged pocket (VBUS_B F.Cu starts y 34), PGND band 56–60 only. Run: out/route/v3.dsn → v3.ses (-mp 8), then
  `/usr/bin/python3 -m rnd.kicad_pcb --ses hardware/safety_board/out/route/v3.ses`; if worse than 52, `git checkout 3127ddf -- hardware/safety_board rnd/kicad_pcb.py`.
- Final checks done (2026-11-29 ~03:20): rnd.electrical ✅, safety_board_sim ✅ (tests.md byte-identical), sw.test_s1 ✅, rnd.check ✅ (rerun at the end).
- Doc: docs/rnd/safety_board_kicad.md is assembled by the scratchpad build_doc.py; if the scratchpad is gone, edit the doc directly (numbers from out/pcb_summary.json + safety_board_drc.rpt).

## Next
1. (done) electrical.py v5
2. (done) schematic regenerated
3. (done) sim re-run: same 111 ✅ / 49 ❌ (the ❌ are the documented counter-examples); only the twin mass 31.9 → 32.0 kg (upstream) moved base-ramp numbers by ≤ 0.1; FOUND: tests_md() regenerated the pre-D30 G-SB text → generator fixed to emit the committed D30 text (tests.md byte-identical)
4. PCB (in progress): rnd/kicad_pcb.py rewritten (layered power zones, Kelvin pocket, keepout-guided Freerouting, fab/). Run: `/usr/bin/python3 -m rnd.kicad_pcb` (PIP_FR_PASSES=20); `--no-route` for placement only. Jar: ~/.cache/pip_freerouting/freerouting-1.9.0.jar (auto-download)
5. docs: safety_board_kicad.md (what changed, For the reviewers, routing status, commit hash), electrical.md

## Resume commands
```
cd <worktree>; git log --oneline 6d2bc0e..HEAD
python -m rnd.electrical && python -m rnd.kicad_board --pcb && python -m rnd.safety_board_sim
curl -sSL -o freerouting.jar https://github.com/freerouting/freerouting/releases/download/v1.9.0/freerouting-1.9.0.jar
```
