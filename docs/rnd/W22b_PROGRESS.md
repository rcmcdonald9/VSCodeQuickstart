# W22b progress: safety board fixed at the source (N1–N13), routed, for the G-SB review

Owner (2026-11-28): "Fix the safety board first, then we'll review." Reviewers: owner + owner's father (D30). This branch
produces the revision; it does not review it and does not touch the G-SB section of safety_board_tests.md.

Base commit: 6d2bc0e

## Done
- electrical.py netlist v5 (N1–N13 rows, LM5069 values + checks, brown-out U34, TL431 470 pF / 560 Ω, CASTER GPIO26); electrical.md regenerated

## Next
1. electrical.py netlist v5: N1–N13 at the source, LM5069 values, brown-out supervisor, TL431 decoupling
2. kicad_board.py / kicad_check.py follow the v5 table (no "issue Nx" patches), regenerate, ERC 0/0, cross-check 0
3. python -m rnd.safety_board_sim (every row passes; safety_board_tests.md must stay byte-identical)
4. PCB: Freerouting 1.9.0 (jar in the scratchpad; re-download: see below) + scripted power stubs, DRC, fab outputs
5. docs: safety_board_kicad.md (what changed, For the reviewers, routing status, commit hash), electrical.md

## Resume commands
```
cd <worktree>; git log --oneline 6d2bc0e..HEAD
python -m rnd.electrical && python -m rnd.kicad_board --pcb && python -m rnd.safety_board_sim
curl -sSL -o freerouting.jar https://github.com/freerouting/freerouting/releases/download/v1.9.0/freerouting-1.9.0.jar
```
