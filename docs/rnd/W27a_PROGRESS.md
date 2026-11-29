# W27a progress: safety board for the G-SB review (D32 board timers, Kelvin, routing, harness electrical follow-ups)

Owner (2026-11-28): "Fix the safety board first, then we'll review." Reviewers: owner + owner's father (D30). This branch
draws and routes the revision; it does not review or sign it and does not touch the G-SB section of safety_board_tests.md
(only T4's "R3" → "R5").

Base commit: cce2ea6 (main merged at 6902a3e, W25b gripper).

## Done
- **D32 board timer pair** (electrical.py `BOARD_TIMER`, `board_timer_values()`, `PIP_BASE_TIMER=board` default, `omron` / `g9sa` = the
  G9SA, regenerates W22b's 304-part drawing with 0 differences): A = RC on a TLV3202 (2.04–2.49 s), B = 32.768 kHz crystal counter
  (2.218–2.250 s), cross-check window W 0.31–0.37 s, POR 1.5–4.0 s, own 3.3 V (L78L33 from +24V_L); base off 1.85–2.25 s; switches = 2 × BSS84
  in series in U21 EN; BT_OK → GPIO5. Netlist rows U20 + U73–U81; drawn (U35, U64–U81, Q12–Q16, Y1, TP30–TP34); U27 / R78 / J19 / SB1b gone.
- **Sim**: Board `_bt_step`; 8 board-timer rows (power-up healthy; A −35 % mismatch; A inside the window; B dead; A stuck; inputs stuck;
  drift after power-up; logic rail lost), all ✅; base sequences at the pair's corners; every earlier verdict kept. tests_md: T4 R3 → R5 only;
  T17 kept on the G9SA text (tests owner).
- **U21 Kelvin**: VIN_SNS via NT3 on R79 pad 1 (U21-2, its decoupling, R85) + fixed stubs.
- **PCB**: 240 × 160 mm; LM5069 pocket with all its passives; clamp gates under the channel; swap placement (23.0 → 13.2 m); B.Cu corridor
  under the channel; pre-route + lock of the stop-path nets; leftover maze router (+ transactional rip-up); post-fill zone-net pass; DRC now
  with the net classes (W22b's ran Default-only); class track clearance 0.2 mm (zones keep 1.0 / 0.5 mm). Result: **32 unconnected, 0 DRC
  errors** (warnings: silk, 1 dangling stub, library-table artefacts). Fab outputs regenerated (not orderable: 32 open).
- ERC: netlist 0/0, KiCad GUI 0/0; cross-check 0 differences (382 parts, 187 nets, 51 rows, 211 claims, 20 chains).
- **Harness follow-ups** (electrical.py `harness_followups()`, electrical.md section): XT30(2+2), lift from the base (own pair, cat 0),
  pawl 12 V, lidar UART + 14-pin pogo, 28 AWG CAN, 16 AWG umbilical drop, B2/C2 termination, pitch encoder → torso node (USB), W25b
  USB UVC wrist camera (5.12 m > 5 m: forearm USB hub; 640×400 Y8 60 fps or MJPEG; 9.4 mm ribbon in the 10 mm roll cassette).
- **sw**: bringup.yaml `pi_gpio` (GPIO26 caster, GPIO5 BT_OK, …), `pi_gpio()` / `estop_spec()` in bringup.py; can_map B2
  `[adapter, wpitch]`, torso node under `usb_nodes`, termination check in can_map.py; test_s1 `test_pin_map`. sw/safety.py untouched.
- Review revision: abac6de99ec6d0cd793ed158721aaec27175caa2 (recorded in safety_board_kicad.md by the next commit).
- Checks: rnd.electrical ✅, rnd.safety_board_sim ✅, sw.test_s1 ✅, sw.test_s2 ✅, rnd.check --since 6902a3e ✅ (= cce2ea6 + main;
  --since cce2ea6 would re-run main's CAD checks).

## Next (not done here)
1. The 32 open connections (safety_board_kicad.md *Routing status*): a Freerouting continuation (`--continue` → Freerouting → `--ses`;
   1.9.0 hung at load on this board's continuation DSN even with the zero-length tracks dropped: try Freerouting 1.9 on a DSN exported from
   pcbnew's GUI, or finish the ≈ 6 stop-path + channel crossings by hand in pcbnew), then re-check DRC / fab.
2. Tests owner: T17 for the board timers (1.85–2.25 s) + the proposed T17b power-up cross-check test; refresh T11 / T12 digits.
3. Lead / BOM: the lines in the W27a report (U27/R78/J19/SB1b removed, torso node, wrist UVC + forearm hub, …).

## Resume commands
```
python -m rnd.electrical && python -m rnd.kicad_board && python -m rnd.safety_board_sim
/usr/bin/python3 -m rnd.kicad_pcb --dsn-only      # placement + locked pre-route; then Freerouting on out/route/safety_board.dsn (-mp 6, < 100 min)
/usr/bin/python3 -m rnd.kicad_pcb --ses hardware/safety_board/out/route/r7.ses   # this revision's board
python -m rnd.kicad_erc_gui
python -m sw.test_s1 && python -m sw.test_s2 && python -m rnd.check --since 6902a3e
```
