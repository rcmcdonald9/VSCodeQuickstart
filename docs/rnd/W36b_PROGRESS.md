# W36b progress: power board closed to 0 open / 0 DRC errors by hand routing; review revision declared

Goal (lead, 2026-11-30): the 4-layer safety power board to **0 unconnected / 0 DRC errors** without a new Freerouting run:
the 4 small-signal connections run 14 (seed 27) left open (+3V3 at C134, PRE_N at R50, Q4_DRV R15 ↔ U9 pin 5, U16_Q U7 ↔ U16),
drawn by hand in the generator; stop path, Kelvin taps and power copper locked and untouched; then fab outputs for both boards,
ERC / cross-check / board sim re-run, and the commit hash written into safety_board_kicad.md as the review revision.
This branch does not review or sign anything (D30: owner + owner's father); it does not touch electrical.py, the G-SB section
of safety_board_tests.md, CAD, sw or bom files.

Base commit: c720b24 (W31a merged + logged; power board = run 14 seed 27 import, 4 open).

## Done
- Why the leftover router could not close them (checked first: `patch_open` on the 4 nets, no rip-up and with 300 rip-ups:
  0 made): each open end sits in a pocket walled by locked stop-path diagonals and short neighbours. C134 pad 1 (B.Cu) and
  R50 pad 2 were reachable only through one Default / thin VIN track each; U7 pin 3 only across U7's own GND link; U9 pin 5
  only across one +5V track.
- rnd/kicad_gridroute.py (new, finds coordinates; changes no board): Dijkstra on a 0.1 mm raster of both outer layers + through
  vias, obstacles at the class clearance (zones at theirs), other nets' unlocked signal tracks optionally passable at a cost
  (reported as crossings), string-pulled with an exact shapely clearance check.
- rnd/kicad_layouts.py `hand_routes` (power): the routes as fixed coordinates (+3V3 24.8 mm / 1 via, PRE_N 17.9 mm / 1 via,
  U16_Q 37.2 mm B.Cu only, Q4_DRV 97.6 mm / 9 vias), plus the two knock-on links (+5V to C17 re-drawn north of Q4_DRV, +12V
  hopped over it on F.Cu with 2 vias); `hand_routes_ses` ties them to the run-14 s27 session.
- rnd/kicad_pcb.py `hand_routes()`: after the leftover router on an import of that session, removes the unlocked tracks the
  routes cross (never locked items, the stop path, VIN_SNS / Q9_D, plane nets, power copper > 0.3 mm), deletes vias left joined
  to nothing and the stubs of non-zone nets left with a free end, adds the routes locked; the crossed nets (R50's thin VIN lead,
  +3V3 at R43, +5V, +12V) are re-joined by the leftover router; GND re-joins through its pours (fill + zone-net pass + stitching).
- Full import, once (`PIP_PCB_SWAPSEED=27 /usr/bin/python3 -m rnd.kicad_pcb --board power --ses
  hardware/safety_board/out/route/power/safety_power_run14s27.ses`): leftover router 4 left as before → hand routes
  59 items, re-joins 3, 0 left → zone-net pass 4 → 33 stitching vias → **DRC 0 errors, 0 unconnected** (warnings: 55 silk
  overlap, 19 silk over copper, 3 silk edge, 6 dangling ends (4 as before + a GND and a VIN stub), 177 library-table); 2024
  segments (6.9 m), 295 vias. Against c720b24's board: same placement, same zones, stop-path nets / VIN_SNS / Q9_D identical,
  power copper > 0.3 mm identical; changed nets: the 4 routed + +3V3, +5V, +12V, GND, R50's VIN lead (+ CLAMP_DRV / PRE_OK:
  the same tracks written in reverse order by the import).
- Fab outputs regenerated: power (from the import), logic (`fab()` on the saved board: identical apart from timestamps),
  `--fab-index`.
- Checks: `python -m rnd.kicad_board` cross-check 0 differences, netlist ERC 0 / 0 (its outputs differ only by the worktree path /
  chain-listing order: not committed); `python -m rnd.kicad_erc_gui` 0 errors, 0 warnings; `python -m rnd.safety_board_sim`: verdict
  sequence identical in safety_board_sim.md and safety_board_tests.md (only T11 / T12 digits and T19's caster text move, as W31a
  said: reverted, tests owner); `python -m rnd.electrical` runs; its electrical.md drift (arm-joint rows from the merged tree) is
  not this branch's and was reverted.
- Board commit `edc3ff6` = the review revision; safety_board_kicad.md: header, tables, *What changed since abac6de* item 7, *Routing status*, tooling, *What the G-SB reviewers
  get* item 1 = the review revision.

## Next
- Owner + father: the G-SB review of the revision named in safety_board_kicad.md (D30). Layout items new in W36b for them:
  Q4_DRV's 97.6 mm / 9-via run (U9 pin 5 → R15) and R50's VIN sense lead now through 2 vias.
- Not done here (other owners): safety_board_tests.md T11 / T12 / T19 refresh (tests owner); electrical.md regeneration for the
  arm-joint rows (electrical owner).
