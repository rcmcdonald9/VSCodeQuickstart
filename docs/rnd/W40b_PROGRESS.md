# W40b: torso side of the D20 pitch motors (progress)

Branch: worktree-agent-ab82a621767c015d8 on d20-int (f731695: main + W37a D20 CAD clean-up + W38a / W39a). Files: rnd/parts/upper.py
(hub tray), harness_cad HUB_SITE + torso_routes(), rnd/harness.py (guide text), rnd/video/*, rnd/bom.py, rnd/m1_kit.py.
Not touched: covers.py, arm.py (W40a, D20 pinch).

## Done
- **Pitch swap (W37a Open 1a).** upper.HUB_TRAY y 46 → 36 (the D20 can's rear face is at |y| 46.6 and backs off 8.5 mm
  inboard: 2.1 mm left, as on the GIM6010). The 2 × M3 flange screws stay at y ±30. Pitch-only cartridge_swap: ✅ "8.5 mm along
  its axis, then 150 mm sideways through wall A's exit slot (270°)" (was stuck after 0.5 mm by the tray).
- **Hub board (W37a Open 1b).** harness_cad.HUB_SITE re-laid inside |y| 35 as a 20 mm hex grid: rows 0 / ±35 at x −4 / 16 / 36,
  rows ±17.5 at x 6 / 26 (20.2 mm between neighbours). Same 13 sites, same row per lead. Finger columns now reach |y| 45
  (can face 46.6). The AI bay's rear posts had no room in the grid: (24, ±12) → (42.5, ±17.5), 18.7 mm off the nearest
  sites and 1.5 mm behind the Pi. Park vectors follow the connector axes (web_assembly._park), so nothing else changed.
  T-SPK / T-CHL re-routed between the rear post and the arm ribbon's parked XT60 (guide 7.2 / 7.11 / 15.3).
- **Guide sub-steps for the D20 lead paths (Problem 3).** harness.route_paths() gives guide text for each W37a D20 path
  (L/R-ELB / -EEN up the 4 mm gap behind the can, L/R-TRK-E through the fence slot into the neck, L/R-TRK-A over plates A / B,
  L/R-PIT / -PEN off the can face, U-UMB / H-LIFT / T-PWL in the carriage-to-can gap). It goes into harness_guide.json as
  "path", and web_assembly.insert_harness gives each path its own pre-wire / lay sub-step. The moved elbow node sockets
  come from harness_cad's routes, so no step edit was needed. Pitch / elbow pigtail module names now follow the arm set
  (GIM8108-8 on D20).
- **Strap text (Problem 4).** bom.py and m1_kit.py STRAP now say 77 × 14 with the ear-lobe notch. Not changed: bom says M4 × 12 and
  shoulder.SLOT_KEY says M4 × 10 + washer.
- **Parts in no step (Problem 5).** W38a's steps (web_steps_v4.py base steps: power_k1 / bracket / clamps, logic_board +
  power_board_ribbon) cover them; resolve() runs without the "parts in no step" exit.

## Checks
- Guide (web_export_cad → harness_cad → web_assembly_check, 1235 parts, 296 harness pieces, Ø20 finger probes, no allowance):
  **0 interferences** (was 22 hub rows at 15.2 / 15.3; the first run after the re-lay had 4: T-SPK / T-CHL × the parked TRKT
  XT60 at 7.2 / 7.11 / 15.3, fixed by the re-route). docs/video/assembly_check.md.
- harness_cad: static 0 / bend 0 / sweep hard 0 (80 routes).
- `python -m rnd.check --since f731695` (1425 s, 9 checks): all ✅: bom, harness, harness_cad, assembly_seq (swap pitch /
  elbow / yaw / lift / wrist all ✅), spacing (13 under target, **0 hard**; the 3 base hard pairs W37a listed are gone with
  W38a's base), integration, assembly_check, swept, fastener_audit.
- Mass: e_tray 88.73 → 84.34 cm³ (−4.4 cm³, ≈ −5.6 g PETG); posts unchanged in length.
- BOM total in the regenerated docs: $6,860 → $7,003. This comes from W38a's base fasteners and boards, now merged in.
  The strap change is text only ($0).

## Open
- None in this track's files. Outside them: the strap's screw is M4 × 12 in bom.py / m1_kit.py but M4 × 10 + washer in
  shoulder.SLOT_KEY (shoulder.py owner to reconcile). The pinch (W37a Open 0) is W40a's.
