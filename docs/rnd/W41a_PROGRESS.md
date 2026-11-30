# W41a progress: base loose ends (unheld cam_lever / plug, R5 → J6 lead)

Base commit: fd62d15 (main with D20). Files: rnd/parts/base.py, rnd/fastener_audit.py (BASE_JOINTS), rnd/parts/harness_cad.py
(base routes), rnd/video/web_steps_v4.py (base / coupling steps).

## Done
- [x] plug: 2 mm top flange (|y| ≤ 30) in a 2 mm deck-top rebate (|y| ≤ 31) round the pass-through; the coupling's front-wall
      stubs sit on its ends → captured by the 4 coupling screws (0 new fasteners). BASE_JOINTS: plug × deck*, plug × coupling.
- [x] cam_lever: Ø18 hub + Ø10 shaft through a Ø10.4 bore in the socket's +y wall at (x −60, z Z1 + 20), split tip snaps into a
      Ø12.4 relief at the socket face (printed snap, $0). BASE_JOINTS: cam_lever × coupling (clip). base.CAM_LEVER.
- [x] B-PCH route (R5 top terminal → J6 +y face) in harness_cad base_routes.
- [x] guide: plug drops in before the coupling; lever caption.

- [x] fastener_audit: 357 pairs, 0 gaps, 0 parts not held (was 2: cam_lever, plug).
- [x] harness_cad 0/0/0 (81 routes); B-PCH routed 329 mm (> 0.3 m: see below).
- [x] struct_mass 4.478 → 4.479 (+0.7 g); spacing MATE pairs plug/deck, cam_lever/coupling (0 hard).
- [x] guide regenerated (only the coupling sub-step + lever caption change), web_export_cad + web_assembly_check: 0 interferences
      (the lever's Ø11.6 snap lip is not drawn: the check has no snap allowance).
- [x] rnd.check --since fd62d15: all ✅ (assembly_seq, spacing, integration, assembly_check, swept, harness_cad, fastener_audit,
      run_all --quick, basket, test_params).

## R5 → J6 (not closed: needs a decision)
Routed 0.33 m vs the ≈ 0.3 m guidance. R5 → J6 is 0.29 m straight from the rear-left cell, and any route has to climb over the
battery (top z 98) and drop past band A's bar under the logic board: ≥ 0.31 m. No nearer belly volume: the rear-right cell is
K1's, the corridors beside the ballast cradles are 15.7 mm, the w0 / w270 cans and the board L fill the front-right, and over
the logic board blocks its removal (on the deck: J6 is under the logic board, so the deck could not come off). Options for the
lead: accept 0.33 m (18 AWG pre-charge pulse lead: +7 mΩ on 3.3 Ω), or the kicad owner moves J6 to the strip's −x end in the next
power-board revision (≈ 0.25 m routed).
