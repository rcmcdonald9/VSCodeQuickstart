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

## Open
- [ ] export → fastener_audit (target 0 unheld) → harness_cad (0/0/0, B-PCH length)
- [ ] masses / params; guide regen + web_export_cad + web_assembly_check; rnd.check --since fd62d15
