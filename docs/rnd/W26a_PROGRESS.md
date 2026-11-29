# W26a: harness mounting features, fastener audit, fewest fasteners (progress)

Track files: rnd/parts/roll.py, shoulder.py, arm.py, upper.py; covers.py (non-base functions only); rnd/assembly_seq.py
(non-base entries); docs; rnd/fastener_audit.py (new); rnd/check.py (CAD set). Base commit: 54932aa.

## Done
- Harness features cut along the routes' centrelines (shoulder.wire_channel; HX tables in roll.py / arm.py, NECK_LEAD /
  LIFT_LEAD in upper.py, YAW_LEAD_PATH / MAST_CAP_RIBBON / POD / FOLD in covers.py, PLUG in shoulder.py).
  New parts: arm e_spring_ring (static) + e_spring_hub (drawn in the forearm entry); hub tray = part of the e_tray deck.
  First harness_cad run (before the round-channel fuse fix): 6 static fails (2 base, 4 = my e-deck posts, moved), sweep 2
  (e_spring_hub frame, fixed by drawing it with the forearm).
- rnd/fastener_audit.py: FCL contacts on rnd/out/web, JOINTS tables in the 5 track modules, BASE_JOINTS / HAND_JOINTS
  readings, held-to-ground union-find, D33 census; added to rnd/check.py CAD set (heavy: re-exports stale meshes).
- Structural gaps fixed: shoulder tie (bracket ↔ carriage, 2 × M5), torso half-shells (2 × M4 each into the ties),
  e-deck on the carriage (2 × M3), head bracket sleeve + 1 × M5, belt duct clamped by the mast cap halves.
- D33 trims (see D33 table in rnd/fastener_audit.py).
- assembly_seq.fasteners(): tie M5 (pitch), head bracket M5 + deck M3 (lift rows).

## Next
1. Partial export (scratch partial.py) → harness_cad → fastener_audit; fix leftovers.
2. Full export + rnd.check --since 54932aa (pinch, joints, stiffness, dexterity, stow, spacing, integration, assembly_check,
   swept, harness, audit).
3. Docs: harness.md feature table status, fastener_audit.md, report.

## Resume
```bash
python -m rnd.video.web_export_cad --parts      # ≈ 11 min on the shared machine: rnd/out/web/*.stl
python -m rnd.parts.harness_cad                 # ≈ 2.5 min → docs/rnd/harness_cad.json
python -m rnd.fastener_audit                    # seconds once the meshes are fresh → docs/rnd/fastener_audit.md/.json
python -m rnd.check --since 54932aa             # once at the end
```
