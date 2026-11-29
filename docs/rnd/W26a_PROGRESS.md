# W26a: harness mounting features, fastener audit, fewest fasteners (progress)

Track files: rnd/parts/roll.py, shoulder.py, arm.py, upper.py; covers.py (non-base functions only); rnd/assembly_seq.py
(non-base entries); docs; rnd/fastener_audit.py (new). Base commit: 54932aa.

## Done
- (nothing yet)

## Next
1. Cut the harness features (docs/rnd/harness.md "Mounting features") into roll / shoulder / arm / covers / upper.
2. rnd/fastener_audit.py (standing check, rnd/check.py CAD set).
3. Fewest fasteners (D33) on the non-base modules.

## Resume
```bash
python -m rnd.video.web_export_cad --parts      # ≈ 4 min: rnd/out/web/*.stl (the CAD the harness is checked against)
python -m rnd.parts.harness_cad                 # routes + checks → docs/rnd/harness_cad.json
python -m rnd.check --since 54932aa             # once at the end
```
