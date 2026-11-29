# W24c: CAD harness + pre-wire per module (progress)

Owner request (RND_PLAN §4 item 10b, rule 7a): each module is pre-wired as it is built (pigtail, connector, tie-downs,
labelled plug parked for the main harness); a final hook-up plugs everything into the trunk. Base commit: fc89c8e.

Files (this track only): rnd/parts/harness_cad.py (new), rnd/harness.py, docs/rnd/harness.md, docs/rnd/harness_build.md (new),
generated docs/rnd/harness_cad.json + docs/rnd/harness_guide.json + docs/rnd/harness.json. Not touched: roll/arm/shoulder/upper/
base/covers.py, rnd/video/*, rnd/electrical.py, rnd/kicad_*, rnd/bom.py.

## Done
- Architecture (rnd/harness.py W24c section): wire / connector catalogues, PIGTAILS (55 module leads), TRUNKS (12), labels,
  guide mapping (pre-wire step + plug step), HOOKUP (base before the deck, 13, 14), MANUAL_FEATURES, BOM, docs.
- CAD (rnd/parts/harness_cad.py): frames for every joint (lift, pan, tilt, pitch … wrist roll, + fractional frames for the
  rolling / pan loops), robot meshes by frame (queried frame-local), 74 routes as filleted swept tubes, connector bodies,
  ties, clock-spring spirals → rnd/out/web/harness/*.stl; checks: solid crossings (0 fails, 85 declared feature crossings),
  bend radius (0 under), joint sweeps over twin JR / head / lift (0 < 2 mm; 5 robot-pose items at l.yaw −125°).
- Lift crossing redesigned: two flat-ribbon rolling loops on the belt duct (no space for a drag chain's fixed end).
- docs: harness.md (tables, topology, crossings, CAD results, features for owners, BOM), harness_build.md (sequence).

- `python -m rnd.check --since fc89c8e`: rnd.harness, assembly_seq, spacing, integration, assembly_check, swept all ✅
  (2967 s; no regenerated report changed).

## Next (for the lead / owners)
1. Owners cut the mounting features in docs/rnd/harness.md ("Mounting features …"); re-run harness_cad after each CAD merge.
2. rnd/check.py MAP: add `rnd/parts/harness_cad.py → rnd.parts.harness_cad` (today it maps only to the generic CAD checks).
3. Next guide update: animate pre-wire / hook-up from docs/rnd/harness_guide.json (rnd/out/web/harness/*.stl).

## Resume
```bash
python -m rnd.video.web_export_cad --parts      # ≈ 4 min: rnd/out/web/*.stl + parts.txt (the CAD the harness is checked against)
python -m rnd.parts.harness_cad                 # ≈ 90 s: routes + checks → docs/rnd/harness_cad.json, harness_guide.json, STLs
python -m rnd.harness                           # tables → docs/rnd/harness.md, harness_build.md (reads harness_cad.json)
python -m rnd.parts.harness_cad --route L-TRK   # one route's clashes / corners
python -m rnd.check --since fc89c8e             # once at the end
```
