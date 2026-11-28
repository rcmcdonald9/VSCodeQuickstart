# W24c: CAD harness + pre-wire per module (progress)

Owner request (RND_PLAN §4 item 10b, rule 7a): each module is pre-wired as it is built (pigtail, connector, tie-downs,
labelled plug parked for the main harness); a final hook-up plugs everything into the trunk. Base commit: fc89c8e.

Files (this track only): rnd/parts/harness_cad.py (new), rnd/harness.py, docs/rnd/harness.md, docs/rnd/harness_build.md (new),
generated docs/rnd/harness_cad.json + docs/rnd/harness_guide.json. Not touched: roll/arm/shoulder/upper/base/covers.py,
rnd/video/*, rnd/electrical.py, rnd/kicad_*, rnd/bom.py.

## Done
- Read the brief, electrical.md, harness.py/md, BUILD_v4.md, web_steps.json, GUIDE_PROGRESS.md.

## Next
1. Harness architecture table (pigtails, connectors, trunks, crossings, labels) in rnd/harness.py.
2. harness_cad.py: routes as swept tubes, connector bodies, ties, service loops; checks (solid, bend, joint sweep).
3. harness_build.md (pre-wire per guide step + final hook-up + tests); harness_guide.json.
4. BOM lines + report.

## Resume
```bash
python -m rnd.video.web_export_cad --parts      # ≈ 6 min: rnd/out/web/*.stl + parts.txt (the CAD the harness is checked against)
python -m rnd.harness                           # architecture tables → docs/rnd/harness.md
python -m rnd.parts.harness_cad                 # routes + checks → docs/rnd/harness_cad.json, harness_guide.json
python -m rnd.check --since fc89c8e             # once at the end
```
