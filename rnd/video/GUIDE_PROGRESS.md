# Web build guide: progress (round 4, guide v4: base fasteners, pre-wiring, findings closed)

Working notes for the interactive build guide (published by the lead from a scratchpad `asm_page/` folder). A resumed
session should be able to continue from this file alone. Owner feedback on v3 (2026-11-28): the base showed no screws;
the wiring was all at the end; the assembly findings need attention. W24a/b/c fixed those in the CAD and data; v4 shows it.

## Files

| File | What |
|---|---|
| `rnd/video/web_export_cad.py` | Exports today's CAD to `rnd/out/web/` (gitignored): one STL per part + `parts.txt`, `fasteners.json` (arm/lift fasteners + W24b `assembly_seq.base_fasteners()`, renamed `fx_base_<group>[_ins\|_nut]_<unit>_NNN`), `frames.json` |
| `rnd/video/web_steps_v4.py` | Builds `web_steps.json` (v4) from the v3 file (`git show 54932aa:rnd/video/web_steps.json`): W24a patch, W24b base steps, W24c hook-ups. Edit this, then rebuild. |
| `rnd/video/web_steps_build.py` | Round 3 builder (v2 → v3), kept for history |
| `rnd/video/web_steps.json` | The guide definition (steps, sub-steps, moves, harness anchors) |
| `rnd/video/web_assembly.py` | Builds the page folder; reads `docs/rnd/harness_guide.json` at build time (pre-wire / plug sub-steps, cable tubes, connectors) |
| `rnd/video/web_assembly_page.html` | The page (three.js 0.147.0) |
| `rnd/video/web_assembly_check.py` | Interference sweep → `docs/video/assembly_check.md` |

## Resume commands (from the repo root)

```bash
pip install python-fcl manifold3d rtree mapbox-earcut
python -m rnd.video.web_export_cad                     # ≈ 8 min: STLs, fasteners.json, frames.json → rnd/out/web/
git show 54932aa:rnd/video/web_steps.json > /tmp/steps_v3.json
python rnd/video/web_steps_v4.py rnd/video/web_steps.json /tmp/steps_v3.json
python rnd/video/web_assembly.py <page folder>         # e.g. <scratchpad>/gv4/asm_page
python rnd/video/web_assembly_check.py --jobs 2 --stream /tmp/check.jsonl   # full sweep, writes docs/video/assembly_check.md
python rnd/video/web_assembly_check.py --only 1,2.3 --jobs 2                # some steps / sub-steps (no report)
```

## Done

- Exporter: base fasteners appended (418 entries: 237 screws + 181 inserts/nuts at the W24b commit), renamed with their
  unit (w0, caster45, skirt0, cradle_l; caster square nuts _o/_i by slot side); the W22a V-band clamp, bundled in the
  ferrule_m solid, is exported as its own part `<side>_roll_vband_clamp` (guide only; split in two halves by web_steps "split").
- web_steps_v4.py: W24a patch; base steps restructured (W24b); findings = []; hook-up steps emptied for the harness.
- web_assembly.py: `prepare()` inserts pre-wire / plug / hook-up sub-steps from harness_guide.json ("hx" anchors = v3
  numbering), fills caption templates from fasteners.json; harness drawn as tubes + ties + label sleeves + connectors +
  sockets; parked connectors (`pk`) ease home at their plug sub-step; one shared geometry per fastener size; no stored
  normals (page computes them): 14.85 MB.
- Page: pk offsets, plug highlight, note_lead, geoms. Renders in Chromium (gv4/tools/shoot.js), no console errors.
- Base check findings fixed: battery tray lips (tray from below), electronics tray screws (set in the tray floor),
  hub can't drop through the pod bridge (cartridge lowered inboard, then slid out along the axis; battery now goes in
  after the cartridges, from below in its tray = the service path), caster bench order + square nuts into side slots,
  clip inserts per skirt quarter, deck inserts.

## Next

1. Re-check 1, 2, 3.3, 3.10, 3.11, 4.4, 7.3, 8.1 (running); then the full check at --jobs 2.
2. 7.3 torso halves × pitch hub: path or CAD?
3. Re-export the parts (≈ 10 min) so the V-band split comes from web_export_cad (quick test used gv4/tools/quick_clamp.py).
4. Page build in <scratchpad>/gv4/asm_page; screenshots desktop + phone.
