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

- Exporter: base fasteners appended (418 entries: 237 screws + 181 inserts/nuts at the W24b commit).

## Next

1. web_steps_v4.py: W24a patch; base steps 1–5 per docs/rnd/base_fasteners.md "Build guide changes"; findings → [].
2. web_assembly.py: harness pre-wire / plug sub-steps from harness_guide.json; caption counts from fasteners.json.
3. Page: parked connectors (offset until their plug sub-step), cable/connector colours.
4. Fix 8.1 ferrule × pitch hub and 7.2 torso halves × pitch hub paths (or report as CAD).
5. Full check at --jobs 2; page build; Playwright screenshots desktop + phone.
