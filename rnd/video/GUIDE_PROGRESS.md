# Web build guide: progress (round 3: interferences, fasteners, wiring)

Working notes for the interactive build guide (published by the lead from the scratchpad `asm_page/` folder). A resumed
session should be able to continue from this file alone.

## Files

| File | What |
|---|---|
| `rnd/video/web_export_cad.py` | Exports today's CAD to `rnd/out/web/` (gitignored): one STL per part + `parts.txt` (robot.build(covers=True), default lift and arm poses), `fasteners.json` (every fastener with a CAD/data position), `frames.json` (each cartridge's stage frame in world coordinates) |
| `rnd/video/web_steps.json` | The guide: 17 steps, 79 sub-steps (captions, fasteners, moves, cameras), cables, findings. Edit this directly. |
| `rnd/video/web_assembly.py` | Builds the page folder: meshes (CAD + fasteners + cable tubes) → `models/sNN.txt` (base64), `steps.json`, `index.html` |
| `rnd/video/web_assembly_page.html` | The page (three.js 0.147.0): sub-step playback, fastener spin, cable growth, reduced-motion button |
| `rnd/video/web_assembly_check.py` | Interference sweep of every animated move; report → `docs/video/assembly_check.md` |

## Resume commands (from the repo root)

```bash
pip install python-fcl manifold3d rtree mapbox-earcut                 # check + capped torso split
python -m rnd.video.web_export_cad                                    # ≈ 6 min: STLs, fasteners.json, frames.json → rnd/out/web/
python rnd/video/web_assembly.py <page folder>                        # e.g. the scratchpad asm_page/ (≈ 14 MB)
python rnd/video/web_assembly_check.py --jobs 4                       # ≈ 10–15 min; writes docs/video/assembly_check.md
python rnd/video/web_assembly_check.py --only 9 --jobs 1              # one step (or --only 9.2 for one sub-step)
```

Page test: serve the folder (`python -m http.server 8765`) and load it in Playwright with the jsDelivr three@0.147.0 URLs
routed to a local `npm install three@0.147.0` (the sandbox can't reach the CDN); index.html is content only, so wrap it
in a doctype/head/body skeleton for local testing.

## Done

- Merged main (W14–W20 CAD), re-exported the CAD (308 parts; tolerance 0.05 mm / 0.2 rad to keep the page ≈ 14 MB).
- Fasteners: 243 from assembly_seq.fasteners, cartridge_m.cap_fasteners, belt_stage.STUB, roll dowels, the V-band clamp;
  drawn as ISO-proportioned screws/nuts/inserts/dowels/clamp, driven in along their axes with a turn.
- Cartridge routes from docs/rnd/assembly_seq.md: pitch and lift come in sideways through the exit slot then 8.5 mm
  axially; elbow and yaw straight along the axis (130–190 mm, no stretch).
- Wiring: two steps (base and lift; torso, head and arms), cables as tubes along simplified routes, connector blocks.
- Base re-ordered so it assembles: pods → belly → electronics → battery → motor cartridges → casters → liners → wheels →
  skirt → deck; shoulder modules before the torso halves (shoulder.py: the half-shells slide on over them).
- Interference check (FCL + signed-distance depth vs the seated overlap), parallel (`--jobs`).

## Interferences (last full run)

| Sub-step | Parts | Status |
|---|---|---|
| 1.2 | belly_* × w*_pod (+0.99 mm) | design finding (zero-clearance cut in covers.base_frame), listed under "findings" |
| 8.3, 8.4 | shoulder roll: see docs/video/assembly_check.md | open |
| 9.2 | yaw stage: see docs/video/assembly_check.md | open |

## Design findings to report

- Battery: docs say it slides out from the back; the rear wheel module blocks that path and the four torque hangers
  overhang the bay by ≈ 2 mm, so it can't go in or out once the motor cartridges are fitted (guide: battery first).
- Belly pan vs wheel pods (above).
- Wheel-well liners: the inner wall has only a shaft hole, so a liner can't go on once the wheel is on the shaft (guide:
  liners before wheels; fine, but worth knowing for service).

## Next

1. Fix the open interferences (8.3, 8.4, 9.2), re-run the full check until only findings remain.
2. Camera views for the ear-screw sub-steps (screws hidden behind the cans at the step's view angle).
3. Screenshots (desktop + phone, mid-motion fastener, wiring), RND_LOG entry, final commit, report.
