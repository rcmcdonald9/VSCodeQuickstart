# Web build guide: progress (round 3: interferences, fasteners, wiring)

Working notes for the interactive build guide (published by the lead from the scratchpad `asm_page/` folder). A resumed
session should be able to continue from this file alone.

## Files

| File | What |
|---|---|
| `rnd/video/web_export_cad.py` | Exports today's CAD to `rnd/out/web/` (gitignored): one STL per part + `parts.txt` (robot.build(covers=True), default lift and arm poses), `fasteners.json` (every fastener with a CAD/data position), `frames.json` (each cartridge's stage frame in world coordinates) |
| `rnd/video/web_steps_build.py` | Builds `web_steps.json` from the round-2 file (`git show 84e56ff:rnd/video/web_steps.json`). Edit this, then rebuild. |
| `rnd/video/web_steps.json` | The guide: 17 steps, 75 sub-steps (captions, fasteners, moves, cameras), cables, design findings |
| `rnd/video/web_assembly.py` | Builds the page folder: meshes (CAD + fasteners + cable tubes) → `models/sNN.txt` (base64), `steps.json`, `index.html` |
| `rnd/video/web_assembly_page.html` | The page (three.js 0.147.0): sub-step playback, fastener spin, cable growth, reduced-motion button |
| `rnd/video/web_assembly_check.py` | Interference sweep of every animated move; report → `docs/video/assembly_check.md` |

## Resume commands (from the repo root)

```bash
pip install python-fcl manifold3d rtree mapbox-earcut                 # check + capped torso / head split
python -m rnd.video.web_export_cad                                    # ≈ 6 min: STLs, fasteners.json, frames.json → rnd/out/web/
git show 84e56ff:rnd/video/web_steps.json > /tmp/steps_base.json
python rnd/video/web_steps_build.py rnd/video/web_steps.json /tmp/steps_base.json
python rnd/video/web_assembly.py <page folder>                        # e.g. the scratchpad asm_page/ (≈ 14 MB)
python rnd/video/web_assembly_check.py --jobs 4 --stream /tmp/check.jsonl    # ≈ 30–45 min; writes docs/video/assembly_check.md
python rnd/video/web_assembly_check.py --only 9,10.2 --jobs 4          # some steps / sub-steps (no report written)
```

Page test: serve the folder (`python -m http.server 8765`) and load it in Playwright with the jsDelivr three@0.147.0 URLs
routed to a local `npm install three@0.147.0` (the sandbox can't reach the CDN); index.html is content only, so wrap it
in a doctype/head/body skeleton for local testing.

## Done

- Merged main (W14–W20 CAD), re-exported the CAD (308 parts; tolerance 0.05 mm / 0.2 rad keeps the page ≈ 14 MB).
- Fasteners: 243 from assembly_seq.fasteners, cartridge_m.cap_fasteners, belt_stage.STUB, roll dowels, the V-band clamp;
  drawn as ISO-proportioned screws/nuts/inserts/dowels/clamp, driven in along their axes with a turn.
- Cartridge routes from docs/rnd/assembly_seq.md: pitch and lift come in sideways through the exit slot then 8.5 mm
  axially; elbow and yaw straight along the axis (130–190 mm, no stretch).
- Wiring: two steps (base and lift; torso, head and arms), cables as tubes along simplified routes, connector blocks.
- Re-ordered so things go in: base (pods → belly → electronics → battery → motor cartridges → casters → liners → wheels →
  skirt → deck); shoulder modules before the torso halves; yaw stage + upper arm built on the bench and mounted as one
  piece (the tie screws need the tube top); roll clock spring after the clevis; torso collars and the belt duct threaded
  on with the mast; mast cap before the head; head shell as two halves round the yoke; covers order.
- Interference check (FCL + signed-distance depth vs the seated overlap), parallel (`--jobs`), streamed (`--stream`).

## Interferences

Full run on 83b4cf6 (2026-11-28): **0 interferences**, 31 design-finding contacts (all listed in `web_steps.json`
"findings" and in `docs/video/assembly_check.md`). Last fixes: yaw cartridge and hood fitted after the stage is
mounted; hood lowered 8 mm behind its seat then slid forward (clears the rear arm); roll output adapter purely axial.

## Design findings (listed in web_steps.json "findings", reported in the check, not hidden)

- Belly pan × wheel-pod plates: zero-clearance cut leaves a ≈ 1 mm lip; the pan can't pass the plates (covers.base_frame).
- Roll motor × roll link: the motor can't slide in from +X as roll.py says (cup / side block and the front blocks).
- Yaw flange × yaw shaft: the flange's hex spigot overlaps the shaft (socket not cut).
- Elbow cassette × upper bone: the cassette's outboard plate catches the bone's bottom opening by ≈ 1–1.8 mm.
- Mast cap: closed sleeve round the head bracket and idler; can't go on once the idler is fitted.
- Battery (resolved by order, still a finding): can't slide out the back (rear wheel module, torque hangers ≈ 2 mm).
- Wheel-well liners: the inner wall has only a shaft hole, so a liner goes on before the wheel (fine, worth knowing).
- Roll front collar and output adapter × roll link: same root cause as the motor (the link's front leaves no axial path).
- Yaw hood / TPU skirt × rear arm (≈ 3 mm) and TPU skirt × yaw can / ferrule (soft part, ≈ 1–2 mm).
- Yaw bottom plate × band: ≈ 0.36 mm line-on-line overlap in the CAD, any direction.
- Lift cover: closed hood round the lift drive (≈ 1.6 mm).

## Next

1. Done: full check at 0, page rebuilt (≈ 14 MB, 18 files), screenshots in the scratchpad `shots3/`.
2. Open (owner/lead): the design findings above; fastener positions not in the CAD (wheel/base/head/mast screws,
   captive and side-fed nuts, roll rear plate, wrist output flange screws); real harness routes for the wiring steps.
