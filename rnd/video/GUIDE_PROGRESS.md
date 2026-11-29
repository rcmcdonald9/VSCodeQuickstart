# Web build guide: progress (round 5, guide v5: current CAD + harness swept as assembly parts)

## v5 (in progress, 2026-11-29) — read this first

Goal (coordinator brief + owner feedback on v4): rebuild the guide on the CAD after W25b (rack1 gripper), W25d (base
fastener cut), W29a/b, W30a (chassis plate `deck_plate`), W26a (harness features, D33, new parts). **Main goal (owner):
the harness must be collision-checked like the CAD parts**: every cable segment, connector, tie and spiral a part with its
own install path; pre-wire motion vs everything built; installed harness an obstacle both ways; each plug approach a path
plus a Ø20 × ≥ 30 mm finger/tool probe; no allowances. Then fix the sequence until 0 interferences / 0 findings.
Page → <scratchpad>/gv5/asm_page (not published: the lead publishes). Don't edit CAD/params/sw/electrical/bom; harness.py,
parts/harness_cad.py, docs/rnd/harness_build.md, harness_guide.json are allowed (part changes → list for owners).
W31b may add a w0 arm to `deck_plate`: step 3 moves `deck_plate*`, so a re-export picks it up.

### v5 done
- web_export_cad: `_split_detach_clamp` gone (the clamp is its own CAD part); loops over hand.gripper_fasteners()
  (keys grip_*) and assembly_seq.w26a_fasteners() (sh_tie, head_bracket, edeck); wrist flange M3 × 10 (W26a). Fresh
  export: 329 parts, 556 fasteners (base 153 screws + 111 inserts/nuts).
- web_steps_v4.py base steps: W25d names fixed (no standoffs / liner / skirt screws, electronics inserts move with the
  belly, rim inserts with the skirt), base_coupling_ins gone, W30a chassis plate sub-step (hx 3, so the base hook-up
  and its plugs come before it) before the deck, coupling M5 × 50 into the plate.
- v5 section in web_steps_v4.py: shoulder tie M5, e-deck M3, torso halves 2 × M4 text, V-band/plug-carrier caption,
  yaw hood / bone cap / mast cap D33 texts, elbow clock-spring ring sub-step (12.1), wrist cassette captions, rack1
  gripper in 4 sub-steps (carriage on the bench; rack + plate onto the spindle; carriage + rods + set screws; pads, hook,
  ToF, camera), head bracket M5 (5.7), covers' D33 list.
- web_assembly: fastener kinds "set" and "pin"; clock-spring spirals (harness_guide.json "spirals" now carry their
  centreline, from harness_cad.spiral_points) drawn as harness pieces riding their cassette part ("spiral_with").
- harness_cad re-run on the fresh export: 0 through solids, 0 bend fails, sweep 0 hard / 0 soft.
- Checker v5 (web_assembly_check.py): global timeline (parked connectors = a park move until the plug), harness pieces
  swept when laid / plugged and as obstacles, no allowance for harness pairs, pieces of one harness object skipped,
  finger probe Ø20 × (park + 30) per plug vs rigid pieces. Page builds: 1173 parts, 15 MB.

- **Checker baseline with the harness swept** (v4 harness data, v5 CAD, scratchpad gv5/baseline_before.md / full0.json):
  **1240 interferences: 77 CAD × CAD, 946 involving a harness piece, 217 finger / tool access** (284 harness pieces, 61 plugs).
  Root causes found: (1) harness.guide_export put each connector body PAST its route's end, i.e. into whatever the route
  ends against (boards, blocks, panels): the owner's "connector goes way into the panel body"; (2) many leads ending on
  one point (4 cliff leads, 6 power-board leads, the hub-tray ends); (3) ties drawn at polyline corners, off the filleted
  lead; (4) trunk runs drawn as one chord across each clock spring; (5) spirals' cassette positions stale (pitch, elbow,
  wrist after W26a); (6) the guide drew the pitch output (shaft, hub, crank) at pitch 0, unlike the arm beyond it.
- Fixes (harness.py / harness_cad.py / web_assembly.py): connector body ends at its route end (DETACH / PLUGUP keep their
  pockets); base harness re-laid (power-board header row y −58 + flat XT90, base-node GH5 row, BMS drop θ 0°, lidar tail on
  the plug's +x face, lift drop clear of the cradle, cliff lanes); hub board on the hub tray (y = 0, both faces, 2 columns ×
  5 rows); ties on the lead; trunk runs split at springs; SPRINGS pitch / elbow / wrist cavities from the W26a CAD; pitch
  output turned to the pose in the guide (tie nuts placed on the pivot). harness_cad stays 0 through solids / 0 bend /
  sweep 0 hard 0 soft. Static harness contacts (scratchpad hstatic.py, final state): 573 → 287 (base 194 → 0, torso
  → 3); the rest is in the arms (shoulder node in the yaw band, roll drop, elbow node, wrist drop, hand).
- Sequence: cliff leads pre-wired after the e-tray (harness.py sub 1 → 2); upper torso collar + top bracket moved from 5.6/5.7
  to torso 7.4/7.5 (the collar covered the shoulder ties' M5 heads); chassis plate sub-step hx 3 so the base hook-up and its
  plugs come before it; gripper carriage staged 240 mm below (clear of the plate's path).
- Checker: `--report-from <json>` re-splits a saved run against the current findings (no re-sweep).

- Check #2 (scratchpad gv5/full1.*, state of commit 480e3f3): **682 interferences (25 CAD × CAD, 515 harness, 142 finger)**,
  down from 1240. Then: wheel leads / base node / cliff leads / plug bundle laid after the wheel cartridges; the pitch
  ribbon's hub run after the hub; hub-board leads (umbilical, torso runs, PIT, PEN, pawl) after the e-deck; EEN after the
  elbow cartridge; wrist spiral rides the forearm (wound into its open cassette before the hand's drum); roll spiral r_in 23;
  lift XT30 on the deck top at the drop's hole (hook-up text); BMS drop θ −40°; H-NECK after the head halves; pads from
  the jaw side; cliff GH5 sites ≥ 15 mm apart.
- Findings list stays EMPTY (rule 7a): what needs a part / node change is reported as interferences, grouped by owner.

- Later sequence fixes: power-board header row 16 mm apart, XT90 in its lid saddle (z 86), cliff 4 lane clear of the
  parked plug half, light-ring lead's exit trimmed (skip 4), rack1 carriage up further in then rolled out over the garage
  floor (12.10: 0), shoulder ribbon laid after the roll motor and front collar.
- **Final check (docs/video/assembly_check.md; full run at 85e2875 + steps 1–5, 8, 12 re-swept and merged):
  516 interferences (7 CAD × CAD, 379 harness, 130 finger), findings list empty** — from 1240 on the v4 harness data.
  By cluster: hand 167 (leads in uncut W25b grooves, crowded TOF/TAC/CAM/GRP lanes), yaw-stage shoulder node 152 (YAW /
  YEN / SND connectors have no room in the yaw band's 5–6 mm gap), elbow node 77 (ELB / EEN in the neck tube), hub board
  31 (finger room: 27 mm between the board's faces and the pitch cans < park + 30), wrist drop 24, roll drop 18, covers
  sliding over laid leads 17, base 11 (finger room at 3 drops + the plug half; BMS × lidar lead 0.8), head 8, yaw hood
  path 5 (CAD), spine pod × belt / duct 2 (CAD), detach plug × tie nuts 2, spirals 2.
- Page gv5/asm_page: 15.5 MB, 17 steps / 118 sub-steps, 423 screws/dowels/pins + 133 inserts/nuts (base 153 + 111),
  harness 55 leads, 12 trunks, 65 connectors, 305 ties, 12 spirals; renders desk + phone, no console errors.

### v5 next (owners / lead)
1. Lead: publish gv5/asm_page when satisfied (not at 0 / 0: see clusters above).
2. Part / node changes the harness needs (owners): see the hand-back report and assembly_check.md; then re-export, rerun
   harness_cad, rebuild, re-sweep. Hub board: proposal = connectors plugging DOWN into a floor-level board on a 20 mm grid.
3. If W31b lands (deck_plate w0 arm): re-export; step 3 moves `deck_plate*`, nothing else to edit.

### v5 resume
```bash
python -m rnd.video.web_export_cad                     # fresh STLs + fasteners.json → rnd/out/web/
git show 54932aa:rnd/video/web_steps.json > /tmp/steps_v3.json
python rnd/video/web_steps_v4.py rnd/video/web_steps.json /tmp/steps_v3.json
python rnd/video/web_assembly.py <scratchpad>/gv5/asm_page
python -m rnd.parts.harness_cad                        # after a harness.py / harness_cad.py change: harness_guide.json
python rnd/video/web_assembly_check.py --jobs 2 --stream /tmp/check.jsonl   # full sweep incl. harness → docs/video/assembly_check.md
python rnd/video/web_assembly_check.py --only 1,3.5 --jobs 2 --json /tmp/c.json   # some steps / sub-steps
```

---

## Round 4 (guide v4: base fasteners, pre-wiring, findings closed)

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

- Re-export done (314 parts incl. the two vband clamps). Base steps 1–5 check at 0. 8.1 at 0 (clamp halves close 6 mm
  from inside the torso's dish). 7.3: the hub-flange contact is a path problem (halves 1.3 mm forward, then settle);
  the remaining torso × spring-ring contact (0.34 mm) is a CAD overlap in the seated model (47.8 mm³ a side): reported.
- Page: <scratchpad>/gv4/asm_page, 14.85 MB, 17 steps / 119 sub-steps.

- Full check (2026-11-29, --jobs 2, 21 min): **1 interference, 0 findings** (findings list empty): 7.3 torso_shell_l ×
  l_sh_bracket_wall_spring_ring +0.34 mm, a seated CAD overlap (see above). docs/video/assembly_check.md committed.
- Page <scratchpad>/gv4/asm_page (14.85 MB: index.html, steps.json, models/s01–s16.txt); renders in Chromium at
  1440 × 900 and 390 × 844, no console errors, no horizontal scroll; shots in <scratchpad>/gv4/shots/{desk,phone}.
  Shoot: `cd <scratchpad>/gv4/tools && NODE_PATH=$(npm root -g) node shoot.js ../asm_page ../shots/desk 1440 900 0 0 s03_6:#step-3-6:50`

## Next (owners / lead)

1. Lead: publish <scratchpad>/gv4/asm_page.
2. Re-export + rebuild after each CAD merge (hand W23a, W25d fastener count, W24c harness features): no step edits needed
   unless a part is renamed; the counts in the texts follow fasteners.json, the harness follows harness_guide.json.
3. Open for owners: spring-ring × torso overlap (7.3), ferrule_m bundles the V-band, base_electronics solid with its
   screws inside, B-BLT plug listed before its pre-wire, the 40 W24c harness features (cables cross solids until cut).
