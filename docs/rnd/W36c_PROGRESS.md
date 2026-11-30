# W36c progress (base: the W31a two-board safety electronics + the chassis power parts in the base CAD)

Base commit: c720b24 (this worktree's branch)

Brief: replace the 90 × 56 × 45 `power_board` placeholder (PB_PADS / PB_SCREWS) with the W31a pair as specified in
docs/rnd/safety_board_kicad.md "Envelope for the base engineer": the 4-layer power board (L + strip) on belly posts, the
2-layer logic board on 49.4 mm M3 spacers, the J30 → J31 ribbon, the heatsink bars; place and mount the chassis power parts
(K1, F1, R1–R3, R5, R7, TH1) within ≈ 0.3 m of the studs; re-point the base harness routes; keep the battery service path,
the cartridges' radial slide-out and the deck plate / cover. Checks: kicad_fit --check, integration, spacing, assembly_check,
swept, harness_cad, fastener audit, the guide checker (steps 1–4), tip / threshold with a scratch mass override.

## Free volume (fit.npz occupancy, the two boards' volumes added; scratch tools w36c/boxfit.py, bandmap.py)
- Front-left (45° sector) at z 67–98: x 45–175 × y 41–112 is free above the electronics tray (tray top z 66) and beside the w0
  pod; z 99–126 the same but for the az 45 seam lug (from z ≈ 127).
- Left strip (the mirror of the power board's strip): x −56 … 76, y 56–82 (the battery tray's frame ring at y 49–55.5 is only
  3 mm high; the w90 can starts at y 82.3), z 32–98.
- Rear-right cell (225° side of w270): x −112 … −48, y −176 … −112, z 29–149 (64 × 64 × 120).
- Over the battery (z 99–135) is the largest volume but has no support that does not cross the battery's drop path or the board strip.

## Done
- **Board stack** (rnd/parts/base.py, W36c section; `power_parts()` in `module()`; the placeholder `power_board()` box, PB_X/Y/Z,
  PB_PADS, PB_SCREWS are gone):
  - `power_board`: the L + strip slab (PB_OUT, 1.6 mm, underside z 34) with 5 Ø3.2 holes, and its tall parts at the layout's
    positions: C1 Ø30 × 45 (z to 80.6), the 14 lug studs (Ø11 hex base + M5 × 12, PB_STUDS = the spec's J2 … J23), J6's block,
    F4's ATO holder, J24–J27 (JST-VH 2-pin, one column at x 64.4) and J30 (2 × 13 box header at (77, −167.5));
  - `power_board_bar_a` (x 46.6–167.7, y −51.6 … −46.6, z 36–62) and `power_board_bar_q6` (x 27.3–37.8, y −58.6 … −53.6);
  - `power_board_spacer_0…3`: M3 M-F hex 5.5 AF × 49.4 at the 4 stacks (power top z 35.6 → logic underside z 85);
  - `logic_board`: the L slab (z 85–86.6), J13–J18 along its top edge (JST-VH vertical, to z 104), J31 above J30;
  - `power_board_ribbon`: IDC sockets on J30 / J31, the 26-way ribbon up from J30, out under the logic board, up past the leg's
    bottom edge at y −175.4 and back in to J31 from above (≈ 90 mm), fitted after the logic board.
  - Belly (covers.base_frame): 5 printed posts Ø8 (z 28–34, M3 insert) at PB_POSTS (the 4 stacks + the strip's power-only post).
- **Chassis power parts** (all ESTIMATE sizes, no datasheet drawings in hand; every lead ≤ 0.3 m straight to its stud):
  - `power_k1` (ALEV100, 48 × 48 × 58 body on a 64 × 48 flange, 2 × M5 studs on top, coil / aux as flying leads to J13) in the
    rear-right cell, centre (−76, −142), on 2 printed belly bosses (Ø10 × 9, M4 inserts), 2 × M4 × 12. To J4 136 mm, J5 158 mm.
  - `power_bracket` (printed, left strip x −54 … 72, y 56–82, on the belly, 2 × M3 × 8 countersunk from below into its inserts):
    `power_f1` (60 A MIDI holder 58 × 25 × 22 + 2 M5 studs, 2 × M3 into the floor's inserts, bench), `power_r5` (RH-50 on its side,
    its flange on the bracket's 5.7 mm wall, 2 × M3 × 10 into the wall's inserts, bench) and a saddle shelf over R5 for the pack's
    XT90 pair (mating face x 50, z 92; both halves drawn by the harness). F1 → J2 ≈ 155 mm; R5 → J6 ≈ 175 mm.
  - `power_clamp_a` / `_b`: two 6061 angle plates (4 mm web at |v| 36–40 + 24 mm foot) either side of the electronics tray in
    the 45° sector (local u radial 124–218), each on the belly by 2 × M4 × 8 countersunk from below into its tapped foot; the
    NH-50s stand on the webs' outer faces, terminal axis vertical (R1, R2 on A toward w0; R3, R7 on B toward w90; 2 × M3 each into
    the tapped web, bench), TH1 on A's inner face (2 × M3). A relief in the web's foot clears the caster guide's belly ring.
    Clamp leads: R1 → J7 ≈ 175 mm, R7 → J23 ≈ 250 mm (the longest), common → J10 ≈ 190 mm.
  - Tried first and dropped: one horizontal plate over the tray (z 95–99, two tiers of NH-50): it covered the base node's 4 plug
    columns (harness NODE_ROW); the over-battery volume (the largest, z 99–135) has no support off the battery's drop path or
    the board strip; the rear corner cells take only one 70.6 mm NH-50 per face.
- **Fasteners** (base.fasteners(), groups `power_board`, `logic_board`, `k1`, `power_bracket`, `clamp`): 2 csk (PB_SCREWS) out,
  27 screws + 13 inserts in (power-only post M3 × 8 + 5 post inserts; logic 4 × M3 × 6; K1 2 × M4 + 2 inserts; bracket 2 csk + 2,
  F1 2 + 2, R5 2 + 2; clamp 4 × M4 csk (tapped, no insert), 8 × M3 resistors, 2 × M3 TH1); + 4 spacers (fastener_bom line). Loads
  (fastener_loads): all margins ≥ 13× (clamp foot csk in the 3 mm belly, plate + 2 NH-50 × 3 g + 50 N lead pull).
- **Mass** (base.power_masses(), ESTIMATE bought parts, FR4 / Al from the drawn volumes): electronics + chassis power parts
  **1.53 kg** (power board 0.29, logic 0.08, bars 0.05, spacers + ribbon 0.02, K1 0.32, F1 0.06, 5 resistors 0.23, TH1 0.005,
  clamp plates 0.20, XT90 0.03, 10 AWG leads 0.25) vs params `power_board_mass` 0.75 (the A5 v2 estimate had no boards, 3
  resistors, 0.08 for K2 / fuses / leads); centroid (0.0434, −0.0227, 0.0642) m vs (0.095, −0.076, 0.0525). Structure +0.064 kg
  (fasteners +29.7 g, bracket 32 g, posts / bosses 2 g): struct_mass 4.414 → 4.478. **Base 10.191 → 11.035 kg** (≤ 12, D35).
- **R4** (drive.threshold_torque_45, static, scratch override w36c/tipthr.py): 7.560 N·m 1.455× (this tree) → **7.726 N·m 1.424×**.
- **kicad_fit** (scratch w36c/fit_run.py: rnd.kicad_fit's voxeliser on this CAD, the stack's own parts skipped — kicad_fit.SKIP
  knows only the old `power_board` name — output in scratch): logic L z 85–104 free; power L z 34–82 / strip z 34–62 "blocked" by
  39 / 10 columns = the 5 posts' top cell (z 34–36: the board sits on them); from z 36 up both free (0 columns).
- **Harness** (rnd/parts/harness_cad.py base routes): B-RING from J20 / J21 (out under the w270 hanger along the strip, up beside
  the L); B-PLUG from J11 / J12 under the logic board, between the boards to the strip, then as before; B-SOL to J24–J27's column;
  B-BAT to the XT90 saddle on the power bracket (the pack lead leaves the +y face now); B-DOCK over plate A to F1's input stud;
  B-ESB to J15 (S2) on the logic board; owner list: `power_`, `logic_board` → base.py.

## Guide changes needed (web_steps_v4.py; the scratch runner w36c/guide_run.py stands them in, nothing in rnd/video edited)
1. Step 1, sub 4 (electronics tray + power board): `power_board` move also takes `power_board_bar_*` (bench-fitted on the tabs);
   caption: "… then the power board onto its 5 printed posts" (no countersunk screws now); fasteners line: "Power board: the
   strip's M3 × 8 ({fx:base_power_board}); its 4 stack spacers next".
2. Step 1, new sub 5: `power_board_spacer_*` (4 M3 × 49.4 M-F spacers screwed by hand through the board into the post inserts),
   `power_k1` from +z + `fx_base_k1_*` (2 × M4 × 12), the bench-built power bracket (`power_bracket`, `power_f1`, `power_r5`, its
   bench `fx_base_power_bracket_*`) from +z and its 2 countersunk screws from below, the two bench-built clamp plates
   (`power_clamp_*` incl. `_r1/_r2/_r3/_r7/_th1`, bench `fx_base_clamp_*`) from +z and their 4 countersunk M4 from below.
   Step 1 `parts` add: `power_board_bar_*`, `power_board_spacer_*`, `power_k1`, `power_bracket`, `power_f1`, `power_r5`,
   `power_clamp_*`, `fx_base_k1_*`, `fx_base_power_bracket_*`, `fx_base_clamp_*`.
3. Step 3 (Wheels, skirt, chassis plate and deck), new sub right after the base hook-up (before the chassis plate, i.e. new
   index 3): `logic_board` from +z onto the spacers + `fx_base_logic_board_*` (4 × M3 × 6), then `power_board_ribbon` (J30 → J31,
   folded over the leg's edge); step 3 `parts` add `logic_board`, `power_board_ribbon`, `fx_base_logic_board_*`.
4. Hook-up (rnd/harness.py HOOKUP, its owner): split the base hook-up in two: **before the logic board** every stud lug under it
   (J3, J5, J6, J7–J10, J11 / J12, J22) and J24–J27 (B-SOL; ≈ 25 mm over a mated plug), the strip's studs (J2, J4, J20 / J21, J23);
   **after it** the logic headers J13–J18 (B-ESB → J15, K1 coil → J13, TH1 → J17) and J31. B-BAT's park text: "XT90 pair in the
   power bracket's saddle (left strip)"; B-DOCK's mate: F1's input stud; B-RNG's power-board end: J20 / J21 lugs.
5. kicad owner: rnd/kicad_fit.py SKIP should hold the stack's own parts (`power_board*`, `logic_board`) and allow the posts' top
   cell (the board's seat), or `--check` reads them as obstacles.
