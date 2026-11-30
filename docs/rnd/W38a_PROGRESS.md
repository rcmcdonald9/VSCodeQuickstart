# W38a progress (base: the guide's base steps 1–4 to 0 interferences with the W36c board stack)

Base commit: e206d0f (this worktree's branch). Scratch: /tmp/claude-0/-home-user-VSCodeQuickstart/61a963f1-4a40-5b98-b071-fa4ecbb7fbcc/scratchpad/w38a/
(slide.py / slide2.py: a cartridge's drop / L-path swept against the step-2 base; clash.py; ed_*.py: the edits).

## 1. Strip × w270 cartridge slide: what the slide really needs (finding)
- **Hub / shaft engagement: 0 mm.** The hub boss (Ø48, to world r 148) butts on the shaft's inner end (r 148): a face joint, no
  spigot; the 2 × M4 × 55 ties locate and clamp it. So no engagement depth sets the slide.
- **What does: the pod's top bridge** (r 128 … 175, z 137–149, inboard over the hub to carry the inner deck-bolt pair at r 133).
  Straight down at the seat the hub hits it (10 500 mm³ at 60 mm up, slide 0–3 mm); the hub boss must be ≥ 20 mm inboard
  (22 with 2 mm play) while any of it is above z 137.
- **Straight slide vs the board strip:** a straight drop at ≥ 5 mm inboard already puts the w270 can into the power board
  (42 mm³ at 5, 2 570 + 3 460 mm³ at 32): no straight slide both clears the bridge and the strip.
- **The real path (L), no strip cut-back needed:** down 22 mm inboard to 24 mm above the seat (hub top z 135.2 < 137), out
  22 mm, down the last 24 mm onto the seat. While it is over the strip the can's underside is at z 56.9, 3.3 mm over the strip's
  stud tips (z 53.6; Q6's bar and F4 are inboard of the can's floor at y −60.3). Swept (slide2.py, 4 mm / 1 mm / 2 mm steps)
  against the whole step-2 base incl. the board stack: w270 and w90 clear; w0 / w180 meet only the battery, which goes in after
  them (2.3). Service: the same path reversed (deck off, hanger M5s out; the shaft can stay). Set in web_steps_v4.py (step 2.2,
  all four cartridges) and assembly_seq.BASE_GUIDE_CHANGES.
- Kicad owner: no strip change needed for the slide.

## 2. Power bracket → the rear-left cell
- `power_bracket` (base.py BRACKET / F1 / R5): x −105 … −46, y 115–176 (between the w90 pod / can |x| ≤ 43.3, the left ballast
  cradle y ≤ 108, the 135° caster guide, the w90 liner): F1 along y on the 6 mm floor (input stud y 128.5, output y 162.5), R5
  standing on a 6 mm wall along the +x side (terminal axis vertical, z 39–110). 2 × M3 csk from below (as before); bench F1 / R5
  screws are now group `bracket_bench`. Clash 0 against every base part.
- R5 → J6: 0.29 m straight (≤ 0.3 m); F1 → J2 ≈ 0.25 m.
- **XT90 pair off the bracket:** flat on the battery tray's +y wall beside the pack's +y face (mating face x −14, y 58, z 55, over the tray wall's top z 48):
  the pack half plugs toward −x, its finger room runs +x to x 80 (clear of the w0 can, the tray, the cradle); battery service
  unplugs it right at the bay's edge. Chassis half → F1 (+) and J3 (−), 10 AWG, not drawn.
- Clamp plates (item 3): everything 4 mm outward (u 128–222, R1 / R3 at 149.4, R2 / R7 at 198.6, TH1 u 134): the R1 / R3 corner
  and the foot's inner corner were under the w0 / w90 pod bridge on the way down (0.76 mm); now 2.5 mm outside it.

## 3. Base routes (harness_cad.py)
- B-RING: lugs on J20 / J21 fitted from inboard and above (first segment up, +x, +y): straight up, the finger met the w270
  hanger; then up inboard of the hanger and over B-PLUG / B-SOL to the ring start along its tangent.
- B-PLUG 2 mm higher between the boards (z 76–78), its riser at x 29–31; B-SOL in the corridor's +x lane and under B-PLUG
  between the boards (z 62–64).
- B-BAT: battery +y face → the XT90 pair over the tray's +y wall. B-DOCK: over the w90 can (z 126–130, outboard of its hanger) down to
  F1's input stud in the rear-left cell.

## 4. Guide (web_steps_v4.py → web_steps.json) and rnd/harness.py
- Step 1.1 + the board posts' and K1 bosses' inserts; 1.4 caption (posts, spacers, M3 × 8); new 1.5: K1, bracket, clamp plates.
- Step 2.2: the L path.
- Step 3: the logic-board sub takes hx 3 (the hook-up's anchor, so the hook-up comes before it), the chassis plate is hx 30;
  ribbon drawn as two pieces (base.ribbon: `power_board_ribbon` on J30 before the board, `power_board_ribbon_top` folded onto
  J31 after); B-ESB (J15) is plugged before hx 30 (harness.plug_at). HOOKUP text: lugs / plugs under the board first.
- harness.py text: B-BAT park, B-DOCK mate, B-RNG ends.

## 5. Owner chores
- spacing.MATE: the 3 board pairs. fastener_audit.BASE_JOINTS: the W36c pairs (+ the ribbon's two pieces). kicad_fit.SKIP:
  `power_board*` (prefix), `logic_board`.

## Checks (this branch, 3cfa4c1 + audit / spacing outputs)
- Guide checker `web_assembly_check.py --only 1,2,3,4 --jobs 2` (parts exported by harness_cad's `web_export_cad --parts` on
  this CAD, then `--fasteners`): **0 interferences** (54 → 8 → 1 → 0 over 4 passes; the last ones: B-W270's drop end parked
  into its hanger, the B-RING lug "mate" 0.3 mm into J21's stud base, the BMS finger probe on the parked XT90, B-ESB × B-SOL).
- `rnd.parts.harness_cad`: **0 through a solid / 0 bend / 0 sweep hard**, 0 feature crossings.
- `rnd.fastener_audit`: 0 base pairs without a joint (the 20 open pairs are all hand); power_clamp_a/b × liner 0.46 mm abut (as W36c).
- `rnd.spacing`: 0 under the hard limit; base under target only caster315_guide × power_board / logic_board 0.96 mm (the
  W31a outline vs the caster tube: kicad owner's spec, as W36c).
- `rnd.kicad_fit --check` (SKIP now holds the stack): logic L **free**; power L / strip **BLOCKED by 39 / 10 columns = the 5
  printed posts' top cell** (z 34: the board's seat). For the kicad owner: `check_boards` should start the band above the seat
  (or skip the post columns); W38a may only touch SKIP. (Outputs fit.json / fit.npz not committed.)
- `rnd.check --since e206d0f` (once): all 8 pass — harness, harness_cad, assembly_seq (base tool access 178/178), spacing,
  integration, assembly_check, swept, fastener_audit (1242 s).

## Masses (for params, the lead's)
- Electronics + chassis power parts unchanged **1.53 kg**; centroid (0.0434, −0.0227, 0.0642) → **(0.0348, −0.0189, 0.0634) m**
  (bracket + F1 + R5 to the rear-left cell, XT90 pair beside the pack, clamp plates 4 mm out).
- Printed power bracket 32 → 32.6 g (structure, ≈ +0.6 g); fastener count unchanged (the bench screws regrouped as
  `bracket_bench` / `clamp_bench`). No params edit here.

## Open / for others
- kicad owner: check_boards' post-seat cell (above); the strip needs no cut-back for the cartridge slide.
- Electrical owner: the dock lead's entry at F1's input stud is still a W36c ESTIMATE.
- Service note: the w270 cartridge's service path (reverse L) passes 3.3 mm over the strip's stud tips, but B-RING's lead off the
  J20 / J21 lugs rises through the slid-in can's place (y > −60, z 57–86): for a w270 swap the two lugs come off first (finger
  room from inboard, as fitted), and B-PLUG / B-SOL in the corridor are pushed aside. The guide (assembly) is not affected: the
  leads go in after the cartridges.
