# W26a: harness mounting features, fastener audit, fewest fasteners

Track: rnd/parts/roll.py, shoulder.py, arm.py, upper.py, covers.py (non-base functions), rnd/assembly_seq.py (non-base
rows), rnd/fastener_audit.py (new standing check), rnd/check.py (CAD set). Base commit 54932aa. Generated reports:
[harness_cad.json](harness_cad.json) / [harness.md](harness.md) (rnd.harness), [fastener_audit.md](fastener_audit.md).

## 1. Harness mounting features (docs/rnd/harness.md "Mounting features", W24c)

Every feature is cut **along the harness route's own filleted centreline** (rnd/parts/harness_cad.py, sampled every ≈ 4 mm
in the part's frame), with `shoulder.wire_channel`: the D14 arm ribbon (10 × 2.3) in a **12 × 4.4 slot** (0.6 mm round its
check tube), round leads in a **square channel of side 2 r + 1.6** (r = rnd/harness.py bundle_r). Swept circles and fused
cylinders left degenerate faces that would not tessellate (the wedge skirt's field and the STL export need it), so leads
use square sections; every channel's volume is checked against section × length (OCC can drop pieces of a bad fuse).

| File | Part | Feature (harness.md) | As cut | Strength check |
|---|---|---|---|---|
| roll.py | roll_link | internal ribbon channel 12 × 4 (ferrule bore → neck → along the bar) | HX link_ribbon, 12 × 4.4 slot at y 20 through the side block | internal to the R2b side block (x −25 … 23, 88 deep in z): rnd.stiffness roll-link case |
| roll.py | roll_link | (L-ROL crossing, 12.9 mm deep) | HX link_roll_lead: 5.4 square bore from the motor's rear rim through the side block to the ribbon's T | same block; 5.4 in a 61 mm-thick section |
| roll.py | roll_spring_hub | ribbon slot through its disc | 12 × 4.4 slot (the spiral's inner end) | the hub drives only the spiral |
| roll.py | roll_spring_ring | exit window to the −Y side at the bar (y 30, z 0) + encoder lead groove | 10.3 × 4.4 window at roll −90°; the top window removed (inline); the PWM lead's last 8 mm | no load |
| roll.py | yaw_block | ribbon channel 12 × 4 down the +X clevis arm | 10.8 × 4.4 internal slot (0.4 a side of the ribbon), x 54 … 59 in the 14 mm arm (4.8 mm walls) | rnd.stiffness clevis + yaw block case; ≥ 1.5 mm to the nearest of the arm's 8 M5 crush sleeves (y 82, z −30) |
| roll.py | yaw_block | (L-YAW / L-YEN / L-SND to the shoulder node) | 5.4 / 2.4 / 5.4 square channels; a 5.5 × 9.5 inner rib (y 106.5 … 113 under the top plate, x −34 … 42) keeps the +Y wall's section round the yaw lead | rib ≥ 4 mm off the yaw belt's outer strand (y ≤ 102) |
| roll.py | yaw_shaft | side window at the hub level into the Ø16 bore | 10.5 (z) × 3.6 (y) window at +X, z −82 | ±1.8 in y keeps ≥ 1.6 mm to the ±30° tie sleeves (r 11); rnd.joints yaw-tie rows are geometry-independent |
| roll.py | yaw_spring_ring / yaw_band / yaw_plate_bot | ribbon window (+X), band / plate slots | already open: the ring's +X window (x 43.5 … 47.5, CAV_H) and the end wall's 16 × 14.3 foot slot | — |
| roll.py | ferrule_m | pocket for the plug's arm half (Ø24 × 16) | Ø24 × 16 pocket sleeve in the Ø30 bore + 2 keyways (4 × 1.5) for the carrier's snap fingers | the ferrule's flat face and taper unchanged |
| shoulder.py | pitch_hub | pocket for the plug's torso half (Ø24 bore) + ribbon from the side window | the Ø24 bore and 7 × 12 window existed; + 2 keyways at ±Z (90° from the hub-tie sleeves, ≥ 1.2 mm between) | rnd.joints hub-tie rows unchanged |
| shoulder.py | spring_ring | ribbon window at the top (z 46, 11 × 4) | 11 (y, over the cavity) × 4 (x) at the crown | no load |
| shoulder.py | sh_bracket | Ø8 hole for the pitch-encoder lead | **not cut**: L-PEN runs inboard of the inner wall (no crossing); cost rule 1 | — |
| arm.py | upper_bone | ribbon channel on the +Y wall, neck tube → elbow cassette | TRK-Y through the bone flange: a 13 × 6 slot for the 12 × 4.4 ribbon (≤ 8 mm one way; was Ø16); 12 × 4.4 slot through the housing top and down the +Y slab's inner face (z −95 … −146, 4.4 of its 6.2 mm) to a 12 × 6 window into the cassette; ELB 9 × 4 / EEN 2.6 grooves under the top. The cassette pin's slot block (and plate B's tab) moved to x 17 (SLOT_X) to keep its seat whole | rnd.stiffness elbow-housing case (≤ 6 mm total) |
| arm.py | cf_neck | slot at its bottom end | 12 × 4.4 notch at +Y | bonded length unchanged above z −76 |
| arm.py | forearm | ribbon channel into / out of the CF tube | 12 × 4.4 at both ends; 5.4 hole for the DM-J4310 lead through the wrist housing's rear wall; 2 dog pockets for the cassette hub; 2 Ø2 locating pins for the CSI bridge (VHB) | hub disc 22 thick, pockets 4 deep at ±X (pinch slot at +Z) |
| arm.py | **elbow clock-spring cassette** (new) | annulus r 35 … 52 × 17.5 | e_spring_ring (static, VHB on the housing's +Y face, located on the elbow sleeve) + e_spring_hub (tube + lid, dogs into the forearm, captured; drawn in the forearm entry). Cavity 18.3 mm | 5.9 mm constant static ↔ forearm gap (planes normal to the elbow axis) |
| covers.py | spine_pod | side walls to \|y\| 63, floor slots 32 × 6 at y ±(55 … 61), duct hole +4, clips | as stated; 2 ribbon guides per side wall | — |
| covers.py | collar_top, pod floor | duct hole: −y +4 mm (head lead's fixed leg), **+y +14 mm** (to y 23) for the umbilical's fold (z 660 … 672, y 8.1 … 20.1) and fixed leg (y 20.1), which the top collar and the pod floor pass at lift < 0.72 m | DUCT_HOLE_DY (4, 14) + FOLD_WELL: the +y part is walled off from the pod interior (a 2.2 mm +y wall at y 23 from the rear wall to x −115.6, and a +x wall from y 2, just above the clamp slot, to it; floor to top collar, ≈ 22 cm³). The bottom collar does not reach the duct (x ≥ −115) | harness_cad: U-UMB × collar_top / spine_pod clear; pinch lift: inside the well the probe meets only the static duct face (17 mm, constant: a shear point, listed); the pod interior stays behind ≤ 8 mm |
| covers.py | belt_duct | fold former at z 660 | **not fitted** (the fold is taped on the duct face; its radius is the ribbon's own); fold_former() kept for reference | — |
| covers.py | mast_cap_r | floor opening (−y) + 24 × 6 top slot | 28 × 6 floor slot (a 13 mm opening let the Ø12 probe reach the belt idler), 24 × 6 top slot, the path channel | pinch exposure |
| upper.py | lift_cover | rear pocket for the lift pigtail's bend | a raised duct (2.2 mm wall round a 6.3 channel) along the lead, outside the cover | no load |
| covers.py | cover_yaw | 8 mm raised boss over the rear-cap hole | a raised duct along L-YAW (2.2 mm round a 5.4 channel), outboard of the hood | ≥ 3 mm to the rear arm and the static parts |
| covers.py | cover_wrist_f/r | 3 mm relief over the J4310 rear and the CSI bridge | 28 × 62 pocket stepped out 3.2 mm in the back wall; the forearm's channel cut through | — |
| upper.py | **hub tray** (new) | ≈ 58 × 96 × 70 between the pitch cans | printed with the e-tray as one electronics deck (x −14 … 111): 2.5 mm floor at lift − 40, open ±y edges for the trunks, back flange 2 × M3 on the carriage, 4 posts for the AI bay | ≥ 2 mm to the pitch cans after their 8.5 mm swap move |
| upper.py | torso_shell | 2 × 12 × 30 back-wall slots | y ±(44 … 56), z lift − 40 … − 10 (+y to − 2 for T-PWL) | inside the spine pod |
| upper.py | yoke | cable bore along the neck bar + entry at the riser | 13 × 4.4 slot along H-NECK (bar keeps 8.5 a side, 9.8 above / below) | — |
| upper.py | head_pivot_stub | side exit 12 mm inboard of the flange | 13 × 4.4 window | passive pivot (head ≈ 1 kg) |

**harness_cad:** see the RND_LOG entry / the report (static fails into the track's files 0; the base's B-RING × deck and
B-LDR × w0_pod are new since W24b's base CAD and go to the base owner).

## 2. Fastener audit

`python -m rnd.fastener_audit` → [fastener_audit.md](fastener_audit.md): contacts (FCL on the meshes, < 0.5 mm), the
module files' JOINTS tables, the audit's reading of base.py / hand.py, and a held-to-ground check (union-find over the
declared joints). Structural gaps found and fixed in the track's files:

- **The shoulder pitch modules were attached to nothing** (the bracket touched only the torso's 2 mm half-shell; rnd/fea.py
  carriage_case already said so). Now a **shoulder tie** printed with the bracket body reaches the carriage's side face
  (2 × M5 down into its top end + a lip under its foot), as the bracket FEA's fixed region assumed.
- **The torso half-shells had no fixing**: 2 × M4 each into the ties' bosses.
- **The e-tray (Pi, DC-DC) floated**: it is now the electronics deck with the hub tray, 2 × M3 on the carriage; the AI bay
  sits on its 4 posts.
- **The head bracket stood on the mast's end**: 20 mm sleeve + 1 × M5 into a rivet nut.
- **The belt duct's "M3 into the mast's rear face" could not exist** (the carriage and the pod ride between them): its top is
  clamped in the mast cap halves' floor notches, its foot located in the lift cover's chimney.
- Declared with their real joints (bearings, bonds, captures, the D26 cartridge rows) everything else; parts whose joint
  is specified but not drawn are marked "(not drawn)" in the JOINTS text.

Base and hand gaps (owners): see fastener_audit.md "Gaps" and "Parts not held".

## 3. Fewest fasteners (D33)

Table "Fastener count" in fastener_audit.md (before / after per module, per joint with margin and tool access).

## 4. Guide v4 items (coordinator, after W26b)

- **Pitch spring ring × torso front corner** (47.8 mm³ a side, x 103.8 … 106.5, |y| 174.5 … 177): the ring (static, on the
  bracket's outer wall, r 46.5) ran into the shell's rounded front corner just inboard of the shoulder port, which started at
  |y| 177. The port's Ø100 now starts at |y| 172 (upper.PORT_Y_IN): ring ↔ shell 2.6 mm (static ≥ 1). Ring, shroud and
  detach plate unchanged, so the port gap at the shroud (4.9 mm) and the clamp's fit (W22a) stay.
- **V-band clamp** is its own CAD part: roll.module_inline "vband_clamp" → robot name **`<side>_roll_vband_clamp`** (the name
  web_export_cad's split used), listed right after `ferrule_m`; `ferrule_m` is now the ferrule alone (with its plug pocket).
  web_export_cad._split_detach_clamp can go (it prints "not ferrule + clamp any more" and passes the parts through).
  rnd/parts/collision.py keeps the clamp in the ferrule hull; rnd/spacing.py MATE ("ferrule_m", "vband_clamp").

## 5. Wrist-pitch clock-spring cassette (coordinator, after W25b)

`hand.wp_cassette_cup()` (static cup r 29.5 … 47.5, y 31 … 55) cannot be placed as drawn: its inner wall is inside the
can (r 31.2), and its span holds the wrist cartridge's only joint (can flange r 31 … 40 at y 39 … 43 on the forearm rim
r 31.5 … 40 at y 43 … 48, 6 × M3) and the wrist boot (r 42 … 44.2). Cutting the flange would remove that joint. Instead the
cassette sits **behind the rim, round the forearm's wrist housing, inside out** (arm.WRIST_CASS):

- static side printed with the forearm: the housing tube thickened to an inner wall r 34.2 (y 49.5 … 73.5), a front ring
  r 40.5 … 49 on the rim's back face, a back flange r 34.2 … 49 (y 73.5 … 75) with the ribbon's slot toward the bridge;
- rotating side: a drum r 50 … 51.5 from the hand's rotating face (hand.wp_cassette_face, y 29.5 … 31; bonded by its
  front ring r 46 … 51.5) to y 76.5, drawn in the palm's entry; 1 mm off the static rings at every wrist angle;
- cavity r 34.2 … 50 × 24: a 1.3 m, 22.8 × 1.3 ribbon packs ≈ 1.1 turns theoretical (≈ 320° packed) vs 264° needed
  (r 31 … 46 gave 316°); rnd/harness.py's capacity row should be updated to these radii (harness owner);
- the 6 flange screws stay at r 36, heads at y 39 behind the hand, now **M3 × 10** (tips end at y 49, 0.5 mm short of the
  cavity); the nuts' pockets open into the front ring's bore (recessed 1.5 mm);
- the wrist boot (covers) is a plain tube r 53.5 … 55.7 from y 31 (2 mm round the drum), back wall and bridge relief as
  before, split bosses behind the drum under the axis.

For the hand owner: the face's window and the ribbon's outer-end clamp should sit at r ≈ 48 (was the cup's r 46);
`wp_cassette_cup()` can go.

## 6. Mass, pinch grouping, stop pin, umbilical fold (coordinator, round 5)

**CAD masses in params** (rnd/params.py `W26A_DM`, per arm unless noted, volumes × 1.27 g/cm³, PETG-CF tie × 0.8):
upper arm +16.4 g (elbow cassette ring 18.1 cm³ − lead channels 5.2), forearm +35.1 g (cassette hub 10.0, wrist cassette
static rings / channels 6.7, bigger boot 11.0 cm³), hand +20.9 g (wrist cassette drum 16.5 cm³), pitch module +104 g
(shoulder tie 102.8 cm³), torso +72 g (hub-tray deck 34.7 + fold-well walls 22.4 cm³), head +54 g (mast sleeve 42.4),
roll / yaw stages +1 / −2 g. The arm covers are otherwise in no mass term (flag for the mass owner).

| Check | Before W26a | W26a | Note |
|---|---|---|---|
| R2 whole workspace, rated / 95th pct | 1.505× | **1.482× ❌** | the hand (−0.73 × 10⁻³ per g) and forearm (−0.22 × 10⁻³ per g) adds cost 0.023; trimmed already: drum 1.0 mm, flanges 1.2, the housing tube as the inner wall, elbow cassette walls 1.2 (upper-arm mass has no R2 sensitivity). Taking the whole drum off would give 1.497: the W26a parts alone cannot close it |
| R2 peak / worst pose | 2.45× | 2.39× ✅ | |
| R2 spec load (planar) | 1.78× | 1.73× ✅ | |
| R2c / R2d | 0.67× ❌ / 0.63 ❌ | 0.67× / 0.62 (both pre-existing fails, D20 on hold) | |
| R3 upper core / arm | 8.9 / 5.1 kg | 9.3 / 5.1 kg ✅ | |
| R4 15 mm threshold peak | 1.50× | 1.502× ✅ | 1.499 before the tie's side-plate windows (2 per plate, ribs ≥ 5 mm: −36.8 cm³ a tie) |
| R5 lift | 1.69× | 1.65× ✅ | |
| A10 tip | 16/16, 37 mm | 16/16, 42 mm ✅ | |
| stow | — | 554 mm ✅ (≤ 570) | |
| R2b stiffness (raw) | 5.6 mm | 5.9 mm ✅ (≤ 6) | |

**Pinch grouping.** `rnd/pinch.py RIGID_GROUPS = {"roll_vband_clamp": "roll_ferrule_m"}`: a gap row names the clamped
pair once (the clamp is its own CAD entry for the guide, W22a drew it with the ferrule as one solid). No tolerance changed.

**Stop-pin row (still 1 of the 5; traced, not fixed).** The cell pinch measures is l_arm_upper_bone (120 … 140, 280 … 300,
640 … 660 at the reference pose; cells are floor-indexed). Dense samples of it, in the arm frame: r 20 … 36, z −36 … −12:
the CF-neck sleeve (r 20 … 23) and the bone-tie columns (r 24 … 31). Below the neck cup's floor (z < −16) they are outside
surfaces a probe can reach, ≥ 17.7 mm from the bottom yaw plate. Above it (z −12, inside the closed neck cup under the bone's
flange) the column tops are 14.9 mm from the plate, through the flange and the yaw flange (constant over yaw; pinch's
0.35 /mm² samples read 16.3), and the stop pin's lower end passes them at 14.3 mm at yaw ≈ 115° (pinch 14.6). pinch takes a
cell's gap as the minimum over all its samples but its reach flag as "any sample reachable", so the unreachable inside
surface's 0.6 mm (sampled 1.7 mm) variation is counted with the outside surfaces' flag. Geometry cannot fix this cheaply:
the pin's end needs +2 mm of distance (it engages the flange slot 3.2 mm), and filling the cup is +52 g on the arms, which
R4 has no room for. Proposal for the pinch owner: take the gap over the cell's reachable samples only. W26a's TRK-Y bore
through the bone flange is now a 13 × 6 slot (≤ 8 one way) anyway; it was not the probe's path.

**Umbilical fold.** The fold (z 660 … 672, y 8.1 … 20.1) and the fixed leg (y 20.1) are passed by the top collar (lift
< 0.555 m) and the pod floor (lift < 0.722 m); the bottom collar does not reach the duct (x ≥ −115). The duct hole is +14 mm
on +y (to y 23) and the pod walls that part of the passage off as a well (FOLD_WELL, §1 table): harness_cad U-UMB ×
collar_top / spine_pod clear (sweep 0 hard, 0 soft).

## 7. Changed by W33b (guide v5 harness interferences; docs/rnd/W33b_PROGRESS.md)

- upper.py lift_cover: the rear tunnel round the lift pigtail is now an open-bottom duct along the new lead path (behind the
  can, outboard of its −Y lug) plus a plug pocket on the −Y side (LIFT_LEAD, LIFT_PLUG); torso_shell: the e-stop's Ø22.3
  panel hole (ESTOP); yoke: a Ø8 hole in the cross-tube's top for the head lead's TTL branch (TTL_HOLE).
- covers.py spine_pod: stands on the back wall's face (it ran 2 mm into it); floor open forward of the duct passage
  (POD_MOUTH) and of the ribbon slots; fold well's +x wall from y 9 (FOLD_WELL y0, was 2); rear ribbon clips only.
  cover_yaw: the lead boss stops over the yaw block's raised +Y wall (YAW_BOSS_KEEPOUT).
- The hub board is flat on the tray floor, every lead plugging down (rnd/parts/harness_cad.py HUB_SITE), not on edge at y 0.
