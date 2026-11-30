# W39a progress (hand: the fastener audit's 20 hand gaps; kicad_fit --check: the power board's own post seats)

Base commit: 0ca5f90 (this worktree's branch). Scratch: /tmp/claude-0/-home-user-VSCodeQuickstart/61a963f1-4a40-5b98-b071-fa4ecbb7fbcc/scratchpad/

## 1. Hand gaps (rnd/fastener_audit.py HAND_JOINTS)
Base: 354 pairs, 20 hand pairs without a joint, 15 hand parts not held (+ cam_lever, plug: base, not this track).

| Pair | Kind | What holds it | Source |
|---|---|---|---|
| grip_base × grip_rack | screw | 3 × M3 × 8 from the plate top into rack inserts | drawn (fasteners) |
| grip_base × grip_rod_0/1 | screw | 2 × M2.5 × 4 cup set screws (one per rod) + blind press seats in the end block | drawn |
| grip_rod_0/1 × jaw_moving | slide | carriage bores on the rods | drawn |
| grip_rack × grip_pinion | mesh | 36T m1 pinion on the rack | drawn |
| grip_servo × grip_pinion | screw | 4 × M3 × 8 on the horn square | drawn |
| jaw_moving × grip_servo | screw | 2 × M2.5 × 8 servo ear → carriage inserts | drawn |
| jaw_moving × grip_shroud | screw | 2 × M2.5 × 6 up through the shroud lip | drawn |
| grip_shroud × grip_servo | captured | the shroud's −X end wall closes the servo pocket's open +Y side | drawn geometry |
| grip_base × finger_hook | screw | 2 × M3 × 10 into finger inserts (+ Ø3 pin in the lip) | drawn |
| grip_base × wrist_cam | screw | 2 × M2 × 8 into the camera cheeks | drawn |
| grip_base × palm_tof | press | **new:** 4 crush ribs on the pocket's long walls (TOF_RIB_X) | W39a |
| grip_base × finray_fixed, jaw_moving × pad_moving | press | 1.5 mm silicone sheet pad cut 0.3 oversize into its 1.5 mm recess | drawn recess |
| grip_base × pad_fixed, finray_fixed × pad_fixed | captured | MLX90393 board in its pocket behind the pad, closed by the pad | drawn |
| wr_cassette_hub × wr_dog | bond | as designed (hand.WR_CASS); fused is impossible: the hub (r 11.5) is trapped in the cavity's r 11 bores | design note |
| palm × wr_cassette_hub | clear | 0.5 mm running gap | — |
| wp_cassette_face × palm | bond | as designed (arm.WRIST_CASS: face bonded round the palm boss, drum bonded to the face) | design note |

New retention: only the ToF ribs (≈ +4 mm³, +0.005 g). No screws added. Mass / R2: params.GRIPPERS dm unchanged, R2 1.505× stands.

## 2. kicad_fit --check
- check_boards now leaves out each board's declared seat cells (board_seats: the power board's 5 printed belly posts,
  base.PB_POSTS r PB_POST_R, cells up to the post top z PB_Z only; the logic board's spacers are already outside solids()).
- Re-ran `python -m rnd.kicad_fit` (the saved fit.npz predated the posts), then --check: power L free (39 seat columns
  excluded), strip free (10), logic L free (0).

## Checks
- [x] fastener_audit: 354 pairs, 0 without a joint (was 20 hand); 2 parts not held: cam_lever, plug (base, not hand; was 15 hand + those 2)
- [x] kicad_fit --check: power L free (39 seat columns excluded), strip free (10), logic L free
- [x] gripper_rack: rack1 159.2 g unchanged (json diff: float noise only), sweep / mesh / tooth stress / FoS / pinch / tools unchanged
- [x] harness_cad: 0 routes through a solid, 0 under bend radius, 0 feature crossings
- [x] guide step 12 (web_export_cad, web_assembly_check --only 12 --jobs 2): 0 interferences
- [x] rnd.check --since 0ca5f90: all 7 pass (assembly_seq, spacing, integration, assembly_check, swept, harness_cad, fastener_audit; 1317 s); docs/rnd/assembly.md regenerated (elbow-bay print estimate 46 → 50, robot 32.51 → 32.52: not from this change's parts)
- hand_sim 11 / 14 unchanged (gripper_rack.md; no finger, pad or jaw geometry changed)
