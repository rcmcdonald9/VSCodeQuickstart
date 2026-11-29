# W25b progress: gripper (a′) CAD, the parallel jaw behind PIP_GRIPPER

Base commit: cf8d33d (branch worktree-agent-a57ec54d5199792ea). Brief: RND_PLAN §4 item 11; hand_study.md §5–§7.

## Done
- Geometry finding: with a fixed servo, ONE straight rack of stroke S sweeps 2·S + mesh (≈ 226 mm for 110 mm), and a
  single-turn single rack needs Ø ≥ 35 (Ø18 × π = 56.5 mm/turn is enough only with two racks, (a)).
- CAD rnd/parts/gripper_rack.py: rack1 (a′, default) = fixed finger in the base + a carriage that carries the STS3215
  and a 36T m1 pinion rolling on a fixed printed rack (350° for 110 mm); rack2 (a) = Robonine-style, fixed servo over
  the jaw, 18T pinion, two racks, finger bridges under the servo. Fingers 10 × 22, 2 mm chamfered tips, flush pads,
  0.5° toe-in, root V-groove, 3 mm pull lip, hook lip on the fixed finger's back. Garage shroud at rack1's open stop.
- params: GRIPPER = PIP_GRIPPER (rack1 / rack2 / pivot); GRIPPERS l_hand 0.156 for all (tips at z −168); gripper_dm
  rack1 +0.147, rack2 +0.121 kg FROM CAD.
- hand.py: gripper_parts() dispatches; pivot kept as _gripper_parts_pivot; wrist-roll cassette r 12–24.5 × 10 in the
  palm skirt + hub ring + dog Ø8 bore; wrist-pitch cassette rotating face; wp_cassette_cup() for the arm track.
- Camera: palm mount drawn and rejected (gripper plate hides the jaw); now on the gripper's static side, USB lead.
- Checks in gripper_rack.run(): jaw sweep (no clash, tips meet, root 0.4 mm), mesh + Lewis stress, hand calcs (tips,
  hook), pinch rows (rack1 0 fail; rack2 1 fail: open-stop crush, no shroud), tool access (20/20, 18/18),
  printability, camera view, harness features. spacing.py mates, collision.py hull names, harness_cad.py rack1 routes.
- hand_sim: cad_rack1 / cad_rack2 models (grippers.py CAD_GRIPPERS, trials use ALL); matrix running.
- M1_BENCH_ARM.md + m1_kit.py: B1–B3 proposed section.

## Interface dimensions (committed; for W25c's pole-adapter evaluation)
- Jaw plane: fingers close along hand X in the plane y = 0 (contains the wrist-pitch axis origin). Tip line z −168 below
  the wrist-pitch axis; grasp point (pad centre) z −156 (l_hand 0.156 m).
- rack1: fixed pad face x = +30 mm from the wrist-roll axis; the moving pad face travels x −80 … +30 (opening 0 … 110).
- Fingers: 22 mm wide (y ±11), 10 mm thick, last 10 mm chamfered on the outer face to a 2 mm tip (38.7°); pads 1.5 mm
  flush, 20 mm wide, from 1 mm above the tip edge.
- Root V-groove (both fingers, inner face): 4 mm deep apex, 28 mm long, rack1 z −122 … −150 (apex −136, ≈ 148°
  included).
- Pull lip: 3 mm proud, 4 mm tall, outer face of the moving finger, z −156 … −152.
- Hook lip: outer face of the fixed finger, 9 mm proud (x 40 → 49), 8 mm tall, underside 2 mm above the tip line
  (z −166 … −158), 22 mm wide, Ø3 steel pin along it.
- Opening ≥ 110; grip 25–30 N hold, ≤ 15 N closing, ≈ 55 N at the 1 N·m cap.

## Next
- Sim matrix (cad_rack1/2, n 50) → docs/rnd/hand_sim_cad.json; dependent analyses per variant → gripper_rack_dep.json.
- `python -m rnd.parts.gripper_rack` (full) → docs/rnd/gripper_rack.md; rnd.check --since cf8d33d; final report.

## Resume
    git log --oneline cf8d33d..HEAD
    python -m rnd.parts.gripper_rack            # CAD checks + report (≈ 10 min)
    python -m rnd.hand_sim.trials --n 50 --n-cloth 10 --only cad_rack1,cad_rack2 \
        --log <scratch>/sim_cad.jsonl --out docs/rnd/hand_sim_cad.json      # resumable
    for G in pivot rack2 rack1; do PIP_GRIPPER=$G python -m rnd.arm_sizing; done   # + basket, tip, dexterity, stow
    python -m rnd.check --since cf8d33d
