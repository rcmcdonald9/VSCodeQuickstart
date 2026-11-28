"""Builds rnd/video/web_steps.json (round 3: today's CAD, fasteners, stage-frame insertion routes, the re-ordered base,
the bench-built yaw stage, wiring steps, cables, design findings) from the round-2 file, so re-runs are idempotent:

    git show 84e56ff:rnd/video/web_steps.json > /tmp/steps_base.json
    python rnd/video/web_steps_build.py rnd/video/web_steps.json /tmp/steps_base.json

Step texts not touched here are kept from the round-2 file. Small edits can also go straight into web_steps.json."""
import json, sys
p = sys.argv[1]
d = json.load(open(sys.argv[2]))          # the round-2 file
old = {s["title"]: s for s in d["steps"]}


def mv(parts, frm, dist, t=(0, 1), **kw):
    m = {"parts": parts, "from": frm, "dist": dist, "t": list(t)}
    m.update(kw)
    return m


def fx(parts, t=(0, 0.75), stagger=0.06, dist=14, spin=720, **kw):
    return mv(parts, "axis", dist, t, stagger=stagger, spin=spin, **kw)


def stage(key, dirv):
    return {"stage": key, "dir": dirv}


ND = " (not drawn: no position in the CAD yet)"
D26 = lambda pre: [f"{pre}_can", f"{pre}_can_cap", f"{pre}_motor", f"{pre}_kx_hub_v2", f"{pre}_shaft_12", f"{pre}_brg_B_6001",
                   f"{pre}_brg_B_bushing", f"{pre}_al_pulley"]
SH = D26("{s}_sh") + ["{s}_fx_pitch_cap_*", "{s}_fx_pitch_insert_*", "{s}_fx_pitch_stub_*"]
YW = D26("{s}_roll_yaw") + ["{s}_roll_yaw_tension_ring", "{s}_fx_yaw_cap_*", "{s}_fx_yaw_insert_*", "{s}_fx_yaw_stub_*"]
LF = D26("lift") + ["fx_lift_cap_*", "fx_lift_insert_*", "fx_lift_stub_*"]
BENCH = ["Fitted on the bench: 2 × M3 heat-set inserts, rear cap with 2 × M3 × 10 and 3 × M3 × 8", "Drive pinion: 8 × M3 × 6 with threadlocker (bench)"]
GRIP = ["{s}_arm_hand_grip_*", "{s}_arm_hand_jaw_*", "{s}_arm_hand_finray_fixed", "{s}_arm_hand_pad_fixed", "{s}_arm_hand_finger_hook",
        "{s}_arm_hand_palm_tof", "{s}_arm_hand_wrist_cam"]

S = {}
s = old["Wheel modules"]
s["title"] = "Wheel pods, belly and battery"
s["body"] = ["Pip drives on four 6-inch omni wheels in a plus layout, one pointing forward. Each pod holds a 40 mm shaft in two bearings, so wheel loads never reach the motor's bearing.",
             "The belly pan closes the bottom in four quarters. The base electronics sit in a diagonal bay and the power board on the belly.",
             "The 6S battery sits in the centre bay between the four motor cans."]
s["caution"] = old["Battery, ballast and lidar"].get("caution")
s["note"] = ("The docs say the battery slides out from the back, but in the CAD the rear wheel module blocks that path and the four "
             "torque hangers overhang the bay by about 2 mm, so here the battery goes in before the motor cartridges.")
s["src"] = ["docs/BUILD_v4.md, steps 4c and 9 and safety notes", "docs/RND_LOG.md, build-out step 4: base", "docs/video/assembly_check.md (battery path)"]
s["fasteners"] = []
s["parts"] = ["w[0-9]*_pod", "w[0-9]*_shaft", "w[0-9]*_hub", "belly_*", "base_electronics", "power_board", "battery"]
s["subs"] = [
  {"caption": "Set out the four wheel pods in a plus shape, with one pointing forward. Each pod holds its 40 mm shaft in two bearings.",
   "moves": [mv(["w*_pod", "w*_shaft", "w*_hub"], "radial", 220, (0, 0.76), per="^(w\\d+)_", stagger=0.08)], "dur": 2.4},
  {"caption": "Fit the four belly pan quarters from underneath. They close the bottom of the base.",
   "moves": [mv(["belly_*"], [0, 0, -1], 120, (0, 0.85), per="^(belly_\\d)", stagger=0.05)], "dur": 2.2},
  {"caption": "Fit the base electronics in their diagonal bay and the power board on the belly.",
   "moves": [mv(["base_electronics", "power_board"], [0, 0, 1], 260)]},
  {"caption": "Set the 6S battery in the centre bay, between the four wheel pods.",
   "moves": [mv(["battery"], [0, 0, 1], 300)], "dur": 2.2},
]
s["view"] = {"az": 35, "el": 32}
S[1] = s
s2 = old["Belly, casters and deck"]
s2["title"] = "Wheel motors and casters"
s2["body"] = ["Each motor goes into its printed can, which points inward and drives the wheel hub.",
              "Four lockable ball casters go into their guides, and the two ballast cradles go in at the back."]
s2["fasteners"] = ["Motor into its can: 3 screws", "Torque pin, then the hub adapter: 4 screws"]
s2["src"] = ["docs/BUILD_v4.md, steps 4c and 9", "docs/RND_LOG.md, build-out step 4 and loop notes on casters and ballast"]
s2["parts"] = ["w[0-9]*_can", "w[0-9]*_motor", "w[0-9]*_torque_hanger", "caster*", "ballast_cradle_*"]
s2["subs"] = [
  {"caption": "Slide each motor into its printed can from the hub end and fix it with 3 screws.",
   "fasteners": ["Motor into its can: 3 screws" + ND],
   "moves": [mv(["w*_can"], [0, 0, 1], 0, (0, 0.01)), mv(["w*_motor"], "radial", 70, (0, 0.4), per="^(w\\d+)_", stagger=0.18)], "dur": 2.4},
  {"caption": "Fit the torque pin and lower each motor cartridge onto its pod, with the can pointing inward to the middle of the base, then bolt on the hub adapter with 4 screws.",
   "fasteners": ["Hub adapter: 4 screws" + ND],
   "moves": [mv(["w*_can", "w*_motor", "w*_torque_hanger"], [0, 0, 1], 240, (0, 0.82), per="^(w\\d+)_", stagger=0.06)], "dur": 2.4},
  {"caption": "Set the four caster guides in place from above.",
   "moves": [mv(["caster*_guide"], [0, 0, 1], 220, (0, 0.85), per="^(caster\\d+)_", stagger=0.05)], "dur": 2.2},
  {"caption": "Push the four lockable ball casters up into their guides from underneath.",
   "moves": [mv(["caster*_unit"], [0, 0, -1], 150, (0, 0.85), per="^(caster\\d+)_", stagger=0.05)], "dur": 2.2},
  {"caption": "Set the two ballast cradles at the back of the base.",
   "moves": [mv(["ballast_cradle_*"], [0, 0, 1], 260)]},
]
s2.pop("caution", None)
s2.pop("note", None)
s2["view"] = {"az": 35, "el": 34}
S[2] = s2
S["2b"] = {
 "title": "Wheels, skirt and deck",
 "body": ["A liner lines each wheel well. Its inner wall has a hole for the wheel shaft, so it goes on before the wheel.",
          "The wheels slide onto their shafts, inside the liners.",
          "The ribbed deck and the skirt are each printed in four quarters, so every piece fits a 256 mm printer bed."],
 "fasteners": [],
 "src": ["docs/BUILD_v4.md, step 9", "docs/RND_LOG.md, build-out step 4", "docs/rnd/assembly.md (print fit)", "rnd/parts/covers.py (wheel-well liners)"],
 "view": {"az": 35, "el": 30},
 "parts": ["liner_*", "w[0-9]*_wheel", "skirt*", "deck*", "rim"],
 "subs": [
  {"caption": "Slide a liner into each wheel well from outside, over the wheel shaft.",
   "moves": [mv(["liner_*"], "radial", 200, (0, 0.62), per="^(liner_w\\d+)", stagger=0.06),
             mv(["liner_*"], [0, 0, 1], 2.8, (0.62, 0.76), per="^(liner_w\\d+)", stagger=0.06, exact=True)], "dur": 2.4},
  {"caption": "Slide each 6-inch omni wheel onto its shaft, inside its liner.",
   "moves": [mv(["w*_wheel"], "radial", 200, (0, 0.82), per="^(w\\d+)_", stagger=0.06)], "dur": 2.4},
  {"caption": "Fit the four skirt quarters around the sides.",
   "moves": [mv(["skirt*"], [0, 0, 1], 260, (0, 0.85), per="^(skirt\\d)", stagger=0.05)], "dur": 2.2},
  {"caption": "Lay the four ribbed deck quarters on top and fit the rim around them.",
   "moves": [mv(["deck*", "rim"], [0, 0, 1], 320, (0, 0.8), per="^(deck\\d|rim)", stagger=0.05)], "dur": 2.4},
 ],
}
s3 = old["Battery, ballast and lidar"]
s3["title"] = "Ballast, lidar and light ring"
s3["body"] = ["Two removable steel ballast stacks are bolted up and dropped into their cradles at the back.",
              "The lidar sits on the front edge of the deck, and the bumper light ring goes round the skirt."]
s3.pop("caution", None)
s3["parts"] = ["ballast_l", "ballast_r", "ballast_lid_*", "lidar", "bumper_light"]
s3["subs"] = [
  {"caption": "Bolt up the two removable steel ballast stacks and drop them into their cradles at the back, then close the lids.",
   "moves": [mv(["ballast_l", "ballast_r"], [0, 0, 1], 300, (0, 0.7)), mv(["ballast_lid_*"], [0, 0, 1], 160, (0.6, 1))], "dur": 2.4},
  {"caption": "Fit the lidar on the front edge of the deck.",
   "moves": [mv(["lidar"], [0, 0, 1], 220)]},
  {"caption": "Fit the bumper light ring around the skirt from underneath.",
   "moves": [mv(["bumper_light"], [0, 0, -1], 120)]},
]
S[3] = s3

s = old["Mast, lift drive and carriage"]
s["parts"] = ["coupling", "plug", "cam_lever", "lift_bracket", "lift_belt", "lift_pawl"] + D26("lift") + [
    "mast", "ratchet", "belt_duct", "carriage", "collar_top", "head_bracket", "handle", "belt_idler", "fx_lift_*"]
s["subs"] = [
  {"caption": "Fit the mast coupling on the deck. Its blind-mate plug carries power (3 XT60 connectors) and signals (a 12-pin pogo block) up to the torso.",
   "moves": [mv(["coupling", "plug"], [0, 0, 1], 260)]},
  {"caption": "Fit the lift drive bracket on the deck, behind the mast coupling.",
   "moves": [mv(["lift_bracket"], [0, 0, 1], 240)]},
  {"caption": "Lower the lift motor cartridge through the exit slot in the bracket wall, then push it a few millimetres along its axis into its seat. The cartridge carries its own drive pinion and end bearing.",
   "fasteners": BENCH,
   "moves": [mv(LF, stage("lift", [1, 0, 0]), 150, (0, 0.62), exact=True), mv(LF, stage("lift", [0, 0, 1]), 8.5, (0.62, 1), exact=True)], "dur": 2.6},
  {"caption": "Bolt the cartridge through its 4 ears.",
   "fasteners": ["Ears: 4 × M4 × 12 with washers (captive nuts not drawn)"],
   "moves": [fx(["fx_lift_ear_*"])], "dur": 2.4, "view": {"az": 180, "el": 20}},
  {"caption": "Lower the mast into the coupling and lock it with the cam lever. The mast is a 60 × 60 mm aluminium tube with a ratchet strip on its back face, and the lift belt runs up beside it. Clip the belt duct over the belt.",
   "moves": [mv(["mast", "ratchet", "lift_belt"], [0, 0, 1], 700, (0, 0.5)), mv(["cam_lever"], [0, 1, 0], 90, (0.45, 0.62)),
             mv(["belt_duct"], [-1, 0, 0], 160, (0.65, 0.95))], "dur": 3.0},
  {"caption": "Slide the carriage down the mast. It runs on 8 small bearings, and its spring pawl drops into the ratchet whenever the power is off. Then thread the upper torso collar on; both collars ride with the torso.",
   "moves": [mv(["carriage", "lift_pawl"], [0, 0, 1], 520, (0, 0.7)), mv(["collar_top"], [0, 0, 1], 420, (0.62, 1), exact=True)], "dur": 2.8},
  {"caption": "Fit the top bracket, with the belt idler and the carry handle, on top of the mast.",
   "moves": [mv(["head_bracket", "handle", "belt_idler"], [0, 0, 1], 220)]},
]
s["fasteners"] = ["Lift cartridge ears: 4 × M4 × 12 with washers", "Rear cap: 2 × M3 × 10 into heat-set inserts, 3 × M3 × 8 into the motor (fitted on the bench)"]
S[4] = s
s = old["Torso"]
s["body"] = ["The electronics tray (Raspberry Pi 5 and the DC-DC converter) and the AI bay sit inside the torso.",
             "The two torso halves slide on from the sides, over the shoulder modules, and close around the carriage. The pitch hubs come out through the round ports in their sides.",
             "The e-stop button sits on top and the chest light on the front."]
s["src"] = ["docs/BUILD_v4.md, step 8", "docs/RND_LOG.md, build-out step 3", "rnd/parts/shoulder.py and upper.py (the half-shells slide on outboard over the pitch modules)"]
s["subs"][1]["caption"] = "Slide the two torso halves on from the sides, over the shoulder modules, and close them around the carriage. The pitch hubs come out through the round ports."
s["parts"] = s["parts"] + ["collar_bot"]
s["subs"][1]["moves"] = [mv(["collar_bot"], [0, 0, -1], 400, (0, 0.35), exact=True)] + [dict(m, t=[0.35 + 0.65 * m["t"][0], 0.35 + 0.65 * m["t"][1]]) for m in s["subs"][1]["moves"]]
s["subs"][1]["caption"] = ("Slide the lower torso collar up the mast to the carriage; it is a closed ring, so it went onto the mast before the carriage. "
                           "Then slide the two torso halves on from the sides, over the shoulder modules. The pitch hubs come out through the round ports.")
s["subs"][1]["dur"] = 3.0
S[5] = s

s = old["Shoulder pitch modules"]
s["parts"] = ["{s}_sh_*", "{s}_fx_pitch_*"]
s.pop("ghost", None)
s["body"][0] = "Each shoulder is a printed bracket with a one-piece pitch shaft and its big pulley. The torso halves slide on over it afterwards."
s["src"] = ["docs/BUILD_v4.md, steps 5 and 7", "docs/rnd/assembly_seq.md (pitch cartridge route)", "rnd/parts/shoulder.py (torso halves slide on over the module)", "docs/M1_BENCH_ARM.md (balancer)"]
s["subs"] = [
  {"caption": "Bring each shoulder bracket in from the side and set it in place beside the carriage. The torso halves slide on over it later.",
   "moves": [mv(["{s}_sh_bracket"], [0, 1, 0], 330, (0, 0.94), rdelay=0.06)], "dur": 2.2},
  {"caption": "Fit the one-piece pitch shaft, with its big pulley, into the bracket, then the pitch encoder board and the belt idler's roller.",
   "moves": [mv(["{s}_sh_shaft", "{s}_sh_pitch_hub_crank"], [0, 1, 0], 220, (0, 0.55), rdelay=0.06),
             mv(["{s}_sh_enc_pcb"], [0, -1, 0], 80, (0.5, 0.8), rdelay=0.06),
             mv(["{s}_sh_idler_roller"], [0, 0, 1], 120, (0.6, 0.94), rdelay=0.06)], "dur": 2.6},
  {"caption": "Close the bracket with its outer wall, with the pitch clock spring on it, and 3 M4 screws.",
   "fasteners": ["Outer wall: 3 × M4 (length not stated in the docs; drawn 12 mm)"],
   "moves": [mv(["{s}_sh_bracket_wall", "{s}_sh_bracket_wall_spring_ring"], [0, 1, 0], 180, (0, 0.55), rdelay=0.06),
             fx(["{s}_fx_pitch_wall_*"], (0.55, 0.85), 0.04, rdelay=0.06)], "dur": 2.6},
  {"caption": "Fit the pitch hub on the outer end of the shaft and tighten the 4 tie-rod nuts, then fit the spring balancer (a die spring, a cord and a pulley) that offsets the arm's weight.",
   "fasteners": ["Tie rods: 4 × M4 nuts on the studs"],
   "moves": [mv(["{s}_sh_pitch_hub"], [0, 1, 0], 180, (0, 0.45), rdelay=0.06), fx(["{s}_fx_pitch_tie_*"], (0.45, 0.72), 0.04, dist=10, rdelay=0.06),
             mv(["{s}_sh_pulleyA"], [1, 0, 0], 100, (0.7, 0.94), rdelay=0.06)], "dur": 2.8},
  {"caption": "Bring the motor cartridge up through the exit slot in the bracket wall, then push it about 8.5 mm along its axis into its seat. Its rear cap and drive pinion are fitted on the bench first.",
   "fasteners": BENCH,
   "moves": [mv(SH, stage("{s}_pitch", [0, -1, 0]), 150, (0, 0.6), exact=True, rdelay=0.04),
             mv(SH, stage("{s}_pitch", [0, 0, 1]), 8.5, (0.6, 0.94), exact=True, rdelay=0.04)], "dur": 2.6},
  {"caption": "Bolt the cartridge through its 4 ears: the front pair from the cartridge side, the rear pair from the pulley side.",
   "fasteners": ["Ears: 2 × M4 × 12 and 2 × M4 × 16, with washers (nuts not drawn)"],
   "moves": [fx(["{s}_fx_pitch_ear_*"], (0, 0.7), 0.07, rdelay=0.04)], "dur": 2.4, "view": {"az": 20, "el": 30}},
  {"caption": "Fit the key and the aluminium strap across the exit slot with 4 M4 screws. Put the belt on the small pulley, set its tension with the idler's jack screw and lock the idler's M5 axle.",
   "fasteners": ["Strap across the exit slot: 4 × M4 × 12", "Idler: M4 jack screw (not drawn), M5 axle"],
   "moves": [mv(["{s}_sh_bracket_slot_key", "{s}_sh_bracket_slot_strap"], [0, 0, -1], 120, (0, 0.45), rdelay=0.04),
             fx(["{s}_fx_pitch_strap_*"], (0.4, 0.75), 0.05, rdelay=0.04),
             mv(["{s}_sh_idler_axle"], [0, 1, 0], 120, (0.6, 0.94), rdelay=0.04)], "dur": 2.8},
]
s["fasteners"] = ["Outer wall: 3 × M4", "Tie rods: 4 × M4 nuts", "Rear cap: 2 × M3 × 10 into inserts, 3 × M3 × 8 into the motor (bench)",
                  "Drive pinion: 8 × M3 × 6 with threadlocker (bench)", "Ears: 2 × M4 × 12 and 2 × M4 × 16 with washers and nuts",
                  "Exit-slot strap: 4 × M4 × 12", "Idler: M4 jack screw, then lock the M5 axle"]
S[6] = s

s = old["Shoulder roll"]
s["parts"] = ["{s}_roll_ferrule_m", "{s}_roll_roll_link", "{s}_roll_roll_gim_housing", "{s}_roll_roll_outflange", "{s}_roll_cover_roll_front",
              "{s}_fx_vband_*", "{s}_fx_roll_motor_*", "{s}_fx_roll_dowel_*"]
s["body"] = ["The roll link's ferrule slides onto the pitch hub. One V-band clamp holds the whole arm on, so an arm comes off in one move.",
             "The roll motor fits inside the roll link, in line with the shoulder: a direct drive with no belt. A rear plate with crush sleeves bolts it in.",
             "The output adapter sits on 3 bonded dowels; the arm's clevis bolts to it next."]
s["note"] = ("The docs say the roll motor slides into the link from the front, but in today's CAD it can't: moved 3 mm out along its axis it "
             "already overlaps the link, and the link's front blocks it further out. Two of the eight motor screws are also blocked for a straight driver.")
s["subs"] = [
  {"caption": "Slide the roll link's ferrule onto the pitch hub and close the V-band clamp around the two ferrules. This one clamp holds the whole arm on, so an arm comes off in one move.",
   "fasteners": ["Arm clamp: 3-inch quick-release V-band"],
   "moves": [mv(["{s}_fx_vband_*"], [0, 1, 0], 150, (0, 0.4), rdelay=0.04), mv(["{s}_roll_ferrule_m", "{s}_roll_roll_link"], [0, 1, 0], 260, (0.3, 0.94), rdelay=0.04)], "dur": 2.6},
  {"caption": "Fit the roll motor inside the roll link, in line with the shoulder, so it drives the arm directly with no belt. Screw it in from the back through the rear plate and its crush sleeves with 8 M4 × 25 screws.",
   "fasteners": ["Motor: 8 × M4 × 25 countersunk (rear plate not drawn separately)"],
   "moves": [mv(["{s}_roll_roll_gim_housing"], [1, 0, 0], 200, (0, 0.5), frame="pitch", rdelay=0.04), fx(["{s}_fx_roll_motor_*"], (0.5, 0.75), 0.03, rdelay=0.04)], "dur": 2.8},
  {"caption": "Fit the static front collar on the motor's face, set 3 dowels in the output face with retaining compound, then fit the output adapter on them.",
   "fasteners": ["3 dowels with retaining compound (Ø4 × 10 drawn; size ESTIMATE)"],
   "moves": [mv(["{s}_roll_cover_roll_front"], [1, 0, 0], 100, (0, 0.25), frame="pitch", rdelay=0.04),
             mv(["{s}_fx_roll_dowel_*"], "axis", 15, (0.25, 0.42), stagger=0.04, rdelay=0.04),
             mv(["{s}_roll_roll_outflange"], [1, 0, 0], 100, (0.45, 0.94), frame="pitch", exact=True, rdelay=0.04)], "dur": 2.6},
]
S[7] = s

# the yaw stage and the upper arm are built on the bench (the yaw tie screws go in from the top of the tube, which the roll
# motor covers once the block is on: docs/rnd/assembly_seq.md), then mounted on the roll output as one piece
s = old["Upper-arm yaw stage"]
s["title"] = "Yaw stage and upper arm"
BENCHED = ["{s}_roll_yaw_block", "{s}_roll_yaw_shaft", "{s}_roll_yaw_spring_ring", "{s}_roll_yaw_enc_pcb", "{s}_roll_yaw_plate_bot",
           "{s}_roll_yaw_flange", "{s}_roll_yaw_stop_pin", "{s}_arm_upper_bone", "{s}_arm_cf_neck", "{s}_fx_yaw_tie_*", "{s}_roll_yaw_band"]
s["parts"] = ["{s}_roll_roll_arm_rear", "{s}_roll_yaw_block", "{s}_roll_yaw_brg_*", "{s}_roll_yaw_[!b]*", "{s}_fx_roll_clevis_*", "{s}_fx_yaw_ear_*",
              "{s}_fx_yaw_cap_*", "{s}_fx_yaw_insert_*", "{s}_fx_yaw_stub_*", "{s}_arm_upper_bone", "{s}_arm_cf_neck", "{s}_fx_yaw_tie_*",
              "{s}_roll_yaw_band", "{s}_roll_cover_yaw", "{s}_roll_cover_yaw_tpu_skirt"]
s["body"] = ["The yaw stage and the upper arm are built on the bench: the clevis and yaw block (one printed piece), the one-piece yaw shaft, the band, the bottom plate and the yaw flange.",
             "The carbon-fibre tube is bonded into the upper bone and tied to the yaw flange from the top of the tube, which is only reachable before the stage goes on the robot.",
             "The stage comes up from below onto the roll motor's output and bolts to it; then the yaw motor cartridge drops in from above and the hood goes over it. A steel pin stops the yaw at plus or minus 155 degrees."]
s["note"] = ("In today's CAD the yaw flange's hex spigot overlaps the yaw shaft (its socket isn't cut), so the flange can't be shown going on cleanly. "
             "The guide fits the yaw motor cartridge and hood after the stage is mounted, because the rear arm has to pass where the cartridge sits; "
             "the hood only clears the rear arm if it comes down 8 mm behind its seat and then slides forward. Four of the yaw ear screws can only be reached with a ball-end driver.")
s["src"] = ["docs/BUILD_v4.md, steps 5, 6 and 7b", "docs/rnd/assembly_seq.md (yaw shaft order, yaw tie on the bench, tool access)",
            "docs/rnd/assembly.md (clevis + yaw block)", "docs/M1_BENCH_ARM.md (yaw stops, belt, tie screws)"]
s["subs"] = [
  {"caption": "On the bench, start the upper-arm yaw stage with the clevis and yaw block, which are one printed piece.",
   "moves": [mv(["{s}_roll_yaw_block"], [0, 0, 1], 0, (0, 0.01), frame="pitch")]},
  {"caption": "Push the one-piece yaw shaft, with its 40-tooth pulley and spring hub, up into the top plate.",
   "moves": [mv(["{s}_roll_yaw_shaft", "{s}_roll_yaw_spring_ring"], [0, 0, -1], 180, (0, 0.94), frame="pitch", rdelay=0.04)], "dur": 2.2},
  {"caption": "Slide the band round the yaw stage from below, bolt the bottom plate on underneath, then fit the yaw flange last, with the steel pin that stops the yaw at plus or minus 155 degrees.",
   "moves": [mv(["{s}_roll_yaw_band"], [0, 0, -1], 140, (0, 0.3), frame="pitch", rdelay=0.04),
             mv(["{s}_roll_yaw_plate_bot"], [0, 0, -1], 160, (0.3, 0.6), frame="pitch", rdelay=0.04),
             mv(["{s}_roll_yaw_flange", "{s}_roll_yaw_stop_pin"], [0, 0, -1], 160, (0.6, 0.94), frame="pitch", rdelay=0.04)], "dur": 3.0},
  {"caption": "Bond the carbon-fibre tube into the upper bone with structural epoxy and let it cure overnight. Raise the upper bone onto the yaw flange and tie it with 6 M3 × 45 screws in crush sleeves from the top of the tube, then fit the yaw encoder board over the tube end.",
   "fasteners": ["Structural epoxy", "Yaw flange tie: 6 × M3 × 45 (crush sleeves not drawn)"],
   "moves": [mv(["{s}_arm_upper_bone", "{s}_arm_cf_neck"], [0, 0, -1], 150, (0, 0.55), frame="pitch", rdelay=0.04),
             fx(["{s}_fx_yaw_tie_*"], (0.5, 0.74), 0.03, dist=20, rdelay=0.04),
             mv(["{s}_roll_yaw_enc_pcb"], [0, 0, 1], 80, (0.76, 0.94), frame="pitch", rdelay=0.04)], "dur": 3.2},
  {"caption": "Fit the rear arm on the roll stub from behind, then bring the stage up from below onto the roll motor's output, so the clevis arm slides up the output flange's face. Bolt the clevis with 8 M5 screws in crush sleeves.",
   "fasteners": ["Clevis: 8 × M5 in crush sleeves (length not stated; drawn 20 mm)"],
   "moves": [mv(["{s}_roll_roll_arm_rear"], [-1, 0, 0], 140, (0, 0.2), frame="pitch", rdelay=0.03),
             mv(BENCHED, [1, 0, 0], 220, (0.2, 0.5), frame="pitch", exact=True, rdelay=0.03),
             mv(BENCHED, [0, 0, -1], 200, (0.5, 0.82), frame="pitch", exact=True, rdelay=0.03),
             fx(["{s}_fx_roll_clevis_*"], (0.84, 0.96), 0.004, rdelay=0.0)], "dur": 3.8},
  {"caption": "Drop the yaw motor cartridge in along its axis, with its tension ring on the centring lip, and bolt it through its 4 ears into side-fed nuts. Its rear cap and drive pinion are fitted on the bench first.",
   "fasteners": BENCH + ["Ears: 4 × M4 × 12 with washers (side-fed nuts not drawn)"],
   "moves": [mv(YW, stage("{s}_yaw", [0, 0, 1]), 130, (0, 0.55), exact=True, rdelay=0.04), fx(["{s}_fx_yaw_ear_*"], (0.58, 0.85), 0.05, rdelay=0.04)], "dur": 3.0},
  {"caption": "Lower the yaw hood, with its soft TPU skirt, over the yaw stage just behind its seat so it clears the rear arm, then slide it 8 mm forward into place.",
   "moves": [mv(["{s}_roll_cover_yaw", "{s}_roll_cover_yaw_tpu_skirt"], [0, 0, 1], 140, (0, 0.66), frame="pitch", exact=True, rdelay=0.04),
             mv(["{s}_roll_cover_yaw", "{s}_roll_cover_yaw_tpu_skirt"], [-1, 0, 0], 8, (0.66, 0.94), frame="pitch", exact=True, rdelay=0.04)], "dur": 2.6},
]
s["fasteners"] = ["Clevis: 8 × M5 in crush sleeves", "Rear cap: 2 × M3 × 10 into inserts, 3 × M3 × 8 into the motor (bench)",
                  "Drive pinion: 8 × M3 × 6 with threadlocker (bench)", "Ears: 4 × M4 × 12 with washers, side-fed nuts",
                  "Yaw flange tie: 6 × M3 × 45 in crush sleeves", "Belt: 315 mm closed belt, 20 : 40 teeth", "Structural epoxy"]
s["view"] = {"az": 60, "el": 14}
S[8] = s

s = old["Upper arm and elbow"]
s["title"] = "Roll clock spring and elbow cassette"
s["parts"] = ["{s}_roll_roll_spring_hub", "{s}_roll_roll_spring_ring", "{s}_roll_roll_enc_pcb", "{s}_arm_bone_cap", "{s}_arm_e_cassette", "{s}_arm_e_belt",
              "{s}_arm_e_seat_cap_*", "{s}_arm_e_shaft40", "{s}_arm_e_hub_core", "{s}_arm_enc_*", "{s}_fx_elbow_seat_*", "{s}_arm_e_brg_B_bushing"]
s["body"] = ["The roll clock spring's hub screws to the clevis arm and its static ring to the roll link's bar; the ribbon inside carries the cables across the joint.",
             "The elbow belt cassette goes in from below, with its one-piece shaft and the aluminium core tube bonded inside. Seat caps hold the bearings."]
s["src"] = ["docs/BUILD_v4.md, steps 5b and 6", "docs/rnd/assembly_seq.md (elbow shaft, seat caps)", "rnd/parts/roll.py (inline roll assembly order)"]
s["subs"] = [
  {"caption": "Fit the roll clock spring, a wound ribbon cassette that carries the cables across the joint: its hub on the clevis arm, then the static ring, with the roll encoder board on its bridge, onto the link's bar.",
   "moves": [mv(["{s}_roll_roll_spring_hub"], [1, 0, 0], 160, (0, 0.4), frame="pitch", rdelay=0.04),
             mv(["{s}_roll_roll_spring_ring", "{s}_roll_roll_enc_pcb"], [1, 0, 0], 100, (0.45, 0.75), frame="pitch", exact=True, rdelay=0.04),
             mv(["{s}_roll_roll_spring_ring", "{s}_roll_roll_enc_pcb"], [0, 1, -1], 8, (0.75, 0.94), frame="pitch", exact=True, rdelay=0.04)], "dur": 3.0},
  {"caption": "Push the elbow belt cassette in from below, with the motor's end-bearing bushing loose in the seat of its far wall. The one-piece elbow shaft has an aluminium core tube bonded inside.",
   "moves": [mv(["{s}_arm_e_cassette", "{s}_arm_e_belt", "{s}_arm_e_shaft40", "{s}_arm_e_hub_core", "{s}_arm_e_brg_B_bushing"], [0, 0, -1], 220, (0, 0.94), frame="pitch", rdelay=0.04)], "dur": 2.2},
  {"caption": "Screw on the seat caps that hold the elbow shaft's bearings, with 2 M4 and 2 M3 screws from below.",
   "fasteners": ["Seat caps: 2 × M4 and 2 × M3 (lengths not stated; drawn 10 mm)"],
   "moves": [mv(["{s}_arm_e_seat_cap_*"], [0, 0, -1], 120, (0, 0.5), frame="pitch", rdelay=0.04), fx(["{s}_fx_elbow_seat_*"], (0.5, 0.8), 0.04, rdelay=0.04)], "dur": 2.6},
  {"caption": "Close the bottom of the upper arm with the bone cap, and fit the elbow's joint encoder on the inner side.",
   "moves": [mv(["{s}_arm_bone_cap"], [0, 0, -1], 140, (0, 0.7), frame="pitch", rdelay=0.04),
             mv(["{s}_arm_enc_*"], [0, -1, 0], 90, (0.35, 0.94), frame="pitch", rdelay=0.04)], "dur": 2.2},
]
s["fasteners"] = ["Seat caps: 2 × M4 and 2 × M3"]
S[9] = s

s = old["Elbow motor cartridge"]
E = ["{s}_arm_e_can", "{s}_arm_e_can_cap", "{s}_arm_e_motor", "{s}_arm_e_kx_hub_v2", "{s}_arm_e_shaft_12", "{s}_arm_e_brg_B_6001",
     "{s}_arm_e_brg_B_bushing", "{s}_arm_e_al_pulley", "{s}_arm_e_tension_ring", "{s}_fx_elbow_cap_*", "{s}_fx_elbow_insert_*", "{s}_fx_elbow_stub_*"]
s["parts"] = E + ["{s}_fx_elbow_ear_*"]
s["body"] = ["Press two heat-set inserts into the can's lugs, slide the motor in from the rear and close it with the rear cap.",
             "Bolt the steel drive pinion, one turned part with its 20 teeth cut on the shaft, to the motor output, and press the end bearing on with its bushing.",
             "The cartridge slides straight in along its axis, pinion first, and bolts on through its 4 ears. To swap a motor later, undo those 4 screws; the belt stays on, and the swap takes about 3 minutes."]
s["fasteners"] = ["Inserts: 2 × M3 heat-set", "Rear cap: 3 × M3 × 8 into the motor, 2 × M3 × 10 into the inserts", "Drive pinion: 8 × M3 × 6 with threadlocker",
                  "Ears: 4 × M4 × 12 with washers into captive nuts"]
s["src"] = ["docs/BUILD_v4.md, intro and steps 4a and 5", "docs/rnd/assembly_seq.md (elbow swap: straight out along its axis)", "rnd/parts/belt_stage.py (one-piece pinion shaft, tension ring)"]
s["subs"] = [
  {"caption": "Press 2 M3 heat-set inserts into the can's lugs, then slide the motor into the can from the rear.",
   "fasteners": ["Inserts: 2 × M3 heat-set"],
   "moves": [mv(["{s}_arm_e_can"], [0, -1, 0], 0, (0, 0.01), frame="pitch"),
             fx(["{s}_fx_elbow_insert_*"], (0, 0.4), 0.1, dist=12, spin=0, rdelay=0.03),
             mv(["{s}_arm_e_motor"], stage("{s}_elbow", [0, 0, 1]), 110, (0.4, 0.94), exact=True, rdelay=0.03)], "dur": 2.6},
  {"caption": "Close the can with the rear cap: 3 M3 × 8 screws into the motor and 2 M3 × 10 screws into the inserts.",
   "fasteners": ["Rear cap: 3 × M3 × 8 into the motor", "2 × M3 × 10 into the inserts"],
   "moves": [mv(["{s}_arm_e_can_cap"], stage("{s}_elbow", [0, 0, 1]), 120, (0, 0.45), exact=True, rdelay=0.03), fx(["{s}_fx_elbow_cap_*"], (0.45, 0.8), 0.04, rdelay=0.03)], "dur": 2.6},
  {"caption": "Bolt the steel drive pinion, one turned part with its 20 teeth cut on the shaft, to the motor output with 8 M3 × 6 screws and threadlocker.",
   "fasteners": ["Drive pinion: 8 × M3 × 6 with threadlocker"],
   "moves": [mv(["{s}_arm_e_kx_hub_v2", "{s}_arm_e_shaft_12", "{s}_arm_e_al_pulley"], stage("{s}_elbow", [0, 0, -1]), 110, (0, 0.45), exact=True, rdelay=0.03),
             fx(["{s}_fx_elbow_stub_*"], (0.45, 0.8), 0.02, rdelay=0.03)], "dur": 2.6},
  {"caption": "Press the end bearing onto the pinion and fit the tension ring on the can's centring lip.",
   "moves": [mv(["{s}_arm_e_brg_B_6001"], stage("{s}_elbow", [0, 0, -1]), 120, (0, 0.5), exact=True, rdelay=0.03),
             mv(["{s}_arm_e_tension_ring"], stage("{s}_elbow", [0, 0, -1]), 90, (0.25, 0.7), exact=True, rdelay=0.03),
             ], "dur": 2.6},
  {"caption": "Slide the cartridge straight in along its axis, pinion first, through the belt loop and into the bushing seat in the far wall.",
   "moves": [mv([x for x in E if "bushing" not in x], stage("{s}_elbow", [0, 0, 1]), 190, (0, 0.94), exact=True, rdelay=0.03)], "dur": 2.4},
  {"caption": "Bolt the cartridge through its 4 ears into captive nuts. To swap the motor later you undo only these 4 screws, and the belt stays on.",
   "fasteners": ["Ears: 4 × M4 × 12 with washers (captive nuts not drawn)"],
   "moves": [fx(["{s}_fx_elbow_ear_*"], (0, 0.7), 0.07, rdelay=0.03)], "dur": 2.4, "view": {"az": -40, "el": 22}},
]
S[10] = s

s = old["Forearm, wrist and hand"]
s["parts"] = s["parts"] + ["{s}_fx_forearm_pinch_*", "{s}_fx_wrist_flange_*", "{s}_fx_palm_*"]
s["subs"] = [
  {"caption": "Bond the carbon tube into the two printed forearm ends, then clamp the forearm onto the elbow shaft with 2 M5 screws.",
   "fasteners": ["Forearm clamp: 2 × M5 (length not stated; drawn 25 mm)"],
   "moves": [mv(["{s}_arm_forearm", "{s}_arm_cf_fore"], [0, 1, 0], 200, (0, 0.55), frame="pitch", rdelay=0.04), fx(["{s}_fx_forearm_pinch_*"], (0.55, 0.85), 0.06, rdelay=0.04)], "dur": 2.6},
  {"caption": "Fit the wrist motor into its can with its bolted can and output flanges, and slide it into the end of the forearm from the hand side. 6 M3 × 12 screws hold the can flange.",
   "fasteners": ["Can flange: 6 × M3 × 12 (nuts not drawn)", "Output flange: 6 × M3 (no position in the CAD yet, not drawn)"],
   "moves": [mv(["{s}_arm_wrist_*"], [0, -1, 0], 100, (0, 0.55), frame="pitch", rdelay=0.04), fx(["{s}_fx_wrist_flange_*"], (0.55, 0.85), 0.03, rdelay=0.04)], "dur": 2.6},
  {"caption": "Fit the hand to the wrist with 6 M3 × 60 screws from the palm side, with the wrist-roll spindle, its bearings and the end cap.",
   "fasteners": ["Palm: 6 × M3 × 60 (nuts not drawn)"],
   "moves": [mv(["{s}_arm_hand_palm", "{s}_arm_hand_wr_*"], [0, -1, 0], 170, (0, 0.55), frame="pitch", rdelay=0.04), fx(["{s}_fx_palm_*"], (0.55, 0.88), 0.03, dist=20, rdelay=0.04)], "dur": 2.6},
  {"caption": "Fit the gripper with its servo and fin-ray finger, the palm distance sensor and the wrist camera.",
   "moves": [mv(GRIP, [0, 0, -1], 110, (0, 0.94), frame="wrist", rdelay=0.04)]},
]
s["fasteners"] = ["Forearm clamp: 2 × M5", "Wrist can flange and output flange: 6 × M3 each", "Palm: 6 × M3 × 60"]
S[11] = s

s = old["Head"]
s["parts"] = ["mast_cap", "pan_sleeve", "yoke", "tilt_sleeve", "tilt_bearing", "head_*", "visor", "eye_*"]
s["body"] = ["The pan motor sleeve sits on the top bracket, and the yoke goes on it, with the tilt motor sleeve on one side and a bearing on the other.",
             "The head shell is two halves closed round the yoke: one half's stub goes into the bearing, the other's onto the tilt motor.",
             "The 7-inch touch screen face, the dark visor, the eye lights and the depth camera go on the front."]
s["src"] = ["docs/BUILD_v4.md, step 8", "docs/RND_LOG.md, build-out step 3 (head)", "docs/RND_PLAN.md (7-inch face)", "rnd/parts/upper.py (head halves)"]
s["subs"] = [
  {"caption": "Fit the mast cap round the top bracket from below, then the pan motor sleeve on top.", "fasteners": ["Head screws" + ND],
   "moves": [mv(["mast_cap"], [0, 0, -1], 12, (0, 0.5), exact=True), mv(["pan_sleeve"], [0, 0, 1], 200, (0.5, 1))], "dur": 2.4},
  {"caption": "Fit the yoke on the pan motor.", "moves": [mv(["yoke"], [0, 0, 1], 260)]},
  {"caption": "Fit the tilt motor sleeve on one side of the yoke and the bearing on the other.",
   "moves": [mv(["tilt_sleeve"], [0, 1, 0], 140, (0, 0.9)), mv(["tilt_bearing"], [0, -1, 0], 140, (0.1, 1))]},
  {"caption": "Close the two head shell halves round the yoke: one half's stub goes into the bearing, the other's onto the tilt motor.",
   "moves": [mv(["head_shell_l", "head_drive_stub"], [0, 1, 0], 220, (0, 0.85)), mv(["head_shell_r", "head_pivot_stub"], [0, -1, 0], 220, (0.1, 0.95))], "dur": 2.4},
  {"caption": "Fit the 7-inch touch screen face, the dark visor, the eye lights and the depth camera.",
   "moves": [mv(["head_screen", "visor", "eye_*", "head_cam"], [1, 0, 0], 180)]},
]
S[12] = s
S[12]["subs"][0]["fasteners"] = ["Head screws" + ND]

# ------------------------------------------------------------------------------------------------------------ wiring
W1 = {
 "title": "Wiring: base and lift",
 "body": ["The harness comes as pre-made segments: JST-GH for CAN and TTL, JST-VH for power, and one detach plug per arm.",
          "The battery, the main fuse, the e-stop contactor and the branch fuses are in the base; the Raspberry Pi is in the torso. A lift umbilical in a drag chain joins them.",
          "The cable routes are drawn simplified: the CAD has no harness geometry yet. The caster lock solenoid has no position in the CAD, so it is not drawn."],
 "fasteners": ["XT90 (battery)", "4-pin JST-GH and 2-pin JST-VH at each cartridge", "3 × XT60 + 12-pin pogo block (coupling)"],
 "src": ["docs/BUILD_v4.md, step 10", "docs/rnd/electrical.md (power distribution, data buses, connectors)", "docs/rnd/harness.md (harness kit, lift umbilical)"],
 "view": {"az": 35, "el": 40},
 "ghost": ["deck*", "rim", "skirt*", "liner_*", "battery", "ballast_*", "coupling", "torso_shell_*"],
 "parts": ["w_batt*", "w_wheels*", "w_lidar*", "w_plug*", "w_umbilical*"],
 "subs": [
  {"caption": "Plug the battery into the power board with its keyed XT90 connector. The main 60 A fuse and every branch fuse sit in the base.",
   "fasteners": ["XT90, keyed (40 A continuous)"], "moves": [{"parts": ["w_batt*"], "grow": True, "t": [0, 1]}]},
  {"caption": "Daisy-chain the four wheel cartridges on CAN bus A with their 24 V feed: a 4-pin JST-GH for CAN and a 2-pin JST-VH for power at each cartridge.",
   "fasteners": ["4 × 4-pin JST-GH (CAN)", "4 × 2-pin JST-VH (24 V)"], "moves": [{"parts": ["w_wheels*"], "grow": True, "t": [0, 1]}], "dur": 2.4},
  {"caption": "Run the lidar's USB cable and the power board's leads to the plug under the mast coupling. The coupling carries 3 XT60 connectors (left arm, right arm, lift and 12 V) and a 12-pin pogo block for CAN A, the e-stop loop and the safety signals.",
   "fasteners": ["3 × XT60", "12-pin pogo block"], "moves": [{"parts": ["w_lidar*"], "grow": True, "t": [0, 0.6]}, {"parts": ["w_plug*"], "grow": True, "t": [0.3, 1]}], "dur": 2.4},
  {"caption": "Lay the lift umbilical in its drag chain beside the mast, from the coupling up to the electronics tray in the torso. It carries both arm feeds, the lift and 12 V feeds, logic power, CAN A, the e-stop loop and the lidar's USB cable.",
   "moves": [{"parts": ["w_umbilical*"], "grow": True, "t": [0, 1]}], "dur": 2.6},
 ],
}
W2 = {
 "title": "Wiring: torso, head and arms",
 "body": ["Each arm gets two CAN buses and its own 20 A branch; the head runs on CAN A and the TTL servo bus.",
          "The arm harness is a flat ribbon wound into a clock spring at every joint, so the cables bend but never twist.",
          "The cable routes are drawn simplified: the CAD has no harness geometry yet."],
 "fasteners": ["XT60 + 10-pin pogo block (arm detach plug)", "4-pin JST-GH and 2-pin JST-VH at each cartridge", "Camera flat cable to a CSI-to-USB bridge"],
 "src": ["docs/BUILD_v4.md, steps 5b and 10", "docs/rnd/electrical.md (data buses, connectors)", "docs/rnd/harness.md (harness kit, arm power, USB)"],
 "view": {"az": 45, "el": 18},
 "ghost": ["torso_shell_*", "{s}_roll_roll_link", "{s}_roll_yaw_block", "{s}_arm_upper_bone", "{s}_arm_forearm", "{s}_sh_bracket*", "head_shell_*"],
 "parts": ["w_estop*", "w_head*", "{s}_w_*"],
 "subs": [
  {"caption": "Wire the e-stop button's two channels to the electronics tray.",
   "moves": [{"parts": ["w_estop*"], "grow": True, "t": [0, 1]}]},
  {"caption": "Run the head cable up the mast in its cable chain: 24 V on a 1 A fuse, CAN A for the face screen, the TTL bus for the head servos and the head camera's USB 3 cable.",
   "fasteners": ["JST-GH"], "moves": [{"parts": ["w_head*"], "grow": True, "t": [0, 1]}], "dur": 2.6},
  {"caption": "Run each arm's harness from the electronics tray through the shoulder's clock spring to the arm's detach plug. The plug mates beside the V-band clamp with an XT60 for power and a 10-pin pogo block for two CAN pairs and USB.",
   "fasteners": ["XT60", "10-pin pogo block"], "moves": [{"parts": ["{s}_w_shoulder*"], "grow": True, "t": [0, 0.94], "rdelay": 0.06}], "dur": 2.4},
  {"caption": "From the detach plug the ribbon runs through the roll and yaw clock springs to the elbow, with a JST-GH and JST-VH daisy chain at each motor cartridge. It carries 24 V on two 16 AWG wires, two CAN pairs and a shielded USB cable.",
   "fasteners": ["4-pin JST-GH + 2-pin JST-VH per cartridge"], "moves": [{"parts": ["{s}_w_upper*"], "grow": True, "t": [0, 0.94], "rdelay": 0.06}], "dur": 2.6},
  {"caption": "The last segment crosses the elbow clock spring to the wrist and the hand: 24 V for the wrist motor, 12 V and TTL for the servos, and the camera's flat cable to a CSI-to-USB bridge on the forearm.",
   "fasteners": ["CSI-to-USB bridge board", "JST-GH"], "moves": [{"parts": ["{s}_w_fore*"], "grow": True, "t": [0, 0.94], "rdelay": 0.06}], "dur": 2.6},
 ],
}

s = old["Covers"]
s["subs"][0] = {"caption": "Fit the cover over the lift drive, then the spine pod and the back plate behind the torso.",
                "moves": [mv(["lift_cover"], [0, 0, 1], 200, (0, 0.34)), mv(["spine_pod"], [-1, 0, 0], 180, (0.36, 0.66)),
                          mv(["back_plate"], [0, -1, 0], 150, (0.68, 0.96))], "dur": 3.0}
del s["subs"][1:3]
s["parts"] = ["lift_cover", "spine_pod", "back_plate", "{s}_arm_cover_*"]
del s["subs"][1]
S[15] = s
S[16] = old["Finished robot"]
d["steps"] = [S[1], S[2], S["2b"], S[3], S[4], S[6], S[5], S[7], S[8], S[9], S[10], S[11], S[12], W1, W2, S[15], S[16]]

d["colours"].update({"bolt": "#8E969F", "cable_power": "#B4432E", "cable_signal": "#3A414C", "cable_usb": "#2D5CA8",
                     "cable_chain": "#4B515B", "cable_ribbon": "#C99A2E", "conn": "#E8E3D3"})
d["split"] = [{"part": "torso_shell", "normal": [0, 1, 0], "into": ["torso_shell_l", "torso_shell_r"]},
              {"part": "head_shell", "normal": [0, 1, 0], "into": ["head_shell_l", "head_shell_r"]}]
d["findings"] = [
  {"moving": "*_roll_cover_yaw_tpu_skirt", "other": "*_roll_yaw_can_cap", "max_mm": 2.0,
   "why": "as for the TPU skirt and the yaw can: the soft skirt flexes ≈ 1.1 mm over the can's rear cap on its way down."},
  {"moving": "*_roll_cover_yaw_tpu_skirt", "other": "*_fx_yaw_ear_*", "max_mm": 1.0,
   "why": "as for the TPU skirt and the yaw can: the soft skirt brushes two of the yaw ear-screw heads (≈ 0.3–0.4 mm) on its way down."},
  {"moving": "*_roll_cover_yaw_tpu_skirt", "other": "*_roll_ferrule_m", "max_mm": 2.0,
   "why": "as for the TPU skirt and the yaw can: the soft skirt flexes ≈ 1 mm past the arm ferrule on its way down."},
  {"moving": "liner_*", "other": "belly_*", "max_mm": 0.4,
   "why": "each wheel-well liner sits ≈ 0.8 mm into its belly quarter in the CAD; in the last 1 mm of any approach (down, out, or diagonal) "
          "the depth reads 0.14–0.26 mm over that seated overlap. A modelled overlap, not a path problem (the liner is raised 2.8 mm "
          "and dropped straight onto its seat)."},
  {"moving": "*_roll_yaw_plate_bot", "other": "*_roll_yaw_band", "max_mm": 0.5,
   "why": "the bottom plate and the band share a face with ≈ 0.2–0.4 mm of overlap in the CAD; any approach direction shows the same "
          "≈ 0.36 mm, so it is a modelled line-on-line fit, not a path problem."},
  {"moving": "*_roll_cover_roll_front", "other": "*_roll_roll_link", "max_mm": 6.5,
   "why": "same root cause as the roll motor: the static front collar sits on the motor's face inside the link's front, and the link front "
          "(stop-block / collar region) leaves no straight axial path for it (≈ 6 mm from +X)."},
  {"moving": "*_roll_roll_outflange", "other": "*_roll_roll_link", "max_mm": 1.0,
   "why": "as above: sliding in along the roll axis, the output adapter's rim catches the link's front by ≈ 0.5 mm."},
  {"moving": "*_roll_cover_yaw_tpu_skirt", "other": "*_roll_yaw_can", "max_mm": 2.0,
   "why": "the yaw hood's TPU 95A skirt is soft: in the CAD it sits ≈ 0.5 mm into the yaw can and has to stretch ≈ 1.5 mm over it on the way "
          "down. Expected for a flexible part; listed so the rigid-part check stays strict."},
  {"moving": "lift_cover", "other": "lift_*", "max_mm": 1.6,
   "why": "covers.lift_covers: the lift drive cover is a closed hood round the lift cartridge and bracket; it clears them in no straight "
          "line (≈ 1–1.5 mm from above, more from the sides). It needs a split or a slot to go on after the drive."},
  {"moving": "lift_cover", "other": "fx_lift_*", "max_mm": 1.6, "why": "as above (the cartridge's rear-cap screws inside the hood)."},
  {"moving": "lift_cover", "other": "belt_duct", "max_mm": 1.6, "why": "as above (the duct's lowest segment runs into the hood)."},
  {"moving": "mast_cap", "other": "ratchet", "max_mm": 1.5, "why": "as for the mast cap and the idler: the closed sleeve's mast opening."},
  {"moving": "mast_cap", "other": "lift_belt", "max_mm": 1.5, "why": "as for the mast cap and the idler: the closed sleeve's duct opening."},
  {"moving": "mast_cap", "other": "belt_idler", "max_mm": 6.5,
   "why": "covers.mast_cap is a closed sleeve round the head bracket and the belt idler (top plate, open below only round the mast and the "
          "belt duct): from above its top plate hits the bracket, idler and handle; from below its duct opening catches the idler by ≈ 1.7 mm. "
          "As drawn it can't go on once the idler is fitted; it needs a split or a slot (the guide brings it up the last 12 mm from below)."},
  {"moving": "*_arm_e_cassette", "other": "*_arm_upper_bone", "max_mm": 2.0,
   "why": "the elbow cassette goes in from below (BUILD_v4 step 6), but its outboard plate (y 301–312 on the left arm) catches the upper "
          "bone's bottom opening by ≈ 1–1.8 mm while it is 85–95 mm below its seat; no 2 mm sideways shift clears it. The opening needs "
          "≈ 2 mm more room on that side (the upper bone mesh is also not watertight in the export: depths near it are approximate)."},
  {"moving": "*_roll_roll_gim_housing", "other": "*_roll_roll_link", "max_mm": 30.0,
   "why": "inline roll (roll.py says the motor slides into the link from +X): moved 3 mm out along the roll axis the GIM8108 housing already "
          "overlaps the roll link by ≈ 9 cm³ (x 25–53, the cup / side block round the motor's rear), and at 60–100 mm its front still hits the "
          "link's front (x 113–129, z 788–807, the stop-block / collar region). The link needs an open path for the motor."},
  {"moving": "*_roll_yaw_flange", "other": "*_roll_yaw_shaft", "max_mm": 8.0,
   "why": "the yaw flange's hollow hex spigot (roll.yaw_flange) overlaps the yaw shaft solid by ≈ 1.1 cm³ at its seat: the socket it "
          "goes into isn't cut in the shaft, so the flange can't be shown going on without passing through it."},
  {"moving": "belly_*", "other": "w*_pod", "max_mm": 1.2,
   "why": "covers.base_frame cuts the belly pan round the pod solid with zero clearance; in the export a lip of the pan stays over "
          "each pod plate's foot (≈ 1 mm), so the pan cannot pass the pod plates from below, above or the side. Needs a clearance cut "
          "(e.g. the pod plates grown 0.5 mm before the subtraction)."},
]
d["cables"] = [
  {"name": "w_batt", "type": "power", "route": [["battery", "+x", [0, 10, 0]], [100, -30, 92], ["power_board", "top", [0, 0, 2]]], "conn": [[0, [8, 16, 12]], [-1, [10, 12, 8]]]},
  {"name": "w_wheels", "type": "signal", "route": [["power_board", "top", [-20, 10, 2]], [40, -100, 124], [104, -40, 124], [104, 40, 124], [40, 100, 124], [-40, 100, 124],
                                                   [-104, 40, 124], [-104, -20, 124]],
   "conn": [[1, [10, 6, 6]], [3, [6, 10, 6]], [5, [10, 6, 6]], [-1, [6, 10, 6]]]},
  {"name": "w_lidar", "type": "usb", "route": [["lidar", "bot", [0, 0, -4]], [120, 0, 142], [40, 8, 138], ["plug", "bot", [0, 8, -2]]]},
  {"name": "w_plug", "type": "power", "route": [["power_board", "top", [10, 20, 2]], [60, -30, 120], [10, -15, 136], ["plug", "bot", [0, -8, -2]]], "conn": [[-1, [24, 30, 8]]]},
  {"name": "w_umbilical", "type": "chain", "route": [["plug", "top", [0, 0, 2]], [-20, 42, 200], [-50, 46, 260], [-50, 46, 640], [-20, 46, 700], ["e_tray", "top", [0, 40, 4]]]},
  {"name": "w_estop", "type": "signal", "route": [["e_tray", "top", [-10, 30, 4]], [20, 60, 800], ["estop", "bot", [0, 0, -2]]]},
  {"name": "w_head", "type": "signal", "route": [["e_tray", "top", [0, -40, 4]], [-10, -40, 850], [-40, -36, 1000], [-40, -36, 1200], ["pan_sleeve", "bot", [0, -10, 2]],
                                                 ["yoke", "c"], ["head_shell_l", "bot", [10, 0, 30]]], "conn": [[-1, [12, 10, 6]]]},
  {"name": "{s}_w_shoulder", "type": "ribbon", "arm": True,
   "route": [["e_tray", "top", [10, 50, 4]], [40, 100, 760], ["{s}_sh_bracket_wall_spring_ring", "c"], ["{s}_roll_ferrule_m", "top", [0, 0, 10]]],
   "conn": [[-1, [16, 10, 14]]]},
  {"name": "{s}_w_upper", "type": "ribbon", "arm": True,
   "route": [["{s}_roll_ferrule_m", "top", [0, 0, 10]], ["{s}_roll_roll_spring_ring", "c"], ["{s}_roll_yaw_spring_ring", "c"], ["{s}_arm_cf_neck", "c"],
             ["{s}_arm_e_can", "c"]], "conn": [[1, [8, 8, 8]], [2, [8, 8, 8]], [-1, [10, 8, 8]]]},
  {"name": "{s}_w_fore", "type": "ribbon", "arm": True,
   "route": [["{s}_arm_e_can", "c"], ["{s}_arm_enc_pcb", "c"], ["{s}_arm_cf_fore", "c"], ["{s}_arm_wrist_can", "c"], ["{s}_arm_hand_palm", "c"],
             ["{s}_arm_hand_wrist_cam", "c"]], "conn": [[2, [22, 14, 8]], [-1, [8, 8, 6]]]},
]
one = lambda x: json.dumps(x, ensure_ascii=False)


def fmt(x, ind=0, key=None):
    """Indented structure, each move and each short list on one line."""
    pad = "  " * ind
    if isinstance(x, dict):
        if key in ("from", "view") or (len(one(x)) < 100 and not any(isinstance(v, (dict, list)) and len(one(v)) > 60 for v in x.values())):
            return one(x)
        return "{\n" + ",\n".join(f'{pad}  {one(k)}: {fmt(v, ind + 1, k)}' for k, v in x.items()) + "\n" + pad + "}"
    if isinstance(x, list):
        if key == "moves":
            return "[\n" + ",\n".join(pad + "  " + one(v) for v in x) + "\n" + pad + "]" if x else "[]"
        if all(not isinstance(v, (dict, list)) for v in x) and len(one(x)) < 110:
            return one(x)
        return "[\n" + ",\n".join(pad + "  " + fmt(v, ind + 1) for v in x) + "\n" + pad + "]"
    return one(x)


open(p, "w").write(fmt(d) + "\n")
assert json.load(open(p)) == d
print(len(d["steps"]), "steps,", sum(len(x["subs"]) for x in d["steps"]), "sub-steps")
