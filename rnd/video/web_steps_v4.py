"""Builds rnd/video/web_steps.json (guide v5 since 2026-11-29; the file name is kept) from the v3 file, so re-runs are idempotent:

    git show 54932aa:rnd/video/web_steps.json > /tmp/steps_v3.json
    python rnd/video/web_steps_v4.py rnd/video/web_steps.json /tmp/steps_v3.json

v4 = v3 plus
* W24a (docs/rnd/W24a_guide_patch.py): the roll rear plate (roll_gim_housing_plate), the spring-ring bar screws, the mast cap
  as two halves; the design-findings list emptied (rule 7a: the guide must reach 0 interferences with no findings);
* W24b (docs/rnd/base_fasteners.md, "Build guide changes"): steps 1–5 restructured round the real base fasteners (belly as
  the build plate, pods screwed from below, hub/motor on the bench, wheel-side shaft ties, deck joined on the bench then
  lowered, deck-top screws, rim, lidar and ring clips, coupling screws), the battery service procedure as a note;
* W24c (docs/rnd/harness_build.md): the v3 simplified cables are gone. The pre-wire, plug and hook-up sub-steps are NOT
  written here: web_assembly.py inserts them at build time from docs/rnd/harness_guide.json, anchored by "hx" (each v4
  step / sub-step names the v3 step title / sub-step index it stands for, which is how harness_guide.json counts), so a
  regenerated harness file lands in the guide without editing this script.

v5 = v4 plus W25d / W30a in the base steps (no standoffs, liner or skirt screws; the chassis plate before the deck; the
coupling's M5 × 50 into the plate), and the "v5" section: W25b's rack1 gripper with its own fasteners, W26a's shoulder ties,
electronics deck, elbow and wrist clock springs, head bracket M5, D33 counts; the clock-spring spirals and the harness checked
as parts (web_assembly_check.py).

Fastener counts in captions are templates ({fx:key}, {each:key}, {eachn:key}, {n:key}, ...) that web_assembly.py fills from
fasteners.json, so a re-export picks up a changed base fastener count."""
import copy
import math
import json
import sys

p_out, p_base = sys.argv[1], sys.argv[2]
d = json.load(open(p_base))
for s in d["steps"]:                                       # anchors for harness_guide.json (v3 numbering)
    s["hx"] = s["title"]
    for k, sub in enumerate(s["subs"]):
        sub["hx"] = k
st = {s["title"]: s for s in d["steps"]}


def mv(parts, frm, dist, t=(0, 1), **kw):
    m = {"parts": parts, "from": frm, "dist": dist, "t": list(t)}
    m.update(kw)
    return m


def fx(parts, t=(0, 0.75), stagger=0.06, dist=14, spin=720, **kw):
    return mv(parts, "axis", dist, t, stagger=stagger, spin=spin, **kw)


def appear(parts, t=(0, 0.01), **kw):
    return mv(parts, [0, 0, 1], 0, t, **kw)


W = (0, 90, 180, 270)
CST = (45, 135, 225, 315)

# ================================================================================================================ W24a
s8 = st["Shoulder roll"]
s8["parts"].insert(s8["parts"].index("{s}_roll_roll_gim_housing") + 1, "{s}_roll_roll_gim_housing_plate")
sub = s8["subs"][1]
sub["moves"].insert(1, mv(["{s}_roll_roll_gim_housing_plate"], [-1, 0, 0], 80, (0.5, 0.64), frame="pitch", rdelay=0.04))
sub["moves"][2]["t"] = [0.66, 0.9]
sub["caption"] = ("Fit the roll motor inside the roll link from the front, in line with the shoulder, so it drives the arm directly "
                  "with no belt; the 8 steel sleeves are already pressed into the link's floor. Then fit the metal rear plate from "
                  "behind and screw the motor in through the plate and the sleeves with {n:roll_motor/2} M4 × 25 countersunk screws.")
sub["fasteners"] = ["Motor: {n:roll_motor/2} × M4 × 25 countersunk through the rear plate and the pressed-in sleeves"]
sub["dur"] = 3.0
s8.pop("note", None)
s8["body"][1] = "The roll motor fits inside the roll link, in line with the shoulder: a direct drive with no belt. A separate metal rear plate and 8 pressed-in sleeves bolt it in."
s8["fasteners"][0] = "Motor: 8 × M4 × 25 countersunk through the rear plate"

# 8.1: the V-band clamp is drawn in the CAD since W22a (inside the ferrule_m solid; web_export_cad exports it as its own
# part, <side>_roll_vband_clamp, and the guide's stand-in ring is gone). A closed band can't pass the pitch hub's flange, so
# the ferrule goes on first and the clamp closes round both flanges: cut through the detach axis into its two halves, each
# coming in square to the cut (no point of a half ever passes inside its seated radius on that path). Only 6 mm: the clamp
# (r 73.4) sits in the torso's side dish (r 80, PIP_DETACH_FIT=recess), so each half closes from inside the dish.
#
# 7.3: the torso halves slide on along y, but the pitch hub's flange (r 45.5) and the outer wall's spring ring (r 46.5)
# reach ≈ 1.7–2.7 mm past the plane of the torso's flat front face at the port (x 103.8 at the port edge): straight in,
# that face sweeps through them (W24a "7.2 torso halves × pitch hub 0.2–0.6 mm"). Each half comes in 1.3 mm forward of its
# seat, then settles back (forward room is ≈ 2 mm, to the outer-wall screw heads; the port has 3.5–4.5 mm at the back).
# Left for the CAD owners: the spring ring's rim (r 46.5) overlaps the torso's front face in the seated CAD itself
# (47.8 mm³ a side, x 103.8–106.5, y ±174.5–177), so no path can seat the halves without that contact.
s7 = st["Torso"]
s7["note"] = ("In the CAD the rim of each shoulder's pitch clock-spring ring pokes up to 2.7 mm through the torso's flat front face at the shoulder port, "
              "so the halves can't seat without touching it (the check's one contact). Each half also comes in 1.3 mm forward of its seat to clear the pitch hub.")
sub = s7["subs"][1]
sub["moves"] = [m for m in sub["moves"] if m["parts"] not in (["torso_shell_l"], ["torso_shell_r"])] + [
    mv(["torso_shell_l"], [0, 1, 0], 300, (0.35, 0.9)), mv(["torso_shell_r"], [0, -1, 0], 300, (0.35, 0.9)),
    mv(["torso_shell_l", "torso_shell_r"], [1, 0, 0], 1.3, (0.9, 1.0), exact=True)]
s8["parts"] = [q for q in s8["parts"] if q != "{s}_fx_vband_*"] + ["{s}_roll_vband_clamp*"]
s8["subs"][0]["moves"] = [mv(["{s}_roll_ferrule_m", "{s}_roll_roll_link"], [0, 1, 0], 260, (0, 0.6), rdelay=0.04),
                          mv(["{s}_roll_vband_clamp_a"], [0, 0, 1], 6, (0.62, 0.92), exact=True, rdelay=0.04),
                          mv(["{s}_roll_vband_clamp_b"], [0, 0, -1], 6, (0.64, 0.94), exact=True, rdelay=0.04)]
s8["subs"][0]["caption"] = ("Slide the roll link's ferrule onto the pitch hub, then close the V-band clamp round the two ferrules' flanges "
                            "and fold its lever down. This one clamp holds the whole arm on, so an arm comes off in one move.")
s8["subs"][0]["dur"] = 2.8
d["split"].append({"part": "{s}_roll_vband_clamp", "normal": [0, 0, 1], "origin_of": "{s}_roll_ferrule_m",
                   "into": ["{s}_roll_vband_clamp_a", "{s}_roll_vband_clamp_b"]})

# the gripper sub-step takes every hand part no other move names, so a redrawn hand (W23a, in progress) needs no edit here
s12 = st["Forearm, wrist and hand"]
s12["subs"][3]["moves"][0]["parts"] = ["{s}_arm_hand_*"]
s12["subs"][3]["moves"][0]["rest"] = True

s10 = st["Roll clock spring and elbow cassette"]
s10["subs"][0]["caption"] = ("Fit the roll clock spring, a wound ribbon cassette that carries the cables across the joint: its hub on the "
                             "clevis arm, then the static ring with its bar (one print) and the roll encoder board on its bridge; "
                             "screw the bar to the link's stub with 2 M3 countersunk screws from the front.")
s10["subs"][0]["fasteners"] = ["Spring-ring bar to the link's stub: 2 × M3 × 10 countersunk into heat-set inserts (not drawn)"]
s10["body"][0] = "The roll clock spring's hub screws to the clevis arm, and its static ring, printed in one piece with its bar, to the roll link's stub; the ribbon inside carries the cables across the joint."
s10["fasteners"] = ["Spring-ring bar: 2 × M3 × 10 countersunk", "Seat caps: 2 × M4 and 2 × M3"]

s13 = st["Head"]
s13["parts"] = ["mast_cap_*" if q == "mast_cap" else q for q in s13["parts"]]
sub = s13["subs"][0]
sub["caption"] = ("Close the two mast cap halves round the top bracket, the belt idler and the mast from the sides and join them with "
                  "2 M3 screws, then fit the pan motor sleeve on top.")
sub["moves"] = [mv(["mast_cap_l"], [0, 1, 0], 120, (0, 0.4)), mv(["mast_cap_r"], [0, -1, 0], 120, (0.05, 0.45)),
                mv(["pan_sleeve"], [0, 0, 1], 200, (0.5, 1))]
sub["fasteners"] = ["Mast cap halves: 2 × M3 × 16 into heat-set inserts", "Head screws (not drawn: no position in the CAD yet)"]
s13["fasteners"] = ["Mast cap halves: 2 × M3 × 16 into heat-set inserts"]

s9 = st["Yaw stage and upper arm"]                         # W24a fixed the flange socket: only the true notes stay
s9["note"] = ("The guide fits the yaw motor cartridge and hood after the stage is mounted, because the rear arm has to pass where the "
              "cartridge sits; the hood clears the rear arm by coming down 8 mm behind its seat and then sliding forward. Four of the "
              "yaw ear screws can only be reached with a ball-end driver.")
# the leads pre-wired on the bench-built stage (shoulder node, yaw encoder: harness_build.md) ride with it when it is mounted
for m in s9["subs"][4]["moves"][1:3]:
    m["parts"] = m["parts"] + ["h_{S}-SND*", "h_{S}-YEN*"]
d["findings"] = []                                         # rule 7a: nothing may be excused

# ================================================================================================================ W24b
BASE_SRC = ["docs/rnd/base_fasteners.md (W24b: every base joint, its fastener, load case and tool access)", "docs/BUILD_v4.md, steps 4c and 9"]
s1 = {
 "title": "Belly, wheel pods and electronics", "hx": "Wheel pods, belly and battery",
 "body": ["The 3 mm belly pan is the build plate: four quarters split on the wheel axes, with an opening in the middle for the battery tray.",
          "The four wheel pods stand on the belly in a plus shape, one pointing forward, and are screwed to it from below. Each pod holds a 40 mm shaft in two bearings, so wheel loads never reach the motor's bearing.",
          "Set every heat-set insert in its printed part on the bench first: the pods carry theirs for the deck and belly screws.",
          "Each module is pre-wired as it is built, from the CAD harness: power leads red, signal grey, USB blue, flat ribbons amber, "
          "base trunks violet, with a white label sleeve behind each connector. A parked connector waits just short of its grey socket and slides in when it is plugged."],
 "fasteners": ["Pods to the belly: {fx:base_pod_belly} countersunk ({each:base_pod_belly} per pod)",
               "Electronics tray: {fx:base_electronics} from the tray top into inserts in {n:base_electronics} printed belly posts",
               "Power board: on {n:base_power_board_ins} printed posts, the strip's {fx:base_power_board} and 4 M3 × 49.4 stack spacers",
               "K1 contactor: {fx:base_k1}; power bracket (F1, R5): {fx:base_power_bracket} countersunk from below; clamp plates: {fx:base_clamp} countersunk from below",
               "Heat-set inserts set first: {n:base_pod_deck_ins+base_pod_belly_ins} in the pods, {n:base_battery_ins+base_electronics_ins} in the belly"],
 "src": BASE_SRC,
 "parts": ["belly_[0-3]", "fx_base_battery_ins_*", "w[0-9]*_pod", "fx_base_pod_deck_ins_*", "fx_base_pod_belly_*",
           "w[0-9]*_shaft", "fx_base_wheel_ins_*", "base_electronics", "fx_base_electronics_*", "power_board", "fx_base_power_board_*",
           "power_k1", "fx_base_k1_*", "power_bracket", "fx_base_power_bracket_*", "fx_base_bracket_bench_*", "power_clamp_*",
           "fx_base_clamp_[0-9]*", "fx_base_clamp_bench_*"],   # W38a: the W36c chassis power parts
 "view": {"az": 35, "el": 32},
 "subs": [
  {"hx": 1, "caption": "Lay the four belly pan quarters on the bench as the build plate, their inserts for the battery tray and the electronics tray's posts already set.",
   "moves": [mv(["belly_[0-3]", "fx_base_battery_ins_*", "fx_base_electronics_ins_*", "fx_base_power_board_ins_*", "fx_base_k1_ins_*"], [0, 0, 1], 140, (0, 0.8),
                per="^(belly_\\d|fx)", stagger=0.04)], "dur": 2.4},   # W38a: + the board posts' and K1 bosses' inserts (set in the belly)
  {"hx": 0, "caption": "Stand the four wheel pods on the belly in a plus shape, one pointing forward, and screw each to the belly from "
                       "below with {eachn:base_pod_belly} countersunk screws into the inserts in its plate feet.",
   "fasteners": ["Pods to the belly: {fx:base_pod_belly} countersunk", "Inserts already set in each pod: {eachn:base_pod_deck_ins} × M5 (deck), {eachn:base_pod_belly_ins} × M3 (belly)"],
   "moves": [mv(["w*_pod", "fx_base_pod_deck_ins_*", "fx_base_pod_belly_ins_*"], [0, 0, 1], 200, (0, 0.6),
                per="^(?:.*_)?(w\\d+)_", stagger=0.05),
             fx(["fx_base_pod_belly_w*"], (0.6, 0.86), 0.006)], "dur": 3.0},
  {"caption": "Slide each 40 mm wheel shaft into its pod's two bearings from outboard. Its flange carries the {eachn:base_wheel_ins} M5 inserts for the wheel.",
   "moves": [mv(["w*_shaft", "fx_base_wheel_ins_*"], "radial", 160, (0, 0.82), per="^(?:.*_)?(w\\d+)_", stagger=0.06, exact=True)], "dur": 2.4},
  {"hx": 2, "caption": "Set the base electronics tray in its diagonal bay on its {n:base_electronics} printed belly posts and screw it down from the tray top "
                       "with {n:base_electronics} M3 × 8 screws, then the power board (its heatsink bars and 4 stack spacers fitted on the bench) "
                       "onto its {n:base_power_board_ins} printed posts: the spacers screw by hand into the 4 stack posts, the strip's post takes an M3 × 8.",
   "fasteners": ["Electronics tray: {fx:base_electronics} from the tray top into the posts' inserts (no standoffs)",
                 "Power board: the strip's M3 × 8 ({fx:base_power_board}); its 4 M3 × 49.4 stack spacers into the other posts' inserts"],
   "moves": [mv(["base_electronics"], [0, 0, 1], 200, (0, 0.45), exact=True), fx(["fx_base_electronics_[0-9]*"], (0.45, 0.7), 0.03),
             mv(["power_board"], [0, 0, 1], 200, (0.4, 0.75)), fx(["fx_base_power_board_[0-9]*"], (0.75, 0.95), 0.03)], "dur": 3.2},
  # W38a (W36c's guide list): the chassis power parts, each a bench sub-assembly, before the wheel cartridges
  {"caption": "Bolt the K1 contactor in the rear-right corner cell to its two belly bosses with {fx:base_k1} M4 × 12 screws. Lower the power bracket "
              "(F1's fuse holder and the R5 pre-charge resistor fitted on the bench) into the rear-left cell and the two aluminium clamp plates "
              "(R1–R3, R7 and TH1 fitted on the bench) either side of the electronics tray, then screw them from below: "
              "{n:base_power_bracket} and {n:base_clamp} countersunk screws.",
   "fasteners": ["K1: {fx:base_k1} into the belly bosses' inserts", "Power bracket: {fx:base_power_bracket} countersunk from below into its floor's inserts "
                 "(bench: F1 and R5, {n:base_bracket_bench} × M3 into the bracket's inserts)",
                 "Clamp plates: {fx:base_clamp} countersunk from below into the tapped feet (bench: the resistors and TH1, {n:base_clamp_bench} × M3 into the tapped webs)"],
   "moves": [mv(["power_k1"], [0, 0, 1], 150, (0, 0.25)), fx(["fx_base_k1_[0-9]*"], (0.25, 0.4), 0.03),
             mv(["power_bracket", "fx_base_bracket_bench_*", "fx_base_power_bracket_ins_*"], [0, 0, 1], 150, (0.3, 0.55)),
             mv(["power_clamp_*", "fx_base_clamp_bench_*"], [0, 0, 1], 150, (0.5, 0.75)),
             fx(["fx_base_power_bracket_[0-9]*", "fx_base_clamp_[0-9]*"], (0.78, 0.96), 0.03)], "dur": 4.0},
 ]}

CART = lambda a: [f"w{a}_can", f"w{a}_motor", f"w{a}_hub", f"w{a}_torque_hanger", f"fx_base_motor_can_w{a}_*", f"fx_base_hub_motor_w{a}_*",
                  f"fx_base_tie_ins_w{a}_*", f"fx_base_hanger_ins_w{a}_*"]   # v5: the wheel leads are laid after the cartridges are in
s2 = {
 "title": "Wheel motors, battery and casters", "hx": "Wheel motors and casters",
 "body": ["Each wheel cartridge is built on the bench: the motor goes into its printed can, and the wheel hub is bolted to the motor's output.",
          "The cartridge goes in can first, inboard of its pod, and slides out along the wheel axis until the hub meets the shaft in the pod's "
          "inner window; its torque hanger sits on the pin. The shaft is then tied to the hub from the wheel side.",
          "The 6S battery goes in from below in its tray, the same way it comes out for service. The four lockable ball casters are built on the bench, "
          "then stand in their guides on the belly; the two ballast cradles go in at the back."],
 "fasteners": ["Motor into its can: {fx:base_motor_can} ({each:base_motor_can} per motor)", "Hub onto the motor output: {fx:base_hub_motor}, threadlocker",
               "Shaft to hub: {fx:base_tie} from the wheel side", "Battery tray: {fx:base_battery} countersunk",
               "Caster foot: {fx:base_caster_foot}; guide rods: {fx:base_caster_rod}; solenoids: {fx:base_solenoid}"],
 "src": BASE_SRC + ["docs/BUILD_v4.md safety notes", "docs/RND_LOG.md, loop notes on casters and ballast"],
 "caution": st["Wheel pods, belly and battery"]["caution"],
 "note": ("Lift the upper core off (cam lever and plug), lift the ballast bars out, tip the base (about 9 kg) on its side "
          "on a mat, undo the {n:base_battery} countersunk M3 screws of the battery tray with a 2.5 mm key, lower the tray with the pack and "
          "unplug the XT90. No wheel module, hanger or the deck has to come off."),
 "note_lead": "Battery service: ",
 "parts": ["w[0-9]*_can", "w[0-9]*_motor", "w[0-9]*_hub", "w[0-9]*_torque_hanger", "fx_base_motor_can_*", "fx_base_hub_motor_*", "fx_base_tie_*",
           "fx_base_hanger_ins_*", "belly_4", "battery", "fx_base_battery_[0-9]*", "caster*", "fx_base_caster_foot_*", "fx_base_caster_rod_*",
           "fx_base_solenoid_*", "fx_base_caster_deck_nut_*", "ballast_cradle_*", "fx_base_cradle_ins_*"],
 "view": {"az": 35, "el": 34},
 "subs": [
  {"hx": 0, "caption": "On the bench, slide each motor into its printed can and fix it with {eachn:base_motor_can} M3 × 8 low-head screws, then "
                       "bolt the wheel hub to the motor's output with {eachn:base_hub_motor} M3 × 12 screws and threadlocker.",
   "fasteners": ["Motor into its can: {fx:base_motor_can} low-head (DIN 7984)", "Hub onto the output: {fx:base_hub_motor}, threadlocker; the hub carries the {eachn:base_tie_ins} M4 inserts for the shaft ties"],
   "moves": [appear(["w*_can"]), mv(["w*_motor"], "radial", 70, (0, 0.35), per="^(w\\d+)_", stagger=0.04),
             fx(["fx_base_motor_can_*"], (0.35, 0.55), 0.01),
             mv(["w*_hub", "fx_base_tie_ins_*"], "radial", 90, (0.5, 0.75), per="^(?:.*_)?(w\\d+)_", stagger=0.03),
             fx(["fx_base_hub_motor_*"], (0.75, 0.95), 0.008)], "dur": 3.4},
  {"hx": 1, "caption": "Fit the torque pin and hanger, then lower each cartridge, can pointing inward, 22 mm inboard of its seat to 24 mm above it, "
                       "slide it 22 mm out along the wheel axis (the hub passes under the pod's top bridge) and lower it the last 24 mm, the hub "
                       "against the shaft's end. Then tie the shaft to the hub with {eachn:base_tie} M4 × 55 screws from the wheel side.",
   "fasteners": ["Shaft to hub: {fx:base_tie}, threadlocker, from the wheel side"],
   # W38a (the real slide, rnd/assembly_seq.py BASE_GUIDE_CHANGES): the hub (boss to r 148) must pass inboard of the pod bridge's inner
   # edge (r 128, z >= 137) while it is higher than the bridge's underside, so: down at 22 mm inboard to 24 mm over the seat (hub top
   # z 135 < 137), out 22 mm, down 24 mm. The hub / shaft joint is a face joint (no spigot: 0 mm engagement, the 2 ties locate it), so
   # the bridge, not an engagement depth, sets the slide. At 24 mm up the w270 can's underside (z 56.9) clears the power board strip's
   # studs (z 53.6) while it is over them; the straight 32 mm animation slide ran it through the strip.
   "moves": [m for i, a in enumerate(W) for m in (
                 mv(CART(a), [0, 0, 1], 216, (0.04 * i, 0.32 + 0.04 * i), exact=True),
                 mv(CART(a), "-radial", 22, (0.34 + 0.04 * i, 0.48 + 0.04 * i), exact=True),
                 mv(CART(a), [0, 0, 1], 24, (0.5 + 0.04 * i, 0.64 + 0.04 * i), exact=True))] +
            [fx(["fx_base_tie_w*"], (0.8, 0.96), 0.006)], "dur": 3.8},
  {"hx": "Wheel pods, belly and battery#3",
   "caption": "With the base on blocks, lift the 6S battery in its tray up into the centre bay from below, under its hook-and-loop strap, and "
              "screw the tray in with {fx:base_battery} countersunk screws: the same way it comes out for service.",
   "fasteners": ["Battery tray: {fx:base_battery} countersunk into the quarters' inserts", "25 mm hook-and-loop strap"],
   "moves": [mv(["belly_4", "battery"], [0, 0, -1], 160, (0, 0.65), exact=True), fx(["fx_base_battery_[0-9]*"], (0.68, 0.95), 0.03)],
   "dur": 2.8, "view": {"az": 35, "el": 6}},
  {"hx": 2, "caption": "On the bench, screw each caster's foot to its top plate with {eachn:base_caster_foot} M4 × 12 and its two guide rods "
                       "with {eachn:base_caster_rod} M4 × 10, and the lock solenoid to its guide with {eachn:base_solenoid} M3 × 6; push the square nuts into the guide's side slots.",
   "fasteners": ["Caster foot: {fx:base_caster_foot}", "Guide rods: {fx:base_caster_rod}", "Lock solenoids: {fx:base_solenoid}", "Square nuts: {n:base_caster_deck_nut} × M4 (DIN 562)"],
   "moves": [appear(["caster*_unit", "fx_base_caster_foot_ins_*"]),
             fx(["fx_base_caster_rod_*"], (0.03, 0.28), 0.02), fx(["fx_base_caster_foot_caster*"], (0.25, 0.5), 0.01),
             mv(["caster*_guide"], [0, 0, 1], 120, (0.5, 0.7), per="^(caster\\d+)_", stagger=0.01, exact=True),
             fx(["fx_base_solenoid_*"], (0.7, 0.85), 0.01)] +
            [mv([f"fx_base_caster_deck_nut_{io}_caster{a}_*"], [sg * math.cos(math.radians(a)), sg * math.sin(math.radians(a)), 0], 12,
                (0.84, 0.98), exact=True) for a in CST for io, sg in (("o", 1), ("i", -1))], "dur": 3.4},
  {"hx": 3, "caption": "Stand each caster in its guide on the belly, from above, the ball through the belly's opening.",
   "moves": [mv([f"caster{a}_*", f"fx_base_*caster{a}_*"], [0, 0, 1], 200, (0.05 * i, 0.75 + 0.05 * i), exact=True) for i, a in enumerate(CST)],
   "dur": 2.6},
  {"hx": 4, "caption": "Set the two ballast cradles at the back of the base, their inserts set for the deck screws.",
   "moves": [mv(["ballast_cradle_*", "fx_base_cradle_ins_*"], [0, 0, 1], 260)]},
 ]}
# the solenoid screws are named by their caster (fx_base_solenoid_caster45_NNN), so "fx_base_*caster45_*" carries them too

s3 = {
 "title": "Wheels, skirt, chassis plate and deck", "hx": "Wheels, skirt and deck",
 "body": ["A liner lines each wheel well. It needs no screws: the pod bosses, the skirt, the belly and the deck hold it.",
          "The skirt quarters' bottom pegs drop into holes in the belly. A 3 mm aluminium chassis plate lies on the pods and hangers under the deck "
          "and carries the mast's load to the pods; the pod, hanger and coupling bolts clamp it.",
          "The ribbed deck is printed in four quarters, joined on the bench upside down, and lowered over the plate as one piece. Everything below "
          "the deck hangs on screws driven from the deck top into inserts set from below. The rim's screws also hold the skirt's top tabs."],
 "fasteners": ["Liners: no screws", "Wheels: {fx:base_wheel} ({each:base_wheel} per wheel)", "Skirt bottom pegs: no screws",
               "Chassis plate: no screws of its own (clamped by the pod, hanger and coupling bolts)",
               "Deck seams: {fx:base_seam} + {n:base_seam_nut} nuts", "Pods to the deck: {fx:base_pod_deck} + washers",
               "Torque hangers: {n:base_hanger/w0+base_hanger/w90+base_hanger/w270} × M5 × 20 + washers", "Caster guides: {fx:base_caster_deck} + washers",
               "Ballast cradles: {fx:base_cradle}", "Rim (also holds the skirt top tabs): {fx:base_rim} countersunk"],
 "src": BASE_SRC + ["docs/rnd/assembly.md (print fit)", "docs/rnd/fea_deck.md (W30a chassis plate)", "docs/RND_LOG.md, W25d and W30a"],
 "view": {"az": 35, "el": 30},
 "parts": ["liner_*", "w[0-9]*_wheel", "fx_base_wheel_w*", "skirt*", "fx_base_clip_ins_*", "fx_base_rim_ins_*", "deck_plate*", "deck*",
           "fx_base_seam_*", "fx_base_rim_*", "fx_base_lidar_ins_*", "fx_base_pod_deck_w*", "fx_base_hanger_w0_*",
           "fx_base_hanger_w90_*", "fx_base_hanger_w270_*", "fx_base_caster_deck_caster*", "fx_base_cradle_cradle_*", "rim",
           "logic_board", "power_board_ribbon*", "fx_base_logic_board_*"],   # W38a: the W31a logic board after the first half of the hook-up
 "subs": [
  {"hx": 0, "caption": "Slide a liner into each wheel well from outside, over the wheel shaft. It needs no screws: the pod bosses, skirt, belly and deck capture it.",
   "moves": [mv(["liner_*"], "radial", 200, (0, 0.9), per="^(liner_w\\d+)", stagger=0.04)], "dur": 2.4},
  {"hx": 1, "caption": "Fit each 6-inch omni wheel on its shaft flange, inside its liner, with {eachn:base_wheel} M5 × 55 screws; turn the wheel to reach each bolt.",
   "fasteners": ["Wheels: {fx:base_wheel} into the flange inserts"],
   "moves": [mv(["w*_wheel"], "radial", 200, (0, 0.6), per="^(w\\d+)_", stagger=0.05), fx(["fx_base_wheel_w*"], (0.62, 0.95), 0.004)], "dur": 3.0},
  {"hx": 2, "caption": "Fit the four skirt quarters round the sides: their bottom pegs drop into the belly's holes, no screws. Their top tabs carry the rim's inserts.",
   "fasteners": ["Skirt: no screws (bottom pegs into the belly; the top tabs are held by the rim screws)", "Inserts already set in each quarter: {eachn:base_rim_ins} × M3 (rim, top tabs), {eachn:base_clip_ins} × M3 (light-ring clips)"],
   "moves": [mv(["skirt*", "fx_base_rim_ins_*", "fx_base_clip_ins_*"], [0, 0, 1], 260, (0, 0.9), per="^(?:.*_)?(skirt\\d)", stagger=0.04)], "dur": 2.6},
  # hx 3 (v3: the deck): the base hook-up and its plugs come before the plate, which closes the bay from above. W38a: the hook-up
  # is split round the W31a logic board: its anchor (hx 3) is now the logic-board sub, so the hook-up's lugs and plugs under the board
  # (J24-J27, J11 / J12, J20 / J21 ...) go first; the logic-board headers (J13-J18: B-ESB -> J15) are plugged after it, before the plate
  # (hx 30, rnd/harness.py plug_at)
  {"hx": 3, "caption": "Plug the 26-way ribbon onto the power board's J30, lower the logic board onto the 4 spacers and screw it down with {fx:base_logic_board} "
                       "M3 × 6 screws, then fold the ribbon over the leg's edge onto J31. Plug K1's coil lead into J13 and TH1's lead into J17.",
   "fasteners": ["Logic board: {fx:base_logic_board} into the stack spacers", "Ribbon: IDC sockets on J30 (power) and J31 (logic)"],
   "moves": [mv(["power_board_ribbon"], [0, 0, 1], 120, (0, 0.25)), mv(["logic_board"], [0, 0, 1], 140, (0.28, 0.62)),
             fx(["fx_base_logic_board_*"], (0.62, 0.8), 0.03), mv(["power_board_ribbon_top"], [0, 0, 1], 60, (0.82, 1.0))], "dur": 3.4},
  {"hx": 30, "caption": "Lay the aluminium chassis plate on the pods and the torque hangers' flanges, its holes over theirs. It has no screws of its own: "
              "the pod, hanger and coupling bolts clamp it, and the coupling's screws thread into it.",
   "fasteners": ["Chassis plate: 3 mm 6061, clamped by the pod, hanger and coupling bolts (the coupling's M5 thread into it)"],
   "moves": [mv(["deck_plate*"], [0, 0, 1], 220, (0, 0.9))], "dur": 2.4, "view": {"az": 35, "el": 50}},
  {"caption": "Lay the four ribbed deck quarters upside down on the bench and join them along the two front seams with {fx:base_seam} "
                       "screws and nuts in the lugs' hex pockets. The deck's inserts for the lidar are set first.",
   "fasteners": ["Deck seams: {fx:base_seam} + {n:base_seam_nut} M4 nuts", "Inserts already set in the deck: {n:base_lidar_ins} × M3 (lidar)"],
   "moves": [appear(["fx_base_lidar_ins_*"]),
             appear(["deck[0-9]*"]),
             fx(["fx_base_seam_nut_*"], (0.4, 0.62), 0.02, dist=10, spin=0), fx(["fx_base_seam_[0-9]*"], (0.62, 0.92), 0.02)],
   "dur": 3.0, "view": {"az": 35, "el": 50}},
  {"caption": "Lower the joined deck over the chassis plate as one piece: its underside pocket locates it on the plate, over the pods, hangers, caster guides, cradles and skirt tabs.",
   "moves": [mv(["deck[0-9]*", "fx_base_lidar_ins_*", "fx_base_seam_*"], [0, 0, 1], 420, (0, 0.9), exact=True)],
   "dur": 2.6},
  {"caption": "From the deck top, screw down the pods ({eachn:base_pod_deck} M5 each, through the chassis plate), three torque hangers (2 M5 each; the rear one waits for the "
              "mast coupling), the caster guides ({eachn:base_caster_deck} M4 each, into the square nuts) and the ballast cradles.",
   "fasteners": ["Pods: {fx:base_pod_deck} + washers", "Hangers: {n:base_hanger/w0+base_hanger/w90+base_hanger/w270} × M5 × 20 + washers",
                 "Caster guides: {fx:base_caster_deck} + washers", "Ballast cradles: {fx:base_cradle}"],
   "moves": [fx(["fx_base_pod_deck_w*"], (0, 0.35), 0.004), fx(["fx_base_hanger_w0_*", "fx_base_hanger_w90_*", "fx_base_hanger_w270_*"], (0.2, 0.5), 0.01),
             fx(["fx_base_caster_deck_caster*"], (0.35, 0.7), 0.004), fx(["fx_base_cradle_cradle_*"], (0.6, 0.9), 0.02)], "dur": 3.6, "view": {"az": 35, "el": 55}},
  {"caption": "Fit the rim round the deck edge (printed as 8 arcs) with {fx:base_rim} countersunk screws. They go through the rim and the deck into the skirt's top tabs, so they hold the skirt too.",
   "fasteners": ["Rim: {fx:base_rim} countersunk, into the inserts in the skirt's top tabs"],
   "moves": [mv(["rim"], [0, 0, 1], 160, (0, 0.6)), fx(["fx_base_rim_skirt*"], (0.6, 0.95), 0.008)], "dur": 2.8, "view": {"az": 35, "el": 45}},
 ]}

s4 = copy.deepcopy(st["Ballast, lidar and light ring"])
s4["body"] = ["The ballast is one saw-cut steel bar per side that drops into its cradle at the back; a snap lid holds it, with no fastener.",
              "The lidar sits on its adapter at the front edge of the deck, and the bumper light ring clips round the skirt."]
s4["fasteners"] = ["Lidar: {fx:base_lidar} button head", "Light-ring clips: {fx:base_clip} button head"]
s4["src"] = BASE_SRC + ["docs/BUILD_v4.md safety notes"]
s4["parts"] = ["ballast_l", "ballast_r", "ballast_lid_*", "lidar", "fx_base_lidar_[0-9]*", "bumper_light", "fx_base_clip_skirt*"]
s4["subs"] = [
  {"hx": 0, "caption": "Drop the two steel ballast bars into their cradles at the back and snap the lids shut.",
   "moves": [mv(["ballast_l", "ballast_r"], [0, 0, 1], 300, (0, 0.7)), mv(["ballast_lid_*"], [0, 0, 1], 160, (0.6, 1))], "dur": 2.4},
  {"hx": 1, "caption": "Fit the lidar on its adapter at the front edge of the deck with {fx:base_lidar} button-head screws.",
   "fasteners": ["Lidar: {fx:base_lidar} button head"],
   "moves": [mv(["lidar"], [0, 0, 1], 220, (0, 0.65)), fx(["fx_base_lidar_[0-9]*"], (0.65, 0.95), 0.03)], "dur": 2.4},
  {"hx": 2, "caption": "Fit the bumper light ring round the skirt from underneath and screw its {n:base_clip} clips to the skirt.",
   "fasteners": ["Clips: {fx:base_clip} button head, radial"],
   "moves": [mv(["bumper_light"], [0, 0, -1], 120, (0, 0.6)), fx(["fx_base_clip_skirt*"], (0.6, 0.95), 0.02)], "dur": 2.6},
]

s5 = st["Mast, lift drive and carriage"]
s5["parts"] = s5["parts"] + ["fx_base_coupling_[0-9]*", "fx_base_hanger_w180_*"]
s5["subs"][0] = {"hx": 0, "caption": "Fit the mast coupling on the deck and bolt it straight down from its top: {n:base_coupling} M5 × 50 screws into the chassis plate's "
                                     "tapped holes, and {n:base_hanger/w180} M5 × 60 that also hold the rear torque hanger. Its blind-mate plug carries power (3 XT60 connectors) "
                                     "and signals (a 14-pin pogo block) up to the torso. Drop the plug's base half in first, leads down: its flange sits in the "
                                     "deck's rebate round the pass-through, and the coupling's front wall clamps it there, so it needs no screws of its own.",
                 "fasteners": ["Coupling: {fx:base_coupling} + washers, into the chassis plate's tapped holes", "Rear hanger: {fx:base_hanger/w180} + washers, through the coupling into the hanger's inserts"],
                 "moves": [mv(["plug"], [0, 0, 1], 260, (0, 0.3)), mv(["coupling"], [0, 0, 1], 260, (0.3, 0.65)), fx(["fx_base_coupling_[0-9]*", "fx_base_hanger_w180_*"], (0.65, 0.95), 0.03)],
                 "dur": 2.8}
s5["body"][0] = ("The mast coupling bolts through the deck into the aluminium chassis plate under it. The upper body plugs into it blind "
                 "(3 power plugs and a 14-pin pogo block) and a cam lever locks it.")
s5["fasteners"] = ["Coupling: {fx:base_coupling} into the chassis plate + {fx:base_hanger/w180} through the rear hanger, with washers"] + s5["fasteners"]

# ================================================================================================= W24c hook-up steps
for t, new in (("Wiring: base and lift", "Hook-up: lift, lidar and umbilical"), ("Wiring: torso, head and arms", "Hook-up: torso, head and arms")):
    s = st[t]
    s["title"] = new
    s["parts"] = []
    s["subs"] = []                                         # filled from harness_guide.json "hookup" by web_assembly.py
    s["fasteners"] = []
    s["src"] = ["docs/rnd/harness_build.md (W24c: pre-wire per module, hook-ups, tests)", "docs/rnd/harness.md (routes, connectors)",
                "docs/rnd/electrical.md (buses, termination)"]
st["Wiring: base and lift"]["body"] = [
    "Every module was pre-wired as it was built: its leads routed and tied down, the connectors parked and labelled. Here the last plugs go in.",
    "The lift lead and the lidar plug onto their deck-top drops, and the umbilical's upper plug half seats in the mast coupling.",
    "The harness in the CAD: {h:pigtails} module leads and {h:trunks} trunks, {h:connectors} connectors and {h:ties} tie points."]
st["Wiring: torso, head and arms"]["body"] = [
    "At the hub tray the umbilical, the head lead and both pitch ribbons plug in; the torso's own leads go to the torso node.",
    "Each arm's two CAN buses, power and USB run through the shoulder's detach plug, which mates as the V-band closes.",
    "Before power-up every CAN bus must read 60 Ω with the power off: a terminator at each end."]
st["Wiring: torso, head and arms"]["ghost"] = st["Wiring: torso, head and arms"]["ghost"] + ["e_tray", "ai_bay"]

d.pop("cables", None)                                      # the v3 simplified routes
d["harness"] = {
  "file": "docs/rnd/harness_guide.json",
  # trunk routes laid at a different sub-step than the trunk's "fitted" anchor (each segment where it can be laid)
  "route_at": {"B-RING": "hookup:2:0", "{S}-TRK-Y": "sub:Yaw stage and upper arm#4", "{S}-TRK-A": "sub:Yaw stage and upper arm#4",
               "{S}-TRK-F": "sub:Forearm, wrist and hand#0",
               # v5 (harness swept): the pitch ribbon's hub run after the hub is on; the torso run and the umbilical after the
               # electronics deck (their ends are on the hub board, which stands on it)
               "{S}-TRK-P": "sub:Shoulder pitch modules#3", "{S}-TRK-T": "sub:Torso#0", "U-UMB": "sub:Torso#0",
               "H-NECK": "sub:Head#3", "{S}-TRK-R": "sub:Shoulder roll#2"},   # the shoulder ribbon after the roll motor and the front collar (both came in along it); the neck run through the −Y pivot stub, once the head halves (and their stubs) are on
  # trunk-end connectors that are parked when laid and plugged later (the others are fixed in their housings)
  "end_plug": {"B-RING:a": "hookup:2:0", "B-PLUG:b": "sub:Mast, lift drive and carriage#0", "U-UMB:a": "hookup:13:1",
               "U-UMB:b": "hookup:14:0", "H-LIFT:a": "hookup:14:1", "{S}-TRK-T:a": "hookup:14:2", "H-NECK:b": "sub:Head#4"},
  "hookup_titles": {"2": "Base hook-up, before the logic board", "13": "Hook-up: lift, lidar and umbilical", "14": "Hook-up: torso, head and arms"},
  # v5: each clock-spring spiral rides the cassette part that carries it (wound into it on the bench)
  "spiral_with": {"pitch": "{s}_sh_bracket_wall_spring_ring", "roll": "{s}_roll_roll_spring_ring", "yaw": "{s}_roll_yaw_spring_ring",
                  "elbow": "{s}_arm_e_spring_ring", "wrist": "{s}_arm_forearm", "wroll": "{s}_arm_hand_wr_cassette_hub"},   # the wrist ribbon is wound into the forearm's open cassette before the hand (its drum) goes on
  # v5: designed connector pairs the checker does not test against each other (a plug in its fixed counterpart)
  "mated": [
    ["h_B-PLUG_b_*", "plug", "the plug bundle's base half is the coupling plug's housing (the CAD 'plug' part)"],
    ["h_U-UMB_a_*", "h_B-PLUG_b_*", "the umbilical's upper half mates the base half (the blind-mate plug)"],
    ["h_U-UMB_a_*", "plug", "the umbilical's upper half seats in the coupling plug"],
    ["h_B-W???_[cm]*", "h_B-RING*", "a wheel lead's XT30 plugs into the base ring's drop, spliced onto the ring there"],
    ["h_B-BMS_[cm]*", "h_B-RING*", "the BMS lead's SM4 plugs into the ring's drop"],
    ["h_B-NODE_[cm]*", "h_B-RING*", "the base node's SM4 is the ring's end"],
    ["h_B-LIFT_[cm]*", "h_B-RING*", "the lift lead's XT30 plugs into the ring's lift drop"],
    ["h_{S}-TRK-P_b_*", "h_{S}-TRK-R_a_*", "the arm detach plug: the torso half mates the arm half as the V-band closes"],
    ["h_{S}-TRK-[TP]*", "h_SP-pitch-{S}", "the pitch ribbon winds into its clock-spring spiral there (one ribbon)"],
    ["h_{S}-TRK-[RY]*", "h_SP-roll-{S}", "the shoulder ribbon and its roll spiral (one ribbon)"],
    ["h_{S}-TRK-[YA]*", "h_SP-yaw-{S}", "the shoulder ribbon and its yaw spiral (one ribbon)"],
    ["h_{S}-TRK-[AF]*", "h_SP-elbow-{S}", "the forearm ribbon and its elbow spiral (one ribbon)"],
    ["h_{S}-TRK-[FW]*", "h_SP-wrist-{S}", "the hand ribbon and its wrist spiral (one ribbon)"],
    ["h_{S}-TRK-W*", "h_SP-wroll-{S}", "the hand ribbon and its wrist-roll spiral (one ribbon)"],
    ["h_H-CAM", "h_H-NECK*", "the camera's USB 3 FPC branches out of the head lead there"],
  ],
}
d["colours"].update({"cable_trunk": "#5B4F96", "tie": "#1E2229", "label": "#F7F7F2", "conn": "#E8E3D3", "mate": "#59606B"})
d["meta"]["cad"] = "rnd/parts/robot.py build(covers=True), exported by rnd/video/web_export_cad.py to rnd/out/web/"
d["meta"]["version"] = ("v5 (2026-11-29): W25b rack1 gripper, W25d base fastener cut, W26a harness features and fixes (D33), W30a chassis plate; "
                       "the harness swept like the CAD parts")
d["meta"]["title"] = "Pip v4 build guide"

# steps 16 / 17 text
st["Finished robot"]["body"][2] = "Next comes bring-up (sw/bringup.py): test the lift pawl, the e-stop and the watchdog before any powered arm motion."
st["Finished robot"]["body"].insert(2, "This guide draws {screws:*} screws, dowels and clamps and {inserts:*} heat-set inserts and nuts ({screws:base_*} and "
                                       "{inserts:base_*} of them in the base), and the harness from the CAD: {h:pigtails} module leads, {h:trunks} trunks, "
                                       "{h:connectors} connectors and {h:ties} tie points.")
st["Finished robot"]["body"][1] = st["Finished robot"]["body"][1].replace("about 24 hours", "about 25 hours")


# ================================================================================================ v5: W25b, W26a, D33
# docs/rnd/W26a_features.md (harness features, shoulder tie, e-deck, head bracket, wrist cassette, V-band clamp part),
# docs/rnd/fastener_audit.md (D33 fastener counts), docs/rnd/gripper_rack.md (rack1 gripper, its fasteners).
W26A_SRC = ["docs/rnd/W26a_features.md (W26a: harness features, structural fixes)", "docs/rnd/fastener_audit.md (D33 fastener count)"]

# step 6: the shoulder tie (printed with the bracket) bolts the module to the carriage; the pitch spring ring has bayonet lugs
s6 = st["Shoulder pitch modules"]
s6["parts"] = s6["parts"] + ["{s}_fx_sh_tie_*"]
s6["src"] = s6.get("src", []) + W26A_SRC
s6["body"][0] = ("Each shoulder is a printed bracket with a one-piece pitch shaft and its big pulley. A tie printed with the bracket reaches "
                 "the carriage's side face and is bolted to its top end, so the carriage carries the shoulder. The torso halves slide on over it afterwards.")
s6["fasteners"] = ["Shoulder tie: {fx:sh_tie/2} into the carriage's top end (per shoulder)"] + s6["fasteners"]
sub = s6["subs"][0]
sub["caption"] = ("Bring each shoulder bracket in from the side and set it beside the carriage, its tie's lip under the carriage's foot, then bolt "
                  "the tie to the carriage's top end with {n:sh_tie/2} M5 screws from above. The torso halves slide on over it later.")
sub["fasteners"] = ["Shoulder tie: {fx:sh_tie/2} from above into the carriage (per shoulder)"]
sub["moves"] = sub["moves"] + [fx(["{s}_fx_sh_tie_*"], (0.94, 1.0), 0.02, rdelay=0.0)]
sub["moves"][0]["t"] = [0, 0.86]
s6["subs"][2]["caption"] = ("Close the bracket with its outer wall and 3 M4 screws; the pitch clock spring's ring twists onto the wall's bayonet "
                            "lugs until its detent clicks, with no screws.")

# step 7: the electronics deck (e-tray + hub tray, one print) on the carriage; torso halves on the shoulder ties
s7["parts"] = ["fx_edeck_*" if q == "e_tray" else q for q in s7["parts"]] + ["e_tray"]
s7["src"] = s7.get("src", []) + W26A_SRC
s7["body"][0] = ("The electronics deck, the e-tray and the hub tray printed as one, holds the Raspberry Pi 5 and the DC-DC converter and "
                 "screws to the carriage; the AI bay sits on its four posts.")
s7["fasteners"] = ["Electronics deck: {fx:edeck} into the carriage, from the front", "Torso halves: 2 × M4 each into the shoulder ties' bosses (not drawn)"]
s7.pop("note", None)                                       # W26a: the port starts at |y| 172, the spring ring clears the shell
s7["note"] = "Each torso half comes in 1.3 mm forward of its seat, then settles back, to clear the pitch hub's flange."
sub = s7["subs"][0]
sub["caption"] = ("Fit the electronics deck, with the Raspberry Pi 5 and the DC-DC converter, and screw it to the carriage with {n:edeck} M3 "
                  "screws from the front; then set the AI bay on the deck's four posts.")
sub["fasteners"] = ["Electronics deck: {fx:edeck} into the carriage"]
sub["moves"] = [mv(["e_tray", "e_pi5", "e_dcdc"], [1, 0, 0], 280, (0, 0.55)), fx(["fx_edeck_*"], (0.55, 0.75), 0.04),
                mv(["ai_bay"], [1, 0, 0], 280, (0.6, 1))]
s7["subs"][1]["caption"] = ("Slide the lower torso collar up the mast to the carriage; it is a closed ring, so it went onto the mast before the carriage. "
                            "Then slide the two torso halves on from the sides, over the shoulder modules, and screw each to the shoulder ties' bosses "
                            "with 2 M4 screws. The pitch hubs come out through the round ports.")
s7["subs"][1]["fasteners"] = ["Torso halves: 2 × M4 each into the shoulder ties' bosses (not drawn: no position in the CAD yet)"]

# step 8: the V-band clamp is its own CAD part (W26a); the detach plug's arm half sits in its carrier in the ferrule's pocket
s8["src"] = s8.get("src", []) + W26A_SRC
s8["subs"][0]["caption"] = ("Slide the roll link's ferrule onto the pitch hub: the detach plug's arm half, snapped into its carrier in the ferrule's pocket, "
                            "mates with the torso half as it goes on. Then close the V-band clamp round the two ferrules' flanges and fold its lever down. "
                            "This one clamp holds the whole arm on, so an arm comes off in one move.")

# step 9: yaw hood 2 × M3 + 2 hooks (D33)
s9["src"] = s9.get("src", []) + W26A_SRC
s9["subs"][6]["caption"] = ("Lower the yaw hood, with its soft TPU skirt, over the yaw stage just behind its seat so it clears the rear arm, then slide it "
                            "8 mm forward onto its 2 hooks and fix it with 2 M3 screws from below the plate's edge.")
s9["subs"][6]["fasteners"] = ["Yaw hood: 2 × M3 + 2 hooks (not drawn)"]

# step 10: the bone cap snaps on (D33: 2 latches, no screws)
s10["src"] = s10.get("src", []) + W26A_SRC
s10["subs"][3]["caption"] = "Snap the bone cap onto the bottom of the upper arm (2 latches, no screws), and fit the elbow's joint encoder on the inner side."

# step 12: the elbow clock-spring cassette ring (new part), the wrist cassette, the rack1 gripper and its fasteners
s12["src"] = s12.get("src", []) + W26A_SRC + ["docs/rnd/gripper_rack.md (W25b rack1 gripper, its fasteners and tool access)"]
s12["parts"] = ["{s}_arm_e_spring_ring"] + s12["parts"] + ["{s}_fx_grip_*"]
s12["body"] = ["The elbow clock spring carries the arm ribbon across the elbow: its static ring sticks to the upper arm, its hub is printed with the forearm's entry.",
               "The forearm (a carbon tube bonded between two printed ends) clamps onto the elbow shaft. The wrist motor goes into its can and slides into the forearm end; "
               "the wrist clock spring sits behind the forearm's rim, its drum on the hand.",
               "The gripper is a rack and pinion: the servo rides the moving finger's carriage on two carbon rods, its pinion running on a rack under the gripper plate, "
               "for a 110 mm opening. The fixed finger carries the hook for the laundry basket."]
s12["fasteners"] = ["Forearm clamp: 2 × M5", "Wrist can flange: {fx:wrist_flange/2}", "Palm: {fx:palm/2}",
                    "Gripper: {fx:grip_*/2} (per hand) and a Ø3 × 22 hook pin"]
el = {"caption": "Stick the elbow clock spring's static ring on the upper arm's outer face with VHB tape, located on the elbow sleeve; "
                 "its hub comes with the forearm.",
      "fasteners": ["Elbow clock-spring ring: VHB tape, located on the elbow sleeve (no screws)"],
      "moves": [mv(["{s}_arm_e_spring_ring"], [0, 1, 0], 120, (0, 0.9), frame="pitch", rdelay=0.04)], "dur": 2.2}
s12["subs"].insert(0, el)
fa, wr, pa, gr = s12["subs"][1:5]
wr["caption"] = ("Fit the wrist motor into its can and slide it into the end of the forearm from the hand side. {fx:wrist_flange/2} screws hold the can flange, "
                 "their tips stopping short of the wrist clock spring behind the rim.")
wr["fasteners"] = ["Can flange: {fx:wrist_flange/2} into nuts in the rim's pockets (nuts not drawn)", "Output flange: 6 × M3 (no position in the CAD yet, not drawn)"]
pa["caption"] = ("Fit the hand to the wrist with {fx:palm/2} screws from the palm side, with the wrist-roll spindle, its bearings and the end cap; the wrist "
                 "clock spring's drum, bonded to the hand's face, closes round the cassette behind the forearm's rim.")
pa["fasteners"] = ["Palm: {fx:palm/2} (nuts not drawn)"]
pa["moves"][0]["parts"] = ["{s}_arm_hand_palm", "{s}_arm_hand_wr_*", "{s}_arm_hand_wp_*"]
H_ = "{s}_arm_hand_"
CARR = [H_ + "jaw_moving", H_ + "pad_moving", H_ + "grip_servo", H_ + "grip_pinion", H_ + "grip_shroud",
        "{s}_fx_grip_servo_*", "{s}_fx_grip_horn_*", "{s}_fx_grip_shroud_*"]
g1 = {"caption": "On the bench, build the moving finger's carriage: the gripper servo into the carriage with {n:grip_servo/2} M2.5 screws, the pinion on "
                 "its horn with {n:grip_horn/2} M3 screws, then the shroud over the pinion with {n:grip_shroud/2} M2.5 screws from below.",
      "fasteners": ["Servo: {fx:grip_servo/2}", "Pinion to horn: {fx:grip_horn/2}", "Shroud: {fx:grip_shroud/2}"],
      "moves": [appear([H_ + "jaw_moving", H_ + "pad_moving"]),
                mv([H_ + "grip_servo"], [0, 1, 0], 60, (0, 0.3), frame="wrist", rdelay=0.03), fx(["{s}_fx_grip_servo_*"], (0.3, 0.45), 0.05),
                mv([H_ + "grip_pinion"], [0, 1, 0], 40, (0.45, 0.62), frame="wrist", exact=True, rdelay=0.03), fx(["{s}_fx_grip_horn_*"], (0.62, 0.78), 0.03),
                mv([H_ + "grip_shroud"], [0, 0, -1], 40, (0.78, 0.9), frame="wrist", exact=True, rdelay=0.03), fx(["{s}_fx_grip_shroud_*"], (0.9, 1.0), 0.03)],
      "dur": 3.6}
BASE_G = [H_ + "grip_base", H_ + "grip_rack", "{s}_fx_grip_rack_*"]
g2 = {"caption": "Screw the rack under the gripper plate with {n:grip_rack/2} M3 screws from the plate top, then bolt the plate to the wrist-roll spindle "
                 "with {n:grip_spindle/2} M3 low-head screws from below, before the carriage goes in.",
      "fasteners": ["Rack: {fx:grip_rack/2} into heat-set inserts in the rack", "Plate to spindle: {fx:grip_spindle/2} low-head (DIN 7984) into the spindle's tapped holes"],
      "moves": [mv([H_ + "grip_rack"], [0, 0, -1], 40, (0, 0.2), frame="wrist", exact=True, rdelay=0.03), fx(["{s}_fx_grip_rack_*"], (0.2, 0.4), 0.04),
                mv(BASE_G, [0, 0, -1], 140, (0.42, 0.8), frame="wrist", exact=True, rdelay=0.03), fx(["{s}_fx_grip_spindle_*"], (0.82, 0.98), 0.03)],
      "dur": 3.4}
g3 = {"caption": "Lift the carriage up under the plate further in, its pinion on the rack, and roll it out over the garage floor to full open; "
                 "then push the two carbon rods in from the open end through the carriage and lock each with an M2.5 set screw from the plate top.",
      "fasteners": ["Rods: 2 × Ø6 carbon fibre", "Set screws: {fx:grip_set/2} cup point (ISO 4026)"],
      # staged below the plate's path (g2) and 60 mm toward the fixed finger: the garage floor (x −140 … −115, under the
      # servo and shroud at full open) leaves the carriage a way up only further in; it then slides out to full open
      "moves": [mv(CARR, [0, 0, -1], 240, (0, 0.3), frame="wrist", exact=True, rdelay=0.03),
                mv(CARR, [1, 0, 0], 60, (0.3, 0.45), frame="wrist", exact=True, rdelay=0.03),
                mv([H_ + "grip_rod_*"], [-1, 0, 0], 200, (0.45, 0.82), frame="wrist", exact=True, rdelay=0.03), fx(["{s}_fx_grip_set_*"], (0.84, 0.98), 0.05)],
      "dur": 3.4}
gr["caption"] = ("Fit the fixed finger's pad and tactile pad, the basket hook on the finger's back with {n:grip_hook/2} M3 screws and its Ø3 pin, "
                 "the palm distance sensor and the wrist camera with {n:grip_cam/2} M2 screws.")
gr["fasteners"] = ["Hook: {fx:grip_hook/2} into heat-set inserts in the finger; Ø3 × 22 steel pin", "Camera: {fx:grip_cam/2}"]
gr["moves"] = [mv([H_ + "finray_fixed", H_ + "pad_fixed"], [-1, 0, 0], 60, (0, 0.25), frame="wrist", exact=True, rdelay=0.03),
               mv([H_ + "finger_hook"], [1, 0, 0], 80, (0.25, 0.5), frame="wrist", exact=True, rdelay=0.03), fx(["{s}_fx_grip_hook_*"], (0.5, 0.65), 0.04),
               fx(["{s}_fx_grip_pin_*"], (0.62, 0.72), 0.0, spin=0),
               mv([H_ + "palm_tof"], [0, 0, -1], 60, (0.6, 0.78), frame="wrist", exact=True, rdelay=0.03),
               mv([H_ + "wrist_cam"], [0, -1, 0], 80, (0.7, 0.88), frame="wrist", exact=True, rdelay=0.03), fx(["{s}_fx_grip_cam_*"], (0.88, 0.98), 0.04)]   # a part a later hand adds fails resolve ('parts with no move'): add it here
gr["dur"] = 3.6
s12["subs"] = [el, fa, wr, pa, g1, g2, g3, gr]

# step 13: mast cap halves 1 M3 + 1 snap hook (D33); step 5: head bracket sleeve + M5, belt duct clamped (W26a)
sub = s13["subs"][0]
sub["caption"] = ("Close the two mast cap halves round the top bracket, the belt idler, the belt duct's top and the mast from the sides; they join with "
                  "1 M3 screw and a snap hook and clamp the duct in their floor notches. Then fit the pan motor sleeve on top.")
sub["fasteners"] = ["Mast cap halves: 1 × M3 × 16 + 1 snap hook (not drawn)", "Head screws (not drawn: no position in the CAD yet)"]
s13["fasteners"] = ["Mast cap halves: 1 × M3 × 16 + 1 snap hook"]
s13["src"] = s13.get("src", []) + W26A_SRC
s5["parts"] = s5["parts"] + ["fx_head_bracket_*"]
s5["src"] = s5["src"] + W26A_SRC
s5["fasteners"] = s5["fasteners"] + ["Head bracket: {fx:head_bracket} into a rivet nut in the mast (from −Y)"]
s5["body"][3] = "The top bracket sits on a 20 mm sleeve over the mast's end with one M5 into a rivet nut, and carries the belt idler and the carry handle."
s5["subs"][4]["caption"] = ("Lower the mast into the coupling and lock it with the cam lever: push the lever's shaft into the hole in the coupling's side "
                            "until its tip clicks, then turn the lever down to clamp the mast (no screws). The mast is a 60 × 60 mm aluminium tube with a ratchet strip on its "
                            "back face, and the lift belt runs up beside it. Set the belt duct over the belt: its top is clamped later by the mast cap halves, "
                            "its foot by the lift cover.")
s5["subs"][6]["caption"] = ("Fit the top bracket, with the belt idler and the carry handle, on its sleeve over the mast's end and fix it with "
                            "{n:head_bracket} M5 screw from the −Y side into the mast's rivet nut.")
s5["subs"][6]["fasteners"] = ["Head bracket: {fx:head_bracket} into a rivet nut"]
s5["subs"][6]["moves"] = s5["subs"][6]["moves"] + [fx(["fx_head_bracket_*"], (0.9, 1.0), 0.0)]
s5["subs"][6]["moves"][0]["t"] = [0, 0.88]

# v5 sequence (checker, harness swept): the upper torso collar used to be threaded on with the carriage (5.6), where it sits
# over the shoulder ties' M5 heads (6.1: the screws ran into it). It is a closed ring, so it still has to go over the mast top
# before the top bracket: the collar and the top bracket (with its idler, handle and M5) move to the torso step, after the
# halves (the bracket's sleeve needs nothing below it). W26a: the tie screws are driven "torso shell + top collar off".
hb = s5["subs"].pop(6)
hb.pop("hx", None)
s5["parts"] = [q for q in s5["parts"] if q not in ("collar_top", "head_bracket", "handle", "belt_idler", "fx_head_bracket_*")]
sub = s5["subs"][5]
sub["caption"] = "Slide the carriage down the mast. It runs on 8 small bearings, and its spring pawl drops into the ratchet whenever the power is off."
sub["moves"] = [m for m in sub["moves"] if m["parts"] != ["collar_top"]]
s7["parts"] = s7["parts"] + ["collar_top", "head_bracket", "handle", "belt_idler", "fx_head_bracket_*"]
col = {"caption": "Thread the upper torso collar down over the mast top onto the halves: it waited until now because it covers the shoulder "
                  "ties' screw heads. Both collars ride with the torso.",
       "moves": [mv(["collar_top"], [0, 0, 1], 420, (0, 0.9), exact=True)], "dur": 2.2}
s7["subs"][2:2] = [col, hb]
s7["src"] = s7["src"] + ["docs/BUILD_v4.md, step 8 (top bracket)"]
s7["body"].insert(2, s5["body"].pop(3) + " It goes on once the upper collar is down.")
s7["fasteners"] = s7["fasteners"] + [f for f in s5["fasteners"] if f.startswith("Head bracket")]
s5["fasteners"] = [f for f in s5["fasteners"] if not f.startswith("Head bracket")]

# step 16 (covers): D33 counts, text only (cover screws have no positions in the CAD)
s16 = st["Covers"]
s16["src"] = s16.get("src", []) + W26A_SRC
s16["fasteners"] = ["Lift cover: 2 × M3 + 2 tabs", "Spine pod: 2 × M3 + 2 hooks", "Torso collars: 2 × M3 each + 2 locating pins",
                    "Elbow bay dome: 2 × M3 + 2 hooks", "Wrist boot: 2 × M3 + 2 snap hooks", "Forearm fairing halves: snap lugs, no screws",
                    "(cover screws not drawn: no positions in the CAD yet)"]

old = d["steps"]
i0 = old.index(st["Wheel pods, belly and battery"])
d["steps"] = old[:i0] + [s1, s2, s3, s4] + old[i0 + 4:]
assert [s["title"] for s in d["steps"]][4] == "Mast, lift drive and carriage"

# W31b (D35): the snap-on cosmetic deck cover goes on last in step 4, lowered from above.
_s4 = [s for s in d["steps"] if s["title"].startswith("Ballast")][0]
if "top_cover_deck_*" not in _s4["parts"]:
    _s4["parts"] = list(_s4["parts"]) + ["top_cover_deck_*"]
    _s4["subs"][-1]["moves"].append({"parts": ["top_cover_deck_*"], "from": [0.0, 0.0, 1.0], "dist": 60.0, "t": [0.4, 1.0]})
    _s4["subs"][-1]["caption"] = _s4["subs"][-1].get("caption", "") + " Snap the cosmetic deck cover on last (no screws; it lifts off by hand)."

# W33b (docs/rnd/w33b/seqpatch_lift_cover.py): the lift cover can't go on over a fitted belt duct (the duct's foot sits in the
# cover's chimney and its top is clamped by the mast cap), so it moves from step 16 to right after the lift cartridge (5.4), and
# the duct then drops 8 mm into the chimney at the end of its slide.
_s5 = [s for s in d["steps"] if s["title"] == "Mast, lift drive and carriage"][0]
_s16 = [s for s in d["steps"] if s["title"] == "Covers"][0]
if "lift_cover" in _s16["parts"]:
    _sub = _s16["subs"][0]
    _mv = [m for m in _sub["moves"] if m["parts"] == ["lift_cover"]][0]
    _sub["moves"] = [m for m in _sub["moves"] if m["parts"] != ["lift_cover"]]
    _sub["caption"] = "Fit the spine pod and the back plate behind the torso."
    _k = [j for j, s in enumerate(_s5["subs"]) if s.get("hx") == 3][0]
    _s5["subs"].insert(_k + 1, dict(caption="Fit the lift cover over the lift drive (its pocket closes over the lift lead's plug), 4 × M3 into the deck.",
                                     moves=[dict(_mv, t=[0, 0.9])], dur=2.4))
    _s16["parts"] = [p for p in _s16["parts"] if p != "lift_cover"]
    _s5["parts"] = list(_s5["parts"]) + ["lift_cover"]
    for _s in _s5["subs"]:
        for _m in list(_s["moves"]):
            if _m["parts"] == ["belt_duct"]:
                _t0, _t1 = _m["t"]
                _m["t"] = [_t0, _t0 + 0.75 * (_t1 - _t0)]
                _s["moves"].append(dict(parts=["belt_duct"], **{"from": [0, 0, 1]}, dist=8, t=[_t0 + 0.75 * (_t1 - _t0), _t1]))

# W33c (docs/rnd/w33c/seqpatch_crank_ring.py): 6.2 the balancer crank (Ø44 + the r 24 pin-B ear) goes onto the shaft's inboard
# end from inboard after the shaft (it can't pass the 61808's Ø40 bore with it); 10.1 the roll spring ring's last approach
# 8 → 1.5 mm (its spiral rides 1.85 mm off the hub core).
for _st in d["steps"]:
    for _sub in _st["subs"]:
        for _m in list(_sub["moves"]):
            if _m.get("parts") == ["{s}_sh_shaft", "{s}_sh_pitch_hub_crank"]:
                _m["parts"] = ["{s}_sh_shaft"]
                _t0, _t1 = _m["t"]
                _k = _sub["moves"].index(_m)
                _sub["moves"].insert(_k + 1, dict(parts=["{s}_sh_pitch_hub_crank"], **{"from": [0, -1, 0]}, dist=40, t=[_t1, _t1 + 0.2],
                                                  exact=True, rdelay=_m.get("rdelay", 0.0)))
                for _q in _sub["moves"]:
                    if _q.get("parts") in (["{s}_sh_enc_pcb"], ["{s}_sh_idler_roller"]):
                        _q["t"] = [round(max(_q["t"][0], _t1 + 0.2), 2), max(_q["t"][1], round(_t1 + 0.39, 2))]
                _sub["caption"] = _sub["caption"].replace("Fit the one-piece pitch shaft, with its big pulley, into the bracket",
                                                          "Fit the one-piece pitch shaft, with its big pulley, into the bracket from outside, the "
                                                          "balancer crank onto its inboard end from inside (4 hub-tie studs)")
            if _m.get("parts") == ["{s}_roll_roll_spring_ring", "{s}_roll_roll_enc_pcb"] and _m.get("from") == [0, 1, -1]:
                _m["dist"] = 1.5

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


open(p_out, "w").write(fmt(d) + "\n")
assert json.load(open(p_out)) == d
print(len(d["steps"]), "steps,", sum(len(x["subs"]) for x in d["steps"]), "sub-steps (before the harness sub-steps)")
