"""Builds rnd/video/web_steps.json for guide v4 from the v3 file, so re-runs are idempotent:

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
               "Power board: {fx:base_power_board} countersunk into its aluminium clamp plate",
               "Heat-set inserts set first: {n:base_pod_deck_ins+base_pod_belly_ins} in the pods, {n:base_battery_ins+base_electronics_ins} in the belly"],
 "src": BASE_SRC,
 "parts": ["belly_[0-3]", "fx_base_battery_ins_*", "w[0-9]*_pod", "fx_base_pod_deck_ins_*", "fx_base_pod_belly_*",
           "w[0-9]*_shaft", "fx_base_wheel_ins_*", "base_electronics", "fx_base_electronics_*", "power_board", "fx_base_power_board_*"],
 "view": {"az": 35, "el": 32},
 "subs": [
  {"hx": 1, "caption": "Lay the four belly pan quarters on the bench as the build plate, their inserts for the battery tray and the electronics tray's posts already set.",
   "moves": [mv(["belly_[0-3]", "fx_base_battery_ins_*", "fx_base_electronics_ins_*"], [0, 0, 1], 140, (0, 0.8), per="^(belly_\\d|fx)", stagger=0.04)], "dur": 2.4},
  {"hx": 0, "caption": "Stand the four wheel pods on the belly in a plus shape, one pointing forward, and screw each to the belly from "
                       "below with {eachn:base_pod_belly} countersunk screws into the inserts in its plate feet.",
   "fasteners": ["Pods to the belly: {fx:base_pod_belly} countersunk", "Inserts already set in each pod: {eachn:base_pod_deck_ins} × M5 (deck), {eachn:base_pod_belly_ins} × M3 (belly)"],
   "moves": [mv(["w*_pod", "fx_base_pod_deck_ins_*", "fx_base_pod_belly_ins_*"], [0, 0, 1], 200, (0, 0.6),
                per="^(?:.*_)?(w\\d+)_", stagger=0.05),
             fx(["fx_base_pod_belly_w*"], (0.6, 0.86), 0.006)], "dur": 3.0},
  {"caption": "Slide each 40 mm wheel shaft into its pod's two bearings from outboard. Its flange carries the {eachn:base_wheel_ins} M5 inserts for the wheel.",
   "moves": [mv(["w*_shaft", "fx_base_wheel_ins_*"], "radial", 160, (0, 0.82), per="^(?:.*_)?(w\\d+)_", stagger=0.06, exact=True)], "dur": 2.4},
  {"hx": 2, "caption": "Set the base electronics tray in its diagonal bay on its {n:base_electronics} printed belly posts and screw it down from the tray top "
                       "with {n:base_electronics} M3 × 8 screws, then the power board on the belly, screwed from below into its aluminium clamp plate.",
   "fasteners": ["Electronics tray: {fx:base_electronics} from the tray top into the posts' inserts (no standoffs)",
                 "Power board: {fx:base_power_board} countersunk from below"],
   "moves": [mv(["base_electronics"], [0, 0, 1], 200, (0, 0.45), exact=True), fx(["fx_base_electronics_[0-9]*"], (0.45, 0.7), 0.03),
             mv(["power_board"], [0, 0, 1], 200, (0.4, 0.75)), fx(["fx_base_power_board_*"], (0.75, 0.95), 0.03)], "dur": 3.2},
 ]}

CART = lambda a: [f"w{a}_can", f"w{a}_motor", f"w{a}_hub", f"w{a}_torque_hanger", f"fx_base_motor_can_w{a}_*", f"fx_base_hub_motor_w{a}_*",
                  f"fx_base_tie_ins_w{a}_*", f"fx_base_hanger_ins_w{a}_*", f"h_B-W{a:03d}*"]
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
  {"hx": 1, "caption": "Fit the torque pin and hanger, lower each cartridge in just inboard of its pod, can pointing inward, and slide it out "
                       "along the wheel axis until the hub meets the shaft. Then tie the shaft to the hub with {eachn:base_tie} M4 × 55 screws from the wheel side.",
   "fasteners": ["Shaft to hub: {fx:base_tie}, threadlocker, from the wheel side"],
   "moves": [m for i, a in enumerate(W) for m in (
                 mv(CART(a), [0, 0, 1], 240, (0.04 * i, 0.4 + 0.04 * i), exact=True),
                 mv(CART(a), "-radial", 32, (0.44 + 0.04 * i, 0.62 + 0.04 * i), exact=True))] +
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
           "fx_base_hanger_w90_*", "fx_base_hanger_w270_*", "fx_base_caster_deck_caster*", "fx_base_cradle_cradle_*", "rim"],
 "subs": [
  {"hx": 0, "caption": "Slide a liner into each wheel well from outside, over the wheel shaft. It needs no screws: the pod bosses, skirt, belly and deck capture it.",
   "moves": [mv(["liner_*"], "radial", 200, (0, 0.9), per="^(liner_w\\d+)", stagger=0.04)], "dur": 2.4},
  {"hx": 1, "caption": "Fit each 6-inch omni wheel on its shaft flange, inside its liner, with {eachn:base_wheel} M5 × 55 screws; turn the wheel to reach each bolt.",
   "fasteners": ["Wheels: {fx:base_wheel} into the flange inserts"],
   "moves": [mv(["w*_wheel"], "radial", 200, (0, 0.6), per="^(w\\d+)_", stagger=0.05), fx(["fx_base_wheel_w*"], (0.62, 0.95), 0.004)], "dur": 3.0},
  {"hx": 2, "caption": "Fit the four skirt quarters round the sides: their bottom pegs drop into the belly's holes, no screws. Their top tabs carry the rim's inserts.",
   "fasteners": ["Skirt: no screws (bottom pegs into the belly; the top tabs are held by the rim screws)", "Inserts already set in each quarter: {eachn:base_rim_ins} × M3 (rim, top tabs), {eachn:base_clip_ins} × M3 (light-ring clips)"],
   "moves": [mv(["skirt*", "fx_base_rim_ins_*", "fx_base_clip_ins_*"], [0, 0, 1], 260, (0, 0.9), per="^(?:.*_)?(skirt\\d)", stagger=0.04)], "dur": 2.6},
  # hx 3 (v3: the deck): the base hook-up and its plugs come before the plate, which closes the bay from above
  {"hx": 3, "caption": "Lay the aluminium chassis plate on the pods and the torque hangers' flanges, its holes over theirs. It has no screws of its own: "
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
   "moves": [mv(["rim"], [0, 0, 1], 160, (0, 0.6)), fx(["fx_base_rim_[0-9]*"], (0.6, 0.95), 0.008)], "dur": 2.8, "view": {"az": 35, "el": 45}},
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
                                     "and signals (a 14-pin pogo block) up to the torso.",
                 "fasteners": ["Coupling: {fx:base_coupling} + washers, into the chassis plate's tapped holes", "Rear hanger: {fx:base_hanger/w180} + washers, through the coupling into the hanger's inserts"],
                 "moves": [mv(["coupling", "plug"], [0, 0, 1], 260, (0, 0.65)), fx(["fx_base_coupling_[0-9]*", "fx_base_hanger_w180_*"], (0.65, 0.95), 0.03)],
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
               "{S}-TRK-F": "sub:Forearm, wrist and hand#0"},
  # trunk-end connectors that are parked when laid and plugged later (the others are fixed in their housings)
  "end_plug": {"B-RING:a": "hookup:2:0", "B-PLUG:b": "sub:Mast, lift drive and carriage#0", "U-UMB:a": "hookup:13:1",
               "U-UMB:b": "hookup:14:0", "H-LIFT:a": "hookup:14:1", "{S}-TRK-T:a": "hookup:14:2", "H-NECK:b": "sub:Head#4"},
  "hookup_titles": {"2": "Base hook-up, before the deck", "13": "Hook-up: lift, lidar and umbilical", "14": "Hook-up: torso, head and arms"},
}
d["colours"].update({"cable_trunk": "#5B4F96", "tie": "#1E2229", "label": "#F7F7F2", "conn": "#E8E3D3", "mate": "#59606B"})
d["meta"]["cad"] = "rnd/parts/robot.py build(covers=True), exported by rnd/video/web_export_cad.py to rnd/out/web/"
d["meta"]["version"] = "v4 (2026-11-29): W24a assembly fixes, W24b base fasteners, W24c harness pre-wiring"

# steps 16 / 17 text
st["Finished robot"]["body"][2] = "Next comes bring-up (sw/bringup.py): test the lift pawl, the e-stop and the watchdog before any powered arm motion."
st["Finished robot"]["body"].insert(2, "This guide draws {screws:*} screws, dowels and clamps and {inserts:*} heat-set inserts and nuts ({screws:base_*} and "
                                       "{inserts:base_*} of them in the base), and the harness from the CAD: {h:pigtails} module leads, {h:trunks} trunks, "
                                       "{h:connectors} connectors and {h:ties} tie points.")
st["Finished robot"]["body"][1] = st["Finished robot"]["body"][1].replace("about 24 hours", "about 25 hours")

old = d["steps"]
i0 = old.index(st["Wheel pods, belly and battery"])
d["steps"] = old[:i0] + [s1, s2, s3, s4] + old[i0 + 4:]
assert [s["title"] for s in d["steps"]][4] == "Mast, lift drive and carriage"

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
