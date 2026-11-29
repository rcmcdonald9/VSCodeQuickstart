"""Scratch copy of rnd/video/web_steps.json with the W24a path changes (the repo file is not edited).
   patch_steps.py <in> <out> [--keep-findings]"""
import copy
import json
import sys

sd = json.load(open(sys.argv[1]))
st = {s["title"]: s for s in sd["steps"]}

# 8 Shoulder roll: the rear plate is its own part, fitted from −X after the motor, before its 8 screws
s8 = st["Shoulder roll"]
s8["parts"].insert(s8["parts"].index("{s}_roll_roll_gim_housing") + 1, "{s}_roll_roll_gim_housing_plate")
sub = s8["subs"][1]
mv = sub["moves"]
mv.insert(1, {"parts": ["{s}_roll_roll_gim_housing_plate"], "from": [-1, 0, 0], "dist": 80, "t": [0.5, 0.64], "frame": "pitch", "rdelay": 0.04})
mv[2]["t"] = [0.66, 0.9]
sub["caption"] = ("Fit the roll motor inside the roll link from the front, in line with the shoulder, so it drives the arm directly "
                  "with no belt; the 8 steel sleeves are already pressed into the link's floor. Then fit the metal rear plate from "
                  "behind and screw the motor in through the plate and the sleeves with 8 M4 × 25 countersunk screws.")
sub["fasteners"] = ["Motor: 8 × M4 × 25 countersunk through the rear plate and the pressed-in sleeves"]
s8.pop("note", None)

# 10.1: the spring ring carries the bar now (one print), screwed to the link's stub with 2 × M3 from the front
s10 = st["Roll clock spring and elbow cassette"]
s10["subs"][0]["caption"] = ("Fit the roll clock spring, a wound ribbon cassette that carries the cables across the joint: its hub on the "
                             "clevis arm, then the static ring with its bar (one print) and the roll encoder board on its bridge; "
                             "screw the bar to the link's stub with 2 M3 countersunk screws from the front.")
s10["subs"][0].setdefault("fasteners", ["Spring-ring bar to the link's stub: 2 × M3 × 10 countersunk into heat-set inserts (not drawn)"])

# 13.1 Head: the mast cap is two halves, each in sideways
s13 = st["Head"]
s13["parts"] = ["mast_cap_*" if p == "mast_cap" else p for p in s13["parts"]]
sub = s13["subs"][0]
sub["caption"] = ("Close the two mast cap halves round the top bracket, the belt idler and the mast from the sides and join them with "
                  "2 M3 screws, then fit the pan motor sleeve on top.")
sub["moves"] = [{"parts": ["mast_cap_l"], "from": [0, 1, 0], "dist": 120, "t": [0, 0.4]},
                {"parts": ["mast_cap_r"], "from": [0, -1, 0], "dist": 120, "t": [0.05, 0.45]},
                {"parts": ["pan_sleeve"], "from": [0, 0, 1], "dist": 200, "t": [0.5, 1]}]
sub["fasteners"] = ["Mast cap halves: 2 × M3 × 16 into heat-set inserts", "Head screws (not drawn: no position in the CAD yet)"]

if "--keep-findings" not in sys.argv:
    sd["findings"] = []
json.dump(sd, open(sys.argv[2], "w"), indent=1, ensure_ascii=False)
print("written", sys.argv[2])
