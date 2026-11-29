"""Scratch copy of rnd/video/web_steps.json with the lift cover moved from 16.1 to a new sub-step right after 5.4 (the lift
cartridge's ear bolts), before the mast and the belt duct (5.5). For the guide owner's decision; not committed.
python seqpatch.py <repo>/rnd/video/web_steps.json <out.json>"""
import json, sys, copy
sd = json.load(open(sys.argv[1]))
st16 = sd["steps"][15]
sub = st16["subs"][0]
mv = [m for m in sub["moves"] if m["parts"] == ["lift_cover"]][0]
sub["moves"] = [m for m in sub["moves"] if m["parts"] != ["lift_cover"]]
sub["caption"] = "Fit the spine pod and the back plate behind the torso."
st5 = sd["steps"][4]
k = [j for j, s in enumerate(st5["subs"]) if s.get("hx") == 3][0]
new = dict(caption="Fit the lift cover over the lift drive (its pocket closes over the lift lead's plug), 4 × M3 into the deck.",
           moves=[dict(mv, t=[0, 0.9])], dur=2.4)
st5["subs"].insert(k + 1, new)
st16["parts"] = [p for p in st16["parts"] if p != "lift_cover"]
st5["parts"].append("lift_cover")
# the belt duct (next sub-step: mast, cam lever, duct from −x) now has to come in over the cover's chimney and drop into it
for s in st5["subs"]:
    for m in list(s["moves"]):
        if m["parts"] == ["belt_duct"]:
            t0, t1 = m["t"]
            m["t"] = [t0, t0 + 0.75 * (t1 - t0)]
            s["moves"].append(dict(parts=["belt_duct"], **{"from": [0, 0, 1]}, dist=8, t=[t0 + 0.75 * (t1 - t0), t1]))
json.dump(sd, open(sys.argv[2], "w"), indent=1)
print("lift cover moved to step 5 sub", k + 2)
