"""W33c guide-owner sequence patch (rnd/video is not W33c's): writes a copy of rnd/video/web_steps.json with
  6.2  the balancer crank on from inboard after the shaft: the shaft goes in from outboard through the inner wall's 61808
       alone; the crank (Ø44 + the pin-B ear at r 24, W33c) then goes onto the tube's inboard end from inboard (−Y) and the
       hub-tie studs pull it on. In v5 the crank rode in with the shaft through the 61808's Ø40 bore, which the Ø44 disc
       cannot pass (the bracket's Ø52 seat hid that until the ear at r 28.5 met it: 2.5 mm);
  10.1 the roll clock-spring ring's last approach (with its wound spiral and the encoder board) 8 → 1.5 mm along (0, 1, −1):
       the spiral's inner turns ride in the ring 1.85 mm off the hub's core (r 22), so an 8 mm sideways last move dragged
       them across the core (0.95 mm); the spiral's inner end clips onto the hub as the ring slides on, so it can only come
       in nearly on the axis. The bar still clears the link's stub (checker 10.1: 0).
python docs/rnd/w33c/seqpatch_crank_ring.py rnd/video/web_steps.json <out.json>"""
import json
import sys

sd = json.load(open(sys.argv[1]))
n = 0
for st in sd["steps"]:
    for sub in st["subs"]:
        for m in list(sub["moves"]):
            if m.get("parts") == ["{s}_sh_shaft", "{s}_sh_pitch_hub_crank"]:
                m["parts"] = ["{s}_sh_shaft"]
                t0, t1 = m["t"]
                k = sub["moves"].index(m)
                sub["moves"].insert(k + 1, dict(parts=["{s}_sh_pitch_hub_crank"], **{"from": [0, -1, 0]}, dist=40, t=[t1, t1 + 0.2],
                                                exact=True, rdelay=m.get("rdelay", 0.0)))
                for q in sub["moves"]:            # the encoder board and the idler after the crank
                    if q.get("parts") in (["{s}_sh_enc_pcb"], ["{s}_sh_idler_roller"]):
                        q["t"] = [round(max(q["t"][0], t1 + 0.2), 2), max(q["t"][1], round(t1 + 0.39, 2))]
                sub["caption"] = sub["caption"].replace("Fit the one-piece pitch shaft, with its big pulley, into the bracket",
                                                        "Fit the one-piece pitch shaft, with its big pulley, into the bracket from outside, the "
                                                        "balancer crank onto its inboard end from inside (4 hub-tie studs)")
                n += 1
            if m.get("parts") == ["{s}_roll_roll_spring_ring", "{s}_roll_roll_enc_pcb"] and m.get("from") == [0, 1, -1]:
                m["dist"] = 1.5
                n += 1
json.dump(sd, open(sys.argv[2], "w"), indent=1)
print("patched", n, "moves")
