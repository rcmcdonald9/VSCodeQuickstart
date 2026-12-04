"""Bring-up step 1 for a SteadyWin GIM: CAN protocol discovery on ONE motor (Fable review M4).
python -m sw.gim_discover --bus socketcan:can0 --id 1 [--enable]        (the Step-1 GIM6010-8, alone on the bus)
python -m sw.gim_discover --bus virtual                                  (rehearsal against a simulated MIT-style drive)

The safety concept (sw/safety.py: total-torque bound kp·e + kd·ė + τ_ff, torque feedback for the collision observer, the
drive's CAN timeout, a torque limit in flash) assumes an MIT / impedance mode on every GIM driver. Nothing public confirms
that for the SDC104 (GIM6010-8), the SDC303 (GIM8108-36) or the GIM8108-8's driver (docs/sw/gim_protocol_notes.md).
So before any other GIM is bought, this tool finds out what the one Step-1 motor speaks, in three phases, and writes
docs/sw/gim_discovery_<date>.md + .json. It never commands torque unless `--enable` is given and the operator confirms,
and then only a zero-gain MIT frame (kp = kd = τ_ff = 0: no torque even if the layout is right).

1. **Listen** (2 s, no frames sent): does the drive broadcast anything on its own (status/heartbeat IDs)?
2. **Probe, no torque.** First the SteadyWin manual v2.0 MIT-protocol queries (W50a; sw/drivers/gim.py): PING (1 byte
   0x01: 485 ID, CAN ID, model, firmware) and, if it answers, STATUS (1 byte 0x02: mode, torque switch, input voltage,
   ErrorCode, temperatures) and register reads (3-byte frames, no writes): ID (7), CAN_ID (14), mode (33), calibration
   (403), fault (495), torque switch (512), the MIT ranges 330-348. A PING answer counts only if its CAN_ID byte equals
   the arbitration ID it came on. If PING gets no answer, the generic Ben Katz / MIT "exit motor mode" frame (FF×7 FD;
   NB manual v2.0 says the GIM does NOT answer it) as before; then IDs 1–8 if nothing answered. Every reply is logged raw;
   8-byte replies are decoded with the MIT feedback layout under the candidate ranges (P_MAX 12.5 / 95.5, V_MAX 30 / 45 /
   65, T_MAX 10 / 18 / 54) and checked for plausibility (finite, |p| < P_MAX).
3. **Optional, `--enable` (motor in its fixture, PSU limited to 1 A):** torque on / enter motor mode (FF×7 FC), 200 ms of
   zero-gain MIT frames while the operator turns the output by hand (the decoded position must follow), torque off (FF×7
   FD). On a drive that answered PING this runs only if register 33 reads 6 (MIT): in position mode "torque on" would
   drive to whatever goal position is stored.

What it cannot discover (stays TODO in sw/drivers/gim.py; GIM_KNOWN "bench"): the CAN timeout (not in the manual), a
current / torque limit register and whether a CAN write survives a power cycle (rig_1a), the ERR nibble's codes.
Exit criteria for Step 1 of the M1 kit: docs/M1_READINESS.md.
"""
from __future__ import annotations

import argparse
import datetime as _dt
import json
import math
import time
from pathlib import Path

from sw.drivers import gim as G
from sw.drivers.mit import DISABLE, ENABLE, Ranges, pack_cmd, unpack_feedback

# registers read (never written) on a drive that answers PING: name → (address, bytes, signed, scale); manual v2.0
GIM_READS = {"id": (7, 1, False, 1), "can_id": (14, 1, False, 1), "mode": (33, 1, False, 1), "calib": (403, 1, False, 1),
             "fault": (495, 1, False, 1), "torque_on": (512, 1, False, 1),
             "p_max": (330, 2, True, 0.01), "p_min": (332, 2, True, 0.01), "v_max": (334, 2, True, 0.01), "v_min": (336, 2, True, 0.01),
             "t_max": (338, 2, True, 0.002), "t_min": (340, 2, True, 0.002), "kp_max": (342, 2, True, 0.01), "kd_max": (346, 2, True, 0.01)}

OUT = Path(__file__).resolve().parent.parent / "docs" / "sw"
CANDIDATE_RANGES = [Ranges(12.5, 30.0, 10.0), Ranges(12.5, 65.0, 18.0), Ranges(95.5, 45.0, 18.0), Ranges(12.5, 45.0, 54.0)]


def _decode(data):
    """MIT feedback decodes under each candidate range; plausibility = finite and inside the range."""
    if len(data) != 8:
        return []
    out = []
    for r in CANDIDATE_RANGES:
        f = unpack_feedback(data, r)
        ok = all(math.isfinite(f[k]) for k in ("p", "v", "t")) and abs(f["p"]) < r.p_max * 0.999
        out.append(dict(ranges=(r.p_max, r.v_max, r.t_max), id=f["id"], err=f["err"], p=round(f["p"], 4), v=round(f["v"], 3),
                        t=round(f["t"], 3), temp=(f["t_mos"], f["t_rotor"]), plausible=bool(ok)))
    return out


def _collect(bus, seconds):
    """All frames for `seconds` (raw: arbitration ID, data hex)."""
    t_end = time.monotonic() + seconds
    seen = []
    while time.monotonic() < t_end:
        bus.drain()
        for aid, q in list(bus.inbox.items()):
            while q:
                st, d = q.popleft()
                seen.append((aid, d))
        time.sleep(0.002)
    return seen


def discover(bus, node_id=1, enable=False, confirm=lambda text: False, turn=None, log=print):
    rep = dict(date=_dt.date.today().isoformat(), node_id=node_id, phases={})
    bus.clear()
    idle = _collect(bus, 2.0)
    rep["phases"]["listen"] = dict(frames=len(idle), ids=sorted({a for a, _ in idle}),
                                  sample=[(hex(a), d.hex(" ")) for a, d in idle[:8]])
    log(f"listen: {len(idle)} frames, IDs {[hex(a) for a in rep['phases']['listen']['ids']]}")
    probes, gim = [], None
    for nid in [node_id] + [i for i in range(1, 9) if i != node_id]:
        g = _gim_probe(bus, nid)                                 # manual v2.0 PING / STATUS / register reads: no torque
        if g is not None:
            probes.append(dict(sent_to=nid, frame=G.PING.hex(" "), gim=g, replies=[dict(arb=g["arb"], data=g["ping_raw"], mit=[])]))
            gim = gim or g
            if nid == node_id:
                break
            continue
        bus.send(nid, DISABLE)                                   # exit motor mode: no torque on any MIT-family drive
        rx = _collect(bus, 0.05)
        probes.append(dict(sent_to=nid, frame=DISABLE.hex(" "), replies=[dict(arb=hex(a), data=d.hex(" "), mit=_decode(d)) for a, d in rx]))
        if rx and nid == node_id:
            break
    rep["phases"]["probe"] = probes
    rep["gim"] = gim
    answered = [p for p in probes if p["replies"]]
    mit_ok = [p for p in answered if any(any(c["plausible"] for c in r["mit"]) for r in p["replies"])]
    log(f"probe: {len(answered)} ID(s) answered; SteadyWin PING from {[p['sent_to'] for p in probes if 'gim' in p]}; "
        f"MIT-plausible exit-motor-mode replies from {[p['sent_to'] for p in mit_ok]}")
    gim_mit = gim is not None and gim["regs"].get("mode") == G.GIM6010["CTRL_MODE_MIT"]
    target = gim["node"] if gim_mit else (mit_ok[0]["sent_to"] if mit_ok and gim is None else None)
    if enable and target is not None and confirm("Motor in its fixture, PSU limited to 1 A, hands clear except to turn the output: enter motor mode with ZERO gains?"):
        nid = target
        r = gim["ranges"] if gim_mit and gim.get("ranges") else CANDIDATE_RANGES[0]
        bus.send(nid, ENABLE)
        trace = []
        t_end = time.monotonic() + 0.2
        while time.monotonic() < t_end:
            bus.send(nid, pack_cmd(0.0, 0.0, 0.0, 0.0, 0.0, r))     # kp = kd = τ_ff = 0: no torque
            for a, d in _collect(bus, 0.004):
                f = unpack_feedback(d, r)
                trace.append((round(f["p"], 4), round(f["v"], 3), round(f["t"], 3), f["err"]))
            if turn is not None:
                turn()
        bus.send(nid, DISABLE)
        _collect(bus, 0.02)
        ps = [x[0] for x in trace]
        rep["phases"]["enable"] = dict(node=nid, frames=len(trace), p_span=round(max(ps) - min(ps), 4) if ps else None,
                                      t_max_seen=max((abs(x[2]) for x in trace), default=None), err_codes=sorted({x[3] for x in trace}))
        log(f"enable (zero gains): {len(trace)} feedback frames, position span {rep['phases']['enable']['p_span']} rad while turned by hand")
    en = rep["phases"].get("enable")
    if gim is not None and en and en["frames"]:
        mit_ok = mit_ok or [dict(sent_to=en["node"])]
    v = (f"SteadyWin MIT protocol (manual v2.0) answers on ID {gim['node']} / CAN_ID {gim['ping']['can_id']}, mode "
         f"{gim['regs'].get('mode')} ({G.MODES.get(gim['regs'].get('mode'), '?')})" +
         ("" if gim_mit else ": NOT MIT: set control mode 6 (register 33, CAN §1.3) in the vendor tool and re-run before --enable") +
         ("; zero-gain trace taken" if en else "") + ": compare with sw/drivers/gim.py GIM6010, then the bench items (GIM_KNOWN 'bench')"
         if gim is not None else
         "MIT-family frames answered (exit-motor-mode → MIT feedback layout plausible) but no SteadyWin PING answer: a "
         "different firmware than manual v2.0; compare CONTROL/FEEDBACK/ENABLE/DISABLE/CODEC in sw/drivers/gim.py" if mit_ok else
         "no MIT-style answer: the drive may run SteadyWin's own protocol (forum reports for GIM8115-9) or need MIT mode selected "
         "in the vendor tool first; do not buy more GIMs until this is resolved" if answered else
         "no answer at all: check the DIP switch is on CAN (manual v2.0 GUI §2), bit rate (1 Mbit/s, standard frames), "
         "termination, node ID with the vendor tool, then re-run")
    rep["verdict"] = v
    rep["mit_plausible"] = bool(mit_ok)
    return rep


def _gim_probe(bus, nid, wait=0.1):
    """Manual v2.0 PING → STATUS → register reads on one ID (nothing written). None if no genuine PING answer."""
    bus.send(nid, G.PING)
    rx = [(a, d) for a, d in _collect(bus, wait) if len(d) == 8]
    hit = next(((a, d) for a, d in rx if G.parse_ping(d)["can_id"] == (a & 0xFF)), None)   # CAN_ID byte = its own arb ID
    if hit is None:
        return None
    a_fb, d = hit
    out = dict(node=nid, arb=hex(a_fb), ping_raw=d.hex(" "), ping=G.parse_ping(d), regs={})
    bus.send(nid, G.STATUS)
    st = [d for a, d in _collect(bus, wait) if a == a_fb and len(d) == 8]
    out["status"] = G.parse_status(st[0]) if st else None
    for name, (reg, n, signed, scale) in GIM_READS.items():
        bus.send(nid, G.read_frame(reg, n))
        got = [d for a, d in _collect(bus, 0.05) if a == a_fb and len(d) == n]
        if got:
            raw = int.from_bytes(got[0], "little", signed=signed)
            out["regs"][name] = round(raw * scale, 4) if scale != 1 else raw
    rg = out["regs"]
    out["faults"] = G.fault_names(rg["fault"]) if "fault" in rg else None
    if all(k in rg for k in ("p_max", "v_max", "t_max", "kp_max", "kd_max")):
        out["ranges"] = Ranges(rg["p_max"], rg["v_max"], rg["t_max"], rg["kp_max"], rg["kd_max"])
        out["ranges_symmetric"] = all(abs(rg.get(k.replace("max", "min"), -rg[k]) + rg[k]) < 1e-6 for k in ("p_max", "v_max", "t_max"))
    return out


def write(rep, tag=""):
    OUT.mkdir(parents=True, exist_ok=True)
    jp = OUT / f"gim_discovery_{rep['date']}{tag}.json"
    jp.write_text(json.dumps(rep, indent=1, default=str))
    L = [f"# GIM protocol discovery {rep['date']}{tag} (generated by `python -m sw.gim_discover`)", "",
         f"Node ID tried first: {rep['node_id']}. **Verdict:** {rep['verdict']}.", "",
         f"- Listen (2 s, nothing sent): {rep['phases']['listen']['frames']} frames on {rep['phases']['listen']['ids']}",
         ] + [f"- Probe → ID {p['sent_to']}: " + ("; ".join(f"{r['arb']} [{r['data']}] MIT plausible under "
              f"{[c['ranges'] for c in r['mit'] if c['plausible']]}" for r in p["replies"]) or "no reply") for p in rep["phases"]["probe"]]
    g = rep.get("gim")
    if g:
        L.append(f"- SteadyWin PING → ID {g['node']}: answer on {g['arb']} {g['ping']}; status {g['status']}; registers {g['regs']}; "
                 f"faults {g['faults']}; ranges symmetric {g.get('ranges_symmetric')}")
    if "enable" in rep["phases"]:
        e = rep["phases"]["enable"]
        L.append(f"- Enable with zero gains on ID {e['node']}: {e['frames']} frames, position span {e['p_span']} rad, |τ| ≤ {e['t_max_seen']}, status codes {e['err_codes']}")
    L += ["", "Still open after manual v2.0 (sw/drivers/gim.py GIM_KNOWN 'bench'): the CAN timeout (undocumented), a current / torque "
          "limit register, whether a CAN register write survives a power cycle, the ERR nibble's codes and enable state. See "
          "docs/sw/gim_protocol_notes.md."]
    (OUT / f"gim_discovery_{rep['date']}{tag}.md").write_text("\n".join(L) + "\n")
    return jp


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--bus", default="virtual")
    ap.add_argument("--id", type=lambda x: int(x, 0), default=1, help="node ID (decimal or 0x..)")
    ap.add_argument("--enable", action="store_true", help="phase 3: zero-gain motor mode (asks for confirmation)")
    a = ap.parse_args(argv)
    from sw.drivers.canbus import CanBus
    if a.bus == "virtual":
        rep = rehearse(enable=a.enable)
        tag = "_virtual"
    else:
        bus = CanBus(a.bus)
        print("Step 1a: the GIM alone on the bus on its rig plate, hub + index disc only, supply 24.0 V / 1.0 A, its OFF button "
              "in reach (docs/M1_RIG.md).")
        rep = discover(bus, a.id, a.enable, confirm=lambda t: input(t + " [type yes] ").strip() == "yes")
        bus.close()
        tag = ""
    print(f"report: {write(rep, tag)}")


def rehearse(enable=True, log=print):
    """Against a simulated drive that speaks the MIT family (the SIM PLACEHOLDER table): the tool's own test."""
    import numpy as np
    import can
    from sw.drivers.canbus import CanBus
    from sw.virtual_arm import SIM_GIM, SimMotor
    ch = f"gimdisc{time.monotonic_ns()}"
    peer = can.Bus(interface="virtual", channel=ch)
    mt = SimMotor("yaw", "gim6010", 1, 0x11, 1.0, SIM_GIM, np.random.default_rng(0), 10.0)
    mt.power(True, 0.0)
    mt._last_p = 0.0
    send = lambda a, d: peer.send(can.Message(arbitration_id=a, data=d, is_extended_id=False))
    q = [0.0]

    def pump():
        while True:
            m = peer.recv(0.0)
            if m is None:
                return
            if mt.handle(m.arbitration_id, bytes(m.data), time.monotonic(), send):
                mt.feedback(q[0], 0.0, send)
    bus = CanBus(f"virtual:{ch}")
    bus.pump = pump

    def turn():
        q[0] += 0.01
    rep = discover(bus, 1, enable, confirm=lambda t: True, turn=turn, log=log)
    bus.close()
    peer.shutdown()
    return rep


if __name__ == "__main__":
    main()
