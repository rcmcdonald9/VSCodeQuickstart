"""SteadyWin GIM CAN protocol tests (W50a, no hardware).  python -m sw.test_gim

The GIM6010 table in sw/drivers/gim.py is filled from the SteadyWin manual v2.0 (GUI + CAN protocol V2.0 + MIT demo).
These tests hold the code to what the manual documents; nothing here proves the real drive agrees (step 1a does):
1. Frames: the table's templates give the manual's byte layouts (PING / STATUS 1 byte, register read 3 bytes, write
   7 bytes padded with FF, FF×7 FC / FD / FE), register values round-trip in every width (u8 … i32, scaled i16).
2. MIT layout: sw/drivers/mit.py pack_cmd against the manual's own float_to_uint / bit packing (CAN §2.8, §3 p46-49),
   within one count per field; the feedback decode of a frame packed by the manual's layout (byte 0 = ID | ERR << 4).
3. Faults: register 495 bits → named flags (CAN §1.2 p36), reserved bits still a fault, the STATUS answer, the private
   protocol's 29-bit ID with the fault byte.
4. TableDriver on a drive simulated from the manual: register reads (IDs, mode, scaled ranges), the write → 01 ack →
   read-back path, a refused write, asymmetric ranges refused, enable → feedback on CAN_ID with the CAN_ID nibble, the
   MIT command honoured only in mode 6 with the torque on, disable / zero answer nothing, short frames never decoded
   as feedback; the table's remaining TODOs are exactly the bench items.
5. sw/gim_discover.py against that simulated drive: PING / STATUS / register reads found, zero-gain trace in MIT mode;
   in position mode the --enable phase is refused.
"""
from __future__ import annotations

import math
from collections import defaultdict, deque

import numpy as np

from sw.drivers import gim as G
from sw.drivers import protocol as P
from sw.drivers.mit import Ranges, pack_cmd, pack_feedback, unpack_cmd, unpack_feedback


# ---- a GIM drive as manual v2.0 describes it (MIT protocol: message type = data length)
class FakeGim:
    def __init__(self, rid=1, can_id=0x11, mode=6):
        self.mem = bytearray(600)
        self.rid, self.can_id = rid, can_id
        self.mem[7], self.mem[14], self.mem[33] = rid, can_id, mode
        for a, v in ((330, 1250), (332, -1250), (334, 3000), (336, -3000), (338, 5000), (340, -5000), (342, 10000), (344, 0),
                     (346, 500), (348, 0), (350, 7200), (352, 150)):
            self.mem[a:a + 2] = int(v).to_bytes(2, "little", signed=True)
        self.mem[403], self.mem[570], self.mem[571] = 60, 31, 33
        self.p = 0.0
        self.err = 0
        self.writes_refused = {7}          # this fake refuses ID changes over CAN, to exercise the 00 answer

    def i16(self, a):
        return int.from_bytes(self.mem[a:a + 2], "little", signed=True)

    def ranges(self):
        return Ranges(self.i16(330) * 0.01, self.i16(334) * 0.01, self.i16(338) * 0.002, self.i16(342) * 0.01, self.i16(346) * 0.01)

    def fb(self):
        return pack_feedback(self.can_id & 0xF, self.err, self.p, 0.0, 0.0, self.mem[570], self.mem[571], self.ranges())

    def handle(self, arb, d):
        """→ list of (arb, data) answers."""
        if arb != self.rid:
            return []
        out = lambda data: [(self.can_id, bytes(data))]
        if d == G.PING:
            return out([self.rid, self.can_id, 0x10, 0x60, 2, 1, 7, 0])
        if d == G.STATUS:
            v = 2400
            return out([self.mem[33], 14, self.mem[512], v & 0xFF, v >> 8, self.mem[495], self.mem[570], self.mem[571]])
        if len(d) == 3:
            a, n = d[0] | d[1] << 8, d[2]
            return out(self.mem[a:a + n]) if 1 <= n <= 8 else []
        if len(d) == 7:
            a, n = d[0] | d[1] << 8, d[2]
            if n > 4 or a in self.writes_refused or any(b != 0xFF for b in d[3 + n:]):
                return out([0x00])
            self.mem[a:a + n] = d[3:3 + n]
            return out([0x01])
        if len(d) == 8 and d[:7] == b"\xff" * 7:
            if d[7] == 0xFC:
                self.mem[512] = 1
                return out(self.fb())
            if d[7] == 0xFD:
                self.mem[512] = 0
            if d[7] == 0xFE and not self.mem[512]:
                self.p = 0.0
            return []
        if len(d) == 8 and self.mem[512] and self.mem[33] == 6:
            p, v, kp, kd, t = unpack_cmd(d, self.ranges())
            if kp > 0:
                self.p += 0.5 * (p - self.p)          # a crude position response, enough to see the command acted
            return out(self.fb())
        return []


class FakeBus:
    """What TableDriver / gim_discover need from sw/drivers/canbus.CanBus, answering synchronously."""

    def __init__(self, drive):
        self.drive, self.sent = drive, []
        self.inbox = defaultdict(lambda: deque(maxlen=64))
        self.t = 0.0
        self.clock = lambda: self.t

    def send(self, arb, data):
        self.sent.append((arb, bytes(data)))
        self.t += 0.001
        for a, d in self.drive.handle(arb, bytes(data)):
            self.inbox[a].append((self.t, d))

    def drain(self):
        pass

    def clear(self):
        self.inbox.clear()


# ---- 1. frames
def test_frames():
    T = G.GIM6010
    pad = T["PARAM_PAD"]
    assert P.build(T["ENABLE"][1], 1) == b"\xff" * 7 + b"\xfc"
    assert P.build(T["DISABLE"][1], 1) == b"\xff" * 7 + b"\xfd" and P.build(T["SET_ZERO"][1], 1) == b"\xff" * 7 + b"\xfe"
    assert G.PING == b"\x01" and G.STATUS == b"\x02"
    # register read: address 330 = 0x014A little endian, length 2 (CAN §2.3)
    rd = P.build(T["PARAM_READ"][1], 1, 330, None, "i16", pad)
    assert rd == bytes([0x4A, 0x01, 0x02]) == G.read_frame(330, 2), rd.hex()
    # write Operating Mode (33) = 6, one byte, padded FF (CAN §2.4; the demo's set_openting_model frame layout)
    wr = P.build(T["PARAM_WRITE"][1], 1, 33, 6, "u8", pad)
    assert wr == bytes([0x21, 0x00, 0x01, 0x06, 0xFF, 0xFF, 0xFF]) == G.write_frame(33, [6]), wr.hex()
    # torque switch (512 = 0x200) on: the demo's open_torque
    assert P.build(T["PARAM_WRITE"][1], 1, 512, 1, "u8", pad) == bytes([0x00, 0x02, 0x01, 0x01, 0xFF, 0xFF, 0xFF])
    # goal position (532) as the demo packs it: int(2607.5946 · rad), '<i'
    g = int(2607.5946 * (-math.pi / 2))
    assert P.build(T["PARAM_WRITE"][1], 1, 532, g, "i32", pad) == bytes([0x14, 0x02, 0x04]) + g.to_bytes(4, "little", signed=True)
    # every width round-trips through build / parse / decode_value, including negative i16 (MIT min registers)
    for fmt, v in (("u8", 200), ("i8", -5), ("u16", 40000), ("i16", -1250), ("u32", 3_000_000_000), ("i32", -4096), ("f32", 3.25)):
        f = P.parse(T["PARAM_WRITE"][1], P.build(T["PARAM_WRITE"][1], 1, 334, v, fmt, pad))
        assert f["reg"] == 334 and f["len"] == P.FMT_SIZE[fmt], (fmt, f)
        got = P.decode_value(f["value_bytes"], fmt)
        assert (abs(got - v) < 1e-6) if fmt == "f32" else got == v, (fmt, got)
    assert P.build(T["PARAM_WRITE"][1], 1, 332, -1250, "i16", pad)[3:] == bytes([0x1E, 0xFB, 0xFF, 0xFF])
    # a read answer is exactly the register's bytes
    tpl = P.sized(T["PARAM_REPLY"][1], "i16")
    assert tpl == "{v0} {v1}" and P.matcher(tpl, 1, 330)(b"\xe2\x04") and not P.matcher(tpl, 1, 330)(b"\xe2\x04\x00")
    assert P.reply_value(tpl, b"\xe2\x04", "i16") == 1250
    # the DM-J4310 table is untouched: 8-byte templates, 4-byte values
    from sw.drivers.mit import DM_J4310
    b = P.build(DM_J4310["PARAM_WRITE"][1], 0x15, 23, 3.25, "f32")
    assert len(b) == 8 and P.parse(DM_J4310["PARAM_WRITE"][1], b)["reg"] == 23 and P.missing(DM_J4310) == []
    return "GIM frames: FF×7 FC/FD/FE, PING / STATUS, 3-byte read, 7-byte FF-padded write match manual v2.0 (+ demo frames); 7 value widths round-trip ✅"


# ---- 2. MIT layout against the manual's own code (CAN §2.8 p46-47, §3 p47-49), re-implemented here
def _manual_f2u(x, lo, hi, bits):          # the demo's clamp + the manual's truncating conversion
    x = min(max(x, lo), hi)
    return int((x - lo) * ((1 << bits) - 1) / (hi - lo))


def _manual_pack(p, v, kp, kd, t, r):
    P_, V = _manual_f2u(p, -r.p_max, r.p_max, 16), _manual_f2u(v, -r.v_max, r.v_max, 12)
    KP, KD, TQ = _manual_f2u(kp, 0, r.kp_max, 12), _manual_f2u(kd, 0, r.kd_max, 12), _manual_f2u(t, -r.t_max, r.t_max, 12)
    return bytes([P_ >> 8, P_ & 0xFF, V >> 4, (V & 0xF) << 4 | KP >> 8, KP & 0xFF, KD >> 4, (KD & 0xF) << 4 | TQ >> 8, TQ & 0xFF])


def test_mit_layout():
    r = Ranges(**G.GIM6010["RANGES"])
    rng = np.random.default_rng(50)
    worst = 0
    for _ in range(3000):
        x = (rng.uniform(-13, 13), rng.uniform(-31, 31), rng.uniform(0, 100), rng.uniform(0, 5), rng.uniform(-10.5, 10.5))
        a, b = pack_cmd(*x, r), _manual_pack(*x, r)
        ua, ub = unpack_cmd(a, r), unpack_cmd(b, r)
        steps = (2 * r.p_max / 65535, 2 * r.v_max / 4095, r.kp_max / 4095, r.kd_max / 4095, 2 * r.t_max / 4095)
        worst = max(worst, max(round(abs(p - q) / s) for p, q, s in zip(ua, ub, steps)))
    assert worst <= 1, worst                     # ours rounds, the manual truncates: at most one count apart
    # feedback packed by the manual's layout: DATA0 = ID | ERR << 4, POS 16, VEL 12, T 12, T_MOS, T_Rotor (CAN §2.5)
    P_, V, TQ = _manual_f2u(1.0, -12.5, 12.5, 16), _manual_f2u(-2.0, -30, 30, 12), _manual_f2u(0.5, -10, 10, 12)
    d = bytes([0x1 | 0x0 << 4, P_ >> 8, P_ & 0xFF, V >> 4, (V & 0xF) << 4 | TQ >> 8, TQ & 0xFF, 35, 40])
    fb = unpack_feedback(d, r)
    assert fb["id"] == 1 and fb["err"] == 0 and abs(fb["p"] - 1.0) < 1e-3 and abs(fb["v"] + 2.0) < 0.02 and abs(fb["t"] - 0.5) < 0.01
    assert fb["t_mos"] == 35 and fb["t_rotor"] == 40
    # the register defaults scale to the table's RANGES (0.01 units, torque 0.002 N·m: CAN §3 p48)
    assert (1250 * 0.01, 3000 * 0.01, 5000 * 0.002, 10000 * 0.01, 500 * 0.01) == tuple(G.GIM6010["RANGES"].values())
    return f"GIM MIT layout: pack_cmd vs the manual's float_to_uint packing over 3000 commands, worst {worst} count; feedback decode ✅"


# ---- 3. faults
def test_faults():
    assert G.decode_faults(0) == dict(supply_voltage=False, foc_timeout=False, overload=False, motor_overtemp=False,
                                      temp_sensor=False, any=False)
    for bit, name in G.FAULT_BITS.items():
        f = G.decode_faults(1 << bit)
        assert f[name] and f["any"] and G.fault_names(1 << bit) == [name], (bit, f)
    f = G.decode_faults(0b0000_0110)                         # reserved bits 1, 2: unknown but still a fault
    assert f["any"] and f["reserved_bit1"] and f["reserved_bit2"] and not f["supply_voltage"]
    assert G.fault_names(0x61) == ["supply_voltage", "overload", "motor_overtemp"]
    assert G.decode_err_nibble(0) == dict(fault=False, raw=0) and G.decode_err_nibble(0x3)["fault"]
    st = G.parse_status(bytes([6, 14, 1, 0x60, 0x09, 0x20, 41, 45]))   # mode 6, torque on, 24.00 V, overload
    assert st["mode_name"] == "MIT" and st["torque_on"] and abs(st["v_in"] - 24.0) < 1e-9 and st["faults"] == ["overload"]
    pg = G.parse_ping(bytes([1, 0x11, 0x10, 0x60, 2, 1, 7, 0]))
    assert pg["can_id"] == 0x11 and pg["model"] == 0x6010 and pg["fw"] == (2, 1, 7)
    # private protocol 0x01 feedback: fault byte in ID bits 23-16, target ID bits 15-8, CAN_ID bits 7-0 (CAN §1.2 p36)
    arb = G.private_id(0x01, (0x21 << 8) | 0x01, 0x11)
    assert arb == 0x01_21_01_11 and arb < 1 << 29
    typ, d2, mid = G.parse_private_id(arb)
    assert (typ, mid) == (1, 0x11) and G.fault_names(d2 >> 8) == ["supply_voltage", "overload"] and d2 & 0xFF == 1
    # the supervisor's view: the driver passes a nonzero ERR nibble on as err (sw/safety.py latches err != 0)
    assert 0 in G.GIM6010["STATUS_OK"] and all(n not in G.GIM6010["STATUS_OK"] for n in range(1, 16))
    return "GIM faults: register 495 bits named (supply voltage, FOC timeout, overload, motor over-temp, sensor), reserved bits a fault, STATUS / PING / private ID decoded ✅"


# ---- 4. TableDriver with the GIM table on the simulated drive
def test_driver():
    drv = FakeGim(rid=1, can_id=0x11)
    bus = FakeBus(drv)
    d = P.TableDriver(bus, "yaw", 1, 0x11, 1.0, G.GIM6010)
    assert d.read_reg("esc_id") == 1 and d.read_reg("mst_id") == 0x11 and d.read_reg("ctrl_mode") == 6
    assert d.read_reg("calib") == 60 and d.read_reg("t_rotor") == 33
    assert abs(d.read_reg("t_max") - 10.0) < 1e-9 and abs(d.read_reg("p_min") + 12.5) < 1e-9
    rg = d.ranges_from_drive()
    assert rg == dict(p_max=12.5, v_max=30.0, t_max=10.0, kp_max=100.0, kd_max=5.0), rg
    # write → 01 → read back; scaled register written in physical units
    assert d.write_reg("ctrl_mode", 3) == 3 and drv.mem[33] == 3
    assert d.write_reg("ctrl_mode", 6) == 6
    assert abs(d.write_reg("v_max", 45.0) - 45.0) < 1e-9 and drv.i16(334) == 4500
    drv.mem[334:336] = (3000).to_bytes(2, "little", signed=True)
    assert d.write_reg("esc_id", 2) is None and drv.mem[7] == 1          # refused (00) → None, nothing changed
    sent = bus.sent[-1][1]
    assert sent == bytes([7, 0, 1, 2, 0xFF, 0xFF, 0xFF]), sent.hex()
    # asymmetric MIT ranges are refused, not guessed
    drv.mem[332:334] = (-1000).to_bytes(2, "little", signed=True)
    try:
        d.ranges_from_drive()
        raise AssertionError("asymmetric P range accepted")
    except P.ProtocolTodo:
        pass
    drv.mem[332:334] = (-1250).to_bytes(2, "little", signed=True)
    # motion: enable answers feedback on CAN_ID; the nibble is CAN_ID's low bits
    n0 = len(bus.sent)
    d.enable()
    s = d.wait_feedback(0.0)
    assert s is not None and s["status"] == 0 and s["err"] == 0 and s["temp"] == 33, s
    for _ in range(10):
        d.command(0.4, 0.0, 20.0, 0.5, 0.0)
        s = d.poll()
    assert s["fresh"] and abs(s["p"] - 0.4) < 0.01, s
    # a nibble that does not match CAN_ID is not ours
    bus.inbox[0x11].append((bus.t, pack_feedback(0x2, 0, 3.0, 0, 0, 30, 30, d.r)))
    assert not d.poll()["fresh"]
    # short frames on the feedback ID (a late read answer, a write ack) are never decoded as feedback
    bus.inbox[0x11].extend([(bus.t, b"\x01"), (bus.t, b"\xe2\x04")])
    assert not d.poll()["fresh"]
    # a fault nibble reaches the supervisor as err (from its second frame: the plausibility gate)
    drv.err = 0x2
    for _ in range(2):
        d.command(0.4, 0.0, 20.0, 0.5, 0.0)
        s = d.poll()
    assert s["err"] == 2, s
    drv.err = 0
    # disable and zero answer nothing (CAN §2.6, §2.7); zero only with the torque off
    d._replies.clear()
    k = sum(len(q) for q in bus.inbox.values())
    d.disable()
    d.set_zero()
    assert sum(len(q) for q in bus.inbox.values()) == k and drv.mem[512] == 0 and drv.p == 0.0
    # with the torque off an MIT command does nothing (CAN §1.7: mode 6 + torque on)
    d.command(1.0, 0.0, 20.0, 0.5, 0.0)
    assert drv.p == 0.0 and len(bus.sent) > n0
    # what is still TODO is exactly the bench list
    want = {"REG.fw_version", "PARAM_SAVE", "TORQUE_LIMIT_REG", "TORQUE_LIMIT_UNIT", "REG.can_timeout", "CAN_TIMEOUT_UNIT_S",
            "CLEAR_ERROR", "REFRESH", "STATUS_ENABLED"}
    m = set(P.missing(G.GIM6010))
    assert m == want, m
    for k in m:
        assert G.GIM_KNOWN[k][0] == "bench", k
    for k in ("CONTROL", "FEEDBACK", "CODEC", "RANGES", "ENABLE", "DISABLE", "PARAM_READ", "PARAM_WRITE", "STATUS_OK"):
        assert G.GIM_KNOWN[k][0].startswith("manual v2.0"), k
    return (f"GIM TableDriver on a manual-v2.0 drive: IDs / mode / scaled ranges read, write → ack → read-back, refused write → None, "
            f"asymmetric range refused, enable/command/feedback on CAN_ID, short frames ignored; {len(m)} fields left for the bench ✅")


# ---- 5. discovery
def test_discover():
    from sw.gim_discover import discover
    q = lambda *a, **k: None
    bus = FakeBus(FakeGim(rid=1, can_id=0x11, mode=6))
    rep = discover(bus, 1, enable=True, confirm=lambda t: True, log=q)
    g = rep["gim"]
    assert g and g["ping"]["can_id"] == 0x11 and g["regs"]["mode"] == 6 and g["ranges_symmetric"], g
    assert g["status"]["torque_on"] is False and g["faults"] == [] and abs(g["regs"]["t_max"] - 10.0) < 1e-9
    assert rep["phases"]["enable"]["frames"] > 0 and rep["mit_plausible"], rep["phases"].get("enable")
    assert bus.sent[-1][1] == b"\xff" * 7 + b"\xfd"                    # ends with the torque off
    bus2 = FakeBus(FakeGim(rid=1, can_id=0x11, mode=3))                  # position mode: --enable must not run
    rep2 = discover(bus2, 1, enable=True, confirm=lambda t: True, log=q)
    assert "enable" not in rep2["phases"] and "NOT MIT" in rep2["verdict"], rep2["verdict"]
    assert not any(d[:7] == b"\xff" * 7 and d[7] == 0xFC for _, d in bus2.sent)
    return ("gim_discover on a manual-v2.0 drive: PING / STATUS / registers read without writing, zero-gain trace in MIT mode, "
            "--enable refused in position mode ✅")


TESTS = (test_frames, test_mit_layout, test_faults, test_driver, test_discover)


def main():
    for t in TESTS:
        print(t())


if __name__ == "__main__":
    main()
