"""Table-driven CAN actuator driver (S1): one driver class, one protocol table per motor family.

A protocol table is plain data: arbitration-ID expressions, frame templates, register numbers and units. The
DM-J4310 table (sw/drivers/mit.py `DM_J4310`) is filled; the GIM6010 table (sw/drivers/gim.py `GIM6010`) is filled from the
SteadyWin manual v2.0 where it answers (W50a) and keeps TODOs for what only the bench can tell. `TableDriver` refuses to
talk to a motor whose table still has a TODO in a field it needs (`missing()` lists them), so a half-filled table fails
loudly at enumeration, not halfway through a move.

Template syntax (1 to 8 tokens, space separated; the DM-J4310 uses 8, the GIM's register frames are 3 / 7 bytes): a hex
byte ("FF"), a placeholder ({id_lo} {id_hi} = command ID little endian, {reg} = one-byte register number, {reg_lo}
{reg_hi} = two-byte register number, {len} = register width in bytes, {v0}..{v3} = the register value little endian,
padded with the table's PARAM_PAD) or "*" (any byte; only in reply patterns). Register formats: u8 i8 u16 i16 u32 i32
f32; REG_SCALE gives physical units per count. PARAM_REPLY_SIZED: the reply is just the register's bytes (told from the
8-byte feedback by its length); PARAM_WRITE_ACK: the drive acknowledges a write instead of echoing it (then read back).
Arbitration-ID expressions: "{id}" (command ID from the CAN map), "{fb}" (feedback/master ID), hex/decimal constants and
"+", e.g. "0x7FF", "0x100+{id}".

Units at the joint output (after belt ratio and direction sign): rad, rad/s, N·m. The motor side is what the drive
sees. q_joint = sign · p_motor / ratio − offset (offset = the calibrated zero, set by sw/bringup.py).
"""
from __future__ import annotations

import struct
import time

from .gim import JointDriver
from .mit import Ranges, pack_cmd, unpack_feedback

TODO = None

# Fields a driver needs before it may talk to a motor, by use
NEEDED = {
    "identify": ("CONTROL", "FEEDBACK", "PARAM_READ", "PARAM_REPLY", "REG.fw_version", "REG.esc_id", "REG.mst_id", "STATUS_OK"),
    "limits": ("PARAM_WRITE", "PARAM_SAVE", "TORQUE_LIMIT_REG", "TORQUE_LIMIT_UNIT", "REG.can_timeout", "CAN_TIMEOUT_UNIT_S"),
    "motion": ("CODEC", "RANGES", "ENABLE", "DISABLE", "CLEAR_ERROR", "REFRESH", "STATUS_ENABLED"),
}


# Frame plausibility gate (TableDriver.poll), joint-side units: rad/s, rad/s², s, rad, rad/s, °C. v_max is twice the
# supervisor's V_FAULT; slack_s covers frames bunched by bus jitter (two samples received in one cycle). Sized so that a
# 2 ms frame spacing passes any physical motion of these joints (wrist pitch: 7 N·m peak / 0.02 kg·m² ≈ 350 rad/s² →
# 0.7 rad/s per frame, under the 2.3 rad/s bound) while a flipped high bit in position (≥ bit 9, 0.2 rad), velocity
# (≥ bit 8, 3.7 rad/s) or a temperature byte is dropped.
# Torque is NOT gated: the reported torque legitimately jumps within one frame (enable, gain or feed-forward switches),
# so a torque bound rejected good frames on a clean bus and still let small corruptions through to the collision
# observer (docs/sw/bus_realism.md). Torque corruption is fixed at the source (the CAN interface) and caught by the soak
# test (no implausible frame in 2 h).
GATE = dict(v_max=8.0, a_max=150.0, slack_s=0.010, dp0=0.02, dv0=0.5, dtemp=5.0, n_reanchor=3)


class ProtocolTodo(RuntimeError):
    pass


def get(table, key):
    if key.startswith("REG."):
        return (table.get("REG") or {}).get(key[4:], TODO)
    return table.get(key, TODO)


def missing(table, uses=("identify", "limits", "motion")):
    out = []
    for u in uses:
        for k in NEEDED[u]:
            v = get(table, k)
            if v is TODO or (isinstance(v, tuple) and any(x is TODO for x in v)):
                out.append(k)
    tl = get(table, "TORQUE_LIMIT_REG")
    if "limits" in uses and tl is not TODO and get(table, f"REG.{tl}") is TODO:
        out.append(f"REG.{tl}")
    if "limits" in uses and get(table, "TORQUE_LIMIT_UNIT") == "A" and get(table, "KT_NM_PER_A") is TODO:
        out.append("KT_NM_PER_A")
    if get(table, "CODEC") not in (TODO, "mit"):
        out.append("CODEC (only 'mit' is implemented: the safety supervisor bounds kp·e + kd·ė + τ_ff)")
    return out


def arb(expr, can_id, fb_id):
    total = 0
    for term in str(expr).replace("{id}", str(can_id)).replace("{fb}", str(fb_id)).split("+"):
        total += int(term.strip(), 0)
    return total


FMT_SIZE = {"u8": 1, "i8": 1, "u16": 2, "i16": 2, "u32": 4, "i32": 4, "f32": 4}   # register value widths, bytes
_FMT_STRUCT = {"u8": "<B", "i8": "<b", "u16": "<H", "i16": "<h", "u32": "<I", "i32": "<i", "f32": "<f"}


def _value_bytes(value, fmt, pad=0x00):
    """4 value bytes: the register value little endian in its width (FMT_SIZE), the rest `pad` (GIM: FF)."""
    n = FMT_SIZE[fmt]
    if value is None:
        return bytes([0] * n + [pad] * (4 - n))
    if fmt == "f32":
        vb = struct.pack("<f", float(value))
    else:
        bits = 8 * n
        vb = (int(value) & ((1 << bits) - 1)).to_bytes(n, "little")
    return vb + bytes([pad] * (4 - n))


def build(template, can_id, reg=0, value=None, fmt="u32", pad=0x00):
    """Template → frame (1 to 8 bytes). {reg} is a one-byte register number; {reg_lo} {reg_hi} a two-byte one (GIM) and
    {len} the register width in bytes (FMT_SIZE[fmt])."""
    vb = _value_bytes(value, fmt, pad)
    subs = {"{id_lo}": can_id & 0xFF, "{id_hi}": (can_id >> 8) & 0xFF, "{reg}": reg & 0xFF,
            "{reg_lo}": reg & 0xFF, "{reg_hi}": (reg >> 8) & 0xFF, "{len}": FMT_SIZE[fmt],
            "{v0}": vb[0], "{v1}": vb[1], "{v2}": vb[2], "{v3}": vb[3]}
    out = []
    for tok in template.split():
        out.append(subs[tok] if tok in subs else int(tok, 16))
    assert 1 <= len(out) <= 8, template
    return bytes(out)


def sized(template, fmt):
    """A reply template cut to a register's width: value tokens {vN} with N >= FMT_SIZE[fmt] are dropped (the GIM answers
    a register read with exactly the register's bytes, nothing else: manual v2.0 CAN §2.3)."""
    n = FMT_SIZE[fmt]
    return " ".join(t for t in template.split() if not (t.startswith("{v") and int(t[2]) >= n))


def matcher(template, can_id, reg):
    """A reply pattern → callable(data) → bool. Value bytes and '*' match anything; the length must match the template."""
    want = []
    for tok in template.split():
        if tok in ("*", "{v0}", "{v1}", "{v2}", "{v3}"):
            want.append(None)
        elif tok == "{id_lo}":
            want.append(can_id & 0xFF)
        elif tok == "{id_hi}":
            want.append((can_id >> 8) & 0xFF)
        elif tok in ("{reg}", "{reg_lo}"):
            want.append(reg & 0xFF)
        elif tok == "{reg_hi}":
            want.append((reg >> 8) & 0xFF)
        else:
            want.append(int(tok, 16))
    return lambda d: len(d) == len(want) and all(w is None or w == b for w, b in zip(want, d))


def parse(template, data):
    """Inverse of build(): None if the length or a constant byte differs, else {'id': .., 'reg': .., 'value_bytes': ..}."""
    toks = template.split()
    if len(data) != len(toks):
        return None
    out, vb, lo, hi, rlo, rhi = {}, [0, 0, 0, 0], None, None, None, None
    for tok, b in zip(toks, data):
        if tok == "*":
            continue
        if tok == "{id_lo}":
            lo = b
        elif tok == "{id_hi}":
            hi = b
        elif tok == "{reg}":
            out["reg"] = b
        elif tok == "{reg_lo}":
            rlo = b
        elif tok == "{reg_hi}":
            rhi = b
        elif tok == "{len}":
            out["len"] = b
        elif tok.startswith("{v"):
            vb[int(tok[2])] = b
        elif int(tok, 16) != b:
            return None
    if lo is not None:
        out["id"] = lo | ((hi or 0) << 8)
    if rlo is not None:
        out["reg"] = rlo | ((rhi or 0) << 8)
    out["value_bytes"] = bytes(vb)
    return out


def decode_value(vb, fmt):
    n = FMT_SIZE[fmt]
    return struct.unpack(_FMT_STRUCT[fmt], bytes(vb[:n]))[0]


def reply_value(template, data, fmt):
    toks = template.split()
    vb = bytes(data[toks.index(f"{{v{i}}}")] for i in range(FMT_SIZE[fmt]))
    return decode_value(vb, fmt)


class TableDriver(JointDriver):
    """One actuator on a `CanBus` (sw/drivers/canbus.py), speaking the protocol in `table`."""

    def __init__(self, bus, name, can_id, fb_id, ratio, table, sign=1, offset=0.0):
        super().__init__(bus, can_id, ratio)
        self.name, self.fb, self.table, self.sign, self.offset = name, fb_id, table, int(sign), float(offset)
        rg = table.get("RANGES") or {}
        self.r = Ranges(**rg) if rg and TODO not in rg.values() else Ranges()
        self._replies = []            # param replies seen while polling feedback
        self.idle = None              # callable run while waiting for a register reply (one control cycle)
        self.gate = True              # frame plausibility gate (poll)
        self._acc, self._acc_t, self._n_rej, self._last_status = None, None, 0, None
        self.rejected = self.held = 0
        self.stamp = None
        self.state = dict(p=float("nan"), v=float("nan"), t=float("nan"), temp=None, err=0, status=None)

    # ---- plumbing
    def missing(self, uses=("identify", "limits", "motion")):
        return missing(self.table, uses)

    def _need(self, *keys):
        bad = [k for k in keys if get(self.table, k) is TODO]
        if bad:
            raise ProtocolTodo(f"{self.name}: protocol table field(s) {bad} are TODO ({self.table.get('NAME')})")

    def _send(self, key, reg=0, value=None, fmt="u32"):
        self._need(key)
        a, tpl = self.table[key]
        self.bus.send(arb(a, self.id, self.fb), build(tpl, self.id, reg, value, fmt, self.table.get("PARAM_PAD", 0x00)))

    def _fb_arb(self):
        return arb(self.table["FEEDBACK"], self.id, self.fb)

    def _take(self):
        """All frames on the feedback ID since the last call: param replies are stashed, feedback frames returned."""
        self.bus.drain()
        q = self.bus.inbox.get(self._fb_arb())
        frames = list(q) if q else []
        if q:
            q.clear()
        tpl = self.table.get("PARAM_REPLY")
        fbs = []
        for st, d in frames:
            if len(d) != 8 or (tpl and tpl[1] and self._is_param_reply(d)):    # MIT feedback is always 8 bytes
                self._replies.append(d)
            else:
                fbs.append((st, d))
        return fbs

    def _is_param_reply(self, d):
        if self.table.get("PARAM_REPLY_SIZED"):
            return len(d) < 8          # GIM: replies are told from 8-byte feedback by their length only (manual v2.0 CAN §2)
        tpl = self.table["PARAM_REPLY"][1]
        toks = tpl.split()
        if len(d) != len(toks):
            return False
        # a reply carries our command ID in the {id_lo}/{id_hi} slots and a known opcode where the template has a constant
        ok_ops = self.table.get("PARAM_REPLY_OPS", ())
        for i, tok in enumerate(toks):
            if tok == "{id_lo}" and d[i] != (self.id & 0xFF):
                return False
            if tok == "{id_hi}" and d[i] != ((self.id >> 8) & 0xFF):
                return False
            if tok == "*" and ok_ops and i == self.table.get("PARAM_REPLY_OP_BYTE", -1) and d[i] not in ok_ops:
                return False
        return True

    def set_offset(self, offset):
        """New calibrated zero; the last feedback is re-expressed in it so the loop sees no jump in age or frame."""
        self.state["p"] = self.state["p"] + self.offset - offset
        self.offset = float(offset)

    # ---- special frames
    def enable(self):
        self._send("ENABLE")

    def disable(self):
        self._send("DISABLE")

    def set_zero(self):
        self._send("SET_ZERO")

    def clear_error(self):
        self._send("CLEAR_ERROR")

    def refresh(self):
        self._send("REFRESH")

    # ---- control
    def command(self, p, v, kp, kd, t_ff):
        g, s = self.ratio, self.sign
        self.bus.send(arb(self.table["CONTROL"], self.id, self.fb),
                      pack_cmd(s * g * (p + self.offset), s * g * v, kp / g ** 2, kd / g ** 2, s * t_ff / g, self.r))

    def decode(self, d):
        fb = unpack_feedback(d, self.r)
        g, s = self.ratio, self.sign
        ok = self.table.get("STATUS_OK", (0,))
        return dict(p=s * fb["p"] / g - self.offset, v=s * fb["v"] / g, t=s * fb["t"] * g, temp=max(fb["t_mos"], fb["t_rotor"]),
                    status=fb["err"], err=0 if fb["err"] in ok else fb["err"], id=fb["id"], p_motor=fb["p"], v_motor=fb["v"], t_motor=fb["t"])

    def _plausible(self, new, st):
        """Frame plausibility gate (bus-realism finding, docs/sw/bus_realism.md): a payload that passed the CAN CRC can
        still be corrupt (a buggy controller driver / adapter firmware). Compared with the last accepted frame, motor
        side: a position jump faster than GATE v_max, a velocity jump faster than a_max, a temperature jump > dtemp °C is
        rejected (= a lost frame: the supervisor's stale-feedback check still bounds how many can be lost). A drive error
        status must be seen on two frames in a row. After n_reanchor rejects in a row the newest frame is taken (the
        reference itself was wrong, or the drive was power-cycled and re-zeroed)."""
        G, old = GATE, self._acc
        if not self.gate or old is None:
            return True
        if self._n_rej >= G["n_reanchor"]:
            return True
        dt = max(st - self._acc_t, 0.0) + G["slack_s"]
        r = self.ratio
        if abs(new["p_motor"] - old["p_motor"]) > r * (G["v_max"] * dt + G["dp0"]):
            return False
        if abs(new["v_motor"] - old["v_motor"]) > r * (G["a_max"] * dt + G["dv0"]):
            return False
        if new["temp"] is not None and old["temp"] is not None and abs(new["temp"] - old["temp"]) > G["dtemp"]:
            return False
        return True

    def poll(self):
        """Newest plausible feedback frame (non-blocking); state['fresh'] says whether one arrived since the last poll."""
        fbs = self._take()
        fresh = False
        ok = self.table.get("STATUS_OK", (0,))
        for st, d in fbs:
            nib = self.table.get("FB_ID_NIBBLE", True)       # True / "id": the command ID's low nibble; "fb": the feedback ID's
            if nib and (d[0] & 0x0F) != ((self.fb if nib == "fb" else self.id) & 0x0F):
                continue
            new = self.decode(d)
            if not self._plausible(new, st):
                self._n_rej += 1
                self.rejected += 1
                continue
            if self.gate and new["status"] not in ok and new["status"] != self._last_status:
                self._last_status = new["status"]           # an error status counts from its second frame
                self.held += 1
                continue
            self._last_status = new["status"]
            self._n_rej = 0
            self._acc, self._acc_t = new, st
            self.state = new
            self.stamp = st
            fresh = True
        self.state["fresh"] = fresh
        return self.state

    def wait_feedback(self, timeout=0.02):
        t_end = time.monotonic() + timeout
        while True:
            s = self.poll()
            if s["fresh"]:
                return s
            if time.monotonic() >= t_end:
                return None
            time.sleep(0.0002)

    # ---- registers
    def _reg(self, name):
        """(register number, format, scale): value in physical units = raw × scale (REG_SCALE, default 1)."""
        self._need(f"REG.{name}")
        rid, fmt = self.table["REG"][name]
        return rid, fmt, (self.table.get("REG_SCALE") or {}).get(name, 1)

    def _reply_tpl(self, fmt):
        tpl = self.table["PARAM_REPLY"][1]
        return sized(tpl, fmt) if self.table.get("PARAM_REPLY_SIZED") else tpl

    def _wait_reply(self, rid, timeout, tpl=None):
        """With `self.idle` set (sw/bringup.py does), the wait runs control cycles (heartbeat, hold commands) on the bus
        clock instead of blocking: a register reply that is late or lost then costs cycles, not a heartbeat gap."""
        tpl = tpl or self.table["PARAM_REPLY"][1]
        m = matcher(tpl, self.id, rid)
        clock = self.bus.clock if self.idle is not None else time.monotonic
        t_end = clock() + timeout
        while True:
            self._take()
            for k, d in enumerate(self._replies):
                if m(d):
                    del self._replies[k]
                    return d
            if clock() >= t_end:
                return None
            if self.idle is not None:
                self.idle()
            else:
                time.sleep(0.0002)

    def read_reg(self, name, timeout=0.05, retries=3):
        rid, fmt, scale = self._reg(name)
        tpl = self._reply_tpl(fmt)
        for _ in range(retries):
            self._send("PARAM_READ", rid, None, fmt)
            d = self._wait_reply(rid, timeout, tpl)
            if d is not None:
                v = reply_value(tpl, d, fmt)
                return v * scale if scale != 1 else v
        return None

    def write_reg(self, name, value, timeout=0.05, retries=3):
        """Write (RAM) and return the value the drive echoes, or None. A drive that only acknowledges a write
        (PARAM_WRITE_ACK: the GIM answers 01 / 00, manual v2.0 CAN §2.4) is read back instead; a 00 (refused) is None."""
        rid, fmt, scale = self._reg(name)
        raw = value / scale if scale != 1 else value
        if fmt != "f32":
            raw = int(round(raw))
        ack = self.table.get("PARAM_WRITE_ACK")
        for _ in range(retries):
            self._send("PARAM_WRITE", rid, raw, fmt)
            if ack:
                d = self._wait_reply(rid, timeout, " ".join("*" for _ in ack[1].split()))   # success or refusal
                if d is None:
                    continue
                if d != build(ack[1], self.id):
                    return None
                return self.read_reg(name, timeout, retries)
            d = self._wait_reply(rid, timeout)
            if d is not None:
                v = reply_value(self.table["PARAM_REPLY"][1], d, fmt)
                return v * scale if scale != 1 else v
        return None

    def save(self):
        self._send("PARAM_SAVE")

    def ranges_from_drive(self):
        """Re-read the MIT frame ranges (P_MAX, V_MAX, T_MAX) from the drive so the frames are scaled as the drive scales them."""
        rr = self.table.get("RANGE_REGS") or {}
        vals = {}
        for field, reg in rr.items():
            v = self.read_reg(reg)
            if v is None:
                return None
            vals[field] = float(v)
        # Ranges are symmetric (−max..max; kp, kd 0..max). A drive with its own min registers (GIM: manual v2.0 CAN §3)
        # must hold min = −max (kp/kd min = 0), or every frame would be scaled wrong: refuse rather than guess.
        for field, reg in (self.table.get("RANGE_MIN_REGS") or {}).items():
            lo = self.read_reg(reg)
            want = 0.0 if field.startswith("k") else -vals.get(field.replace("_min", "_max"), float("nan"))
            if lo is None or abs(lo - want) > 1e-6:
                raise ProtocolTodo(f"{self.name}: {reg} = {lo}, expected {want} (asymmetric MIT ranges are not supported)")
        if vals:
            cur = self.r.__dict__.copy()
            cur.update(vals)
            self.r = Ranges(**cur)
        return vals

    # ---- torque limit in drive units
    def torque_limit_to_drive(self, t_joint):
        """Joint-side N·m → the drive's torque-limit register value."""
        unit = self.table["TORQUE_LIMIT_UNIT"]
        t_m = t_joint / self.ratio
        if unit == "Nm":
            return t_m
        if unit == "A":
            kt = self.table.get("KT_NM_PER_A")
            if kt in (TODO, None):
                raise ProtocolTodo(f"{self.name}: KT_NM_PER_A is TODO")
            return t_m / kt
        raise ProtocolTodo(f"{self.name}: unknown TORQUE_LIMIT_UNIT {unit!r}")

    def torque_limit_from_drive(self, raw):
        unit = self.table["TORQUE_LIMIT_UNIT"]
        t_m = raw if unit == "Nm" else raw * self.table["KT_NM_PER_A"]
        return t_m * self.ratio
