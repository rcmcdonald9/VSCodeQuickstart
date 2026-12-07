"""SteadyWin GIM6010-8 (SDC104 driver) over CAN: interface + the protocol table (S1), filled from the maker's manual (W50a).

Source (W50a, 2026-12-04): the SteadyWin bundle "GIM GUI software manual + 485 protocol V2.0 + CAN protocol V2.0 + MIT
protocol test demo", called **manual v2.0** below. Citations give the part, its section and the printed page number:
"CAN §2.5 p45" = CAN protocol V2.0, section 2.5, page 45; "GUI §4.3 p8"; "demo p52". The register map itself is a
separate spreadsheet the manual points to ("[QD&DD 系列]内存表&Modbus 地址说明.xlsx", reading guide) that we do not have:
only the registers the manual names are filled below. `GIM_KNOWN` carries the status and citation of every field;
`python -m sw.drivers.gim` prints what is still TODO and what step 1a must measure.

What manual v2.0 settles (details in docs/sw/gim_protocol_notes.md, "GIM CAN from manual v2.0"):
- CAN speaks two protocols, a private one (29-bit extended frames) and **MIT, the default** (CAN p35), switched by a
  register and a reboot. MIT: **1 Mbit/s, standard 11-bit frames** (CAN §2 p42). The motor's DIP switch selects CAN or
  RS-485 (GUI §2 p1): it must be on CAN.
- **IDs:** the drive receives on register **ID (7)** and answers on register **CAN_ID (14)**; the maker recommends two
  different values with ID < CAN_ID (CAN p35, §2 p42). In MIT mode the message type is the **data length**: 1 byte 0x01
  PING, 1 byte 0x02 status, 3 bytes register read, 7 bytes register write, 8 bytes FF×7 FC/FD/FE or an MIT command.
- **MIT frames** are the Ben Katz / DM layout of sw/drivers/mit.py bit for bit (CAN §2.5, §2.8 p45-47); the float ranges
  live in registers 330-348 (0.01 units, torque 0.002 N·m; defaults P ±12.5 rad, V ±30 rad/s, T ±10 N·m, Kp 0-100,
  Kd 0-5: CAN §3 p48). FF×7 FC (torque on) answers a feedback frame; FD (torque off) and FE (zero) answer **nothing**.
  The MIT command acts only in control mode 6 (MIT) with the torque switch on (CAN §1.7 p38, GUI §4.4 p10).
- **Faults:** the MIT feedback byte 0 high nibble is "motor fault" (no code list); the full fault byte is register 495,
  bits: 0 supply voltage, 4 FOC timeout, 5 overload, 6 motor over-temperature, 7 temperature-sensor fault, 1-3 reserved
  (CAN §1.2 p36). `decode_faults()` names them; the status query (0x02) returns an ErrorCode byte (CAN §2.2 p43).
- **Seller (aifitlab, 2026-12-07):** the driver has a command timeout, parameter `break_timeout`; "the host must send commands periodically". Default, units, CAN register and flash persistence not given: step 1a finds them.
- **Not in the manual:** a CAN command-loss timeout (none documented; "FOC timeout" is a fault bit, not a command
  watchdog), a current / torque limit register, a save-to-flash command over CAN (the GUI's whole-table download is
  RS-485 only, GUI §5.4 p16), a clear-fault frame, the factory IDs. Step 1a measures them (checklist below).

Day-1 checklist (Step 1a of the M1 kit, docs/M1_RIG.md: ONE GIM6010-8 on the rig's motor plate, hub + index disc only,
the 10 A supply at 24.0 V limited to 1 A, NO safety board needed yet; Fable review 2026-11-28 M1):
1. **Protocol discovery**: DIP switch on CAN, then `python -m sw.gim_discover --bus socketcan:can0 --id <n>`: listen; the
   no-torque probe (PING 0x01 and status 0x02 from manual v2.0, register reads of IDs / mode / fault / ranges; the MIT
   exit-motor-mode frame as the generic fallback); then with `--enable` (only if register 33 reads 6 = MIT, or the
   drive did not answer PING at all) a zero-gain motor-mode trace while you turn the output by hand. Report:
   docs/sw/gim_discovery_<date>.md.
2. Confirm the filled fields against the report (IDs 7 / 14, mode 33 = 6, ranges 330-348 symmetric), set ID < CAN_ID.
3. Measure what the manual leaves open (GIM_KNOWN "bench"): the ERR nibble when enabled / disabled / after a fault;
   whether MIT frames are answered with the torque off; whether a CAN register write survives a power cycle; whether the
   drive stops by itself when frames stop (and after how long); a current / torque limit register (vendor tool's table);
   prove each on the bare motor with `python -m sw.rig_1a --bus socketcan:can0 --joint yaw limits verify impedance
   timeout stall`.
4. `python -m sw.drivers.gim` (no TODO left); with the safety board (Step 1b) and the lever rig:
   `python -m sw.bringup --rig step1 --bus socketcan:can0,can1 --estop gpiod:gpiochip0:17:27 --joints yaw,wpitch`.

Safety (W50a): sw/safety.py does not rely on the drive's CAN timeout. The stop path is the supervisor's own watchdog
(50 ms, latched) and stale-feedback check (20 ms) → STOP → heartbeat dropped → the A5 hardware watchdog opens the
contactor, which removes drive power; a dead host process stops toggling the heartbeat, with the same result. A drive
timeout, if step 1a finds one, is a second layer only.
"""
from __future__ import annotations

TODO = None

# ---------------------------------------------------------------------------------------------------------------------
# GIM6010 protocol table — filled from manual v2.0 (W50a) where it answers; TODO = step-1a bench (see GIM_KNOWN).
# ---------------------------------------------------------------------------------------------------------------------
GIM6010 = {
    "NAME": "SteadyWin GIM6010-8, SDC104 driver (CAN MIT protocol, manual v2.0)",
    "CONTROL": "{id}",        # MIT command on register ID (7) (CAN §2 p42)
    "FEEDBACK": "{fb}",       # every answer on register CAN_ID (14) (CAN §2 p42)
    "CODEC": "mit",           # CAN §2.8 p46 + §3 p48-50: the sw/drivers/mit.py layout bit for bit
    "RANGES": dict(p_max=12.5, v_max=30.0, t_max=10.0, kp_max=100.0, kd_max=5.0),   # register defaults (CAN §3 p48); re-read
    "RANGE_REGS": {"p_max": "p_max", "v_max": "v_max", "t_max": "t_max", "kp_max": "kp_max", "kd_max": "kd_max"},
    "RANGE_MIN_REGS": {"p_min": "p_min", "v_min": "v_min", "t_min": "t_min", "kp_min": "kp_min", "kd_min": "kd_min"},
    "ENABLE": ("{id}", "FF FF FF FF FF FF FF FC"),     # torque switch on; answers one feedback frame (CAN §2.5 p45)
    "DISABLE": ("{id}", "FF FF FF FF FF FF FF FD"),    # torque switch off; NO answer (CAN §2.6 p45-46)
    "SET_ZERO": ("{id}", "FF FF FF FF FF FF FF FE"),   # current position = zero; NO answer (CAN §2.7 p46); torque off only (GUI §4.3 p8)
    "CLEAR_ERROR": TODO,      # not in manual v2.0 (the MIT protocol has no clear-fault frame): bench
    "REFRESH": TODO,          # not in manual v2.0: the status query (1 byte 0x02, CAN §2.2 p43) answers 8 bytes on the
                              # feedback ID, which cannot be told from an MIT feedback frame: it must NOT be used here
    "PARAM_READ": ("{id}", "{reg_lo} {reg_hi} {len}"),                          # 3 bytes, ≤ 8 read (CAN §2.3 p44)
    "PARAM_WRITE": ("{id}", "{reg_lo} {reg_hi} {len} {v0} {v1} {v2} {v3}"),     # 7 bytes, ≤ 4 written (CAN §2.4 p44-45)
    "PARAM_PAD": 0xFF,        # "不够 4 个字节的，需要填充 FF" (CAN §2.4 p45); the demo (p57) says 00 may be what works: bench
    "PARAM_REPLY": ("{fb}", "{v0} {v1} {v2} {v3}"),   # a read answers exactly the register's bytes; nothing on failure (CAN §2.3 p44)
    "PARAM_REPLY_SIZED": True,
    "PARAM_WRITE_ACK": ("{fb}", "01"),                # a write answers 1 byte: 01 success, 00 failure (CAN §2.4 p45)
    "PARAM_SAVE": TODO,       # no save-to-flash command over CAN in manual v2.0 (GUI §5.4 p16: table download is RS-485 only)
    "PARAM_REPLY_OPS": (), "PARAM_REPLY_OP_BYTE": -1,
    "FB_ID_NIBBLE": "fb",     # feedback byte 0 low nibble = controller ID "取 CAN_ID 的低 8 位", masked to 4 bits (CAN §2.5 p45, p50)
    "STATUS_OK": (0,),        # feedback byte 0 high nibble = ERR "电机故障" (CAN §2.5 p45, §2.8 p47): 0 = no fault
    "STATUS_ENABLED": TODO,   # the nibble carries no enable state (unlike the DM-J4310's 1): bench (see GIM_KNOWN)
    "STATUS_DISABLED": TODO,
    "STATUS_TIMEOUT": TODO,   # no command-loss timeout in manual v2.0
    "STATUS_NAMES": {0: "no fault"},   # nonzero nibble values: no list; read register 495 / the 0x02 status for the bits
    "REG": {                  # (address, format); the manual gives the addresses, widths marked "inferred" are not stated
        "esc_id": (7, "u8"),          # ID: receive ID (CAN p35); width inferred (IDs 0-252, GUI §4.1 p4)
        "mst_id": (14, "u8"),         # CAN_ID: feedback ID (CAN p35); width inferred
        "ctrl_mode": (33, "u8"),      # Operating Mode (demo p52): 0 current, 1 speed, 3 position, 6 MIT (CAN §1.3 p37)
        "set_zero": (52, "u8"),       # write 1 = set zero (demo p52)
        "calib": (403, "u8"),         # encoder calibration bits; 60 = both encoders connected + calibrated (GUI §4.2 p5-6)
        "fault": (495, "u8"),         # fault bits, decode_faults() (CAN §1.2 p36)
        "torque_on": (512, "u8"),     # torque switch 1 / 0 (demo p52)
        "goal_pos": (532, "i32"),     # demo p52 (position mode; 16384 counts/turn: RAD_TO_SIGNAL 2607.59, demo p51)
        "present_pos": (552, "i32"),  # demo p52
        "t_mos": (570, "u8"), "t_rotor": (571, "u8"),   # °C (CAN §1.2 p36); width inferred
        "p_max": (330, "i16"), "p_min": (332, "i16"), "v_max": (334, "i16"), "v_min": (336, "i16"),
        "t_max": (338, "i16"), "t_min": (340, "i16"), "kp_max": (342, "i16"), "kp_min": (344, "i16"),
        "kd_max": (346, "i16"), "kd_min": (348, "i16"), "kp_ctrl": (350, "i16"), "kd_ctrl": (352, "i16"),   # CAN §3 p48
        "fw_version": TODO,   # no register in manual v2.0: PING (1 byte 0x01) answers fw major.minor.patch (CAN §2.1 p42-43)
        "can_timeout": TODO,  # exists per seller (2026-12-07): `break_timeout`; register, default and units found in step 1a
    },
    "REG_SCALE": {"p_max": 0.01, "p_min": 0.01, "v_max": 0.01, "v_min": 0.01, "t_max": 0.002, "t_min": 0.002,
                  "kp_max": 0.01, "kp_min": 0.01, "kd_max": 0.01, "kd_min": 0.01, "kp_ctrl": 0.01, "kd_ctrl": 0.01},
    "CTRL_MODE_MIT": 6,       # CAN §1.3 p37, demo p52
    "TORQUE_LIMIT_REG": TODO,  # not in manual v2.0 (register-map spreadsheet); the MIT T range (338) only scales τ_ff
    "TORQUE_LIMIT_UNIT": TODO,
    "KT_NM_PER_A": TODO,      # torque constant at the output: measure (rig_1a stall)
    "CAN_TIMEOUT_UNIT_S": TODO,
    "DEFAULT_ID": TODO,       # factory (ID, CAN_ID) not in manual v2.0 (the demo uses 1-6, p51): read in the vendor tool
    "ABSOLUTE": False,        # dual-encoder drives remember the position over power-off only within (−π, π) (GUI §4.2 p5);
                              # through 8:1 that is ±22.5° at the output: keep re-zeroing / the AS5048A joint encoders
}

# MIT protocol short frames (manual v2.0 CAN §2.1-2.4 p42-45): the message type is the data length.
PING = bytes([0x01])                 # → 8 bytes: 485_ID, CAN_ID, MODEL (u16 LE), FW major, minor, patch, DRIVE_MODE
STATUS = bytes([0x02])               # → 8 bytes: OperatorMode, ExencoderBits, Torque, INPUT_VOLTAGE (u16 LE, 0.01 V), ErrorCode, T_MOS, T_Rotor
MODES = {0: "current", 1: "speed", 3: "position", 6: "MIT"}       # CAN §1.3 p37, demo p52

# Fault register 495 (CAN §1.2 p36: the private-protocol feedback carries it in arbitration-ID bits 16-23). Bit → flag.
FAULT_BITS = {0: "supply_voltage", 4: "foc_timeout", 5: "overload", 6: "motor_overtemp", 7: "temp_sensor"}
FAULT_TEXT = {"supply_voltage": "supply voltage abnormal (供电电压异常)", "foc_timeout": "FOC timeout (FOC 超时)",
              "overload": "overload (过载)", "motor_overtemp": "motor over-temperature (电机温度过热)",
              "temp_sensor": "temperature sensor fault (温度传感异常)"}


def decode_faults(code):
    """Fault byte (register 495, the 0x02 status ErrorCode, private feedback ID bits 16-23) → dict of named flags.
    Reserved bits 1-3 are reported as reserved_bitN and still count as a fault: an undocumented bit is not 'healthy'.
    'any' is what the safety supervisor latches on (sw/safety.py: motor error flag → STOP)."""
    code = int(code) & 0xFF
    out = {name: bool(code >> b & 1) for b, name in FAULT_BITS.items()}
    for b in range(8):
        if b not in FAULT_BITS and code >> b & 1:
            out[f"reserved_bit{b}"] = True
    out["any"] = code != 0
    return out


def fault_names(code):
    return [k for k, v in decode_faults(code).items() if v and k != "any"]


def decode_err_nibble(nib):
    """MIT feedback byte 0 high nibble. Manual v2.0 says only 'motor fault' (CAN §2.5 p45): 0 = healthy, anything else is
    a fault whose meaning is NOT documented (whether it is register 495 >> 4 or a code is a step-1a measurement); read
    register 495 or send STATUS for the named bits."""
    nib = int(nib) & 0xF
    return dict(fault=nib != 0, raw=nib)


def parse_ping(data):
    """8-byte PING answer (CAN §2.1 p42-43; demo p54-55)."""
    d = bytes(data)
    if len(d) != 8:
        return None
    return dict(id_485=d[0], can_id=d[1], model=d[2] | d[3] << 8, fw=(d[4], d[5], d[6]), drive_mode=d[7])


def parse_status(data):
    """8-byte answer to STATUS (CAN §2.2 p43; voltage in 0.01 V per demo p55)."""
    d = bytes(data)
    if len(d) != 8:
        return None
    v = d[3] | d[4] << 8
    return dict(mode=d[0], mode_name=MODES.get(d[0], f"mode {d[0]}"), ext_encoder_bits=d[1], torque_on=bool(d[2]),
                v_in=v / 100.0, error_code=d[5], faults=fault_names(d[5]), t_mos=d[6], t_rotor=d[7])


def read_frame(reg, n):
    """Register read request: address LE + length ≤ 8 (CAN §2.3 p44)."""
    assert 1 <= n <= 8
    return bytes([reg & 0xFF, reg >> 8 & 0xFF, n])


def write_frame(reg, value_bytes, pad=0xFF):
    """Register write request: address LE + length ≤ 4 + value padded to 4 bytes (CAN §2.4 p44-45)."""
    vb = bytes(value_bytes)
    assert 1 <= len(vb) <= 4
    return bytes([reg & 0xFF, reg >> 8 & 0xFF, len(vb)]) + vb + bytes([pad] * (4 - len(vb)))


def private_id(msg_type, data2, motor_id):
    """Private protocol 29-bit ID (CAN §1 p35): type bits 28-24, data area 2 bits 23-8, target motor ID bits 7-0."""
    return (msg_type & 0x1F) << 24 | (data2 & 0xFFFF) << 8 | (motor_id & 0xFF)


def parse_private_id(arb):
    """→ (type, data area 2, motor ID). For a 0x01 feedback frame data area 2 = fault byte (bits 23-16) | target ID
    (bits 15-8), and the motor ID byte is CAN_ID (CAN §1.2 p36): decode_faults(data2 >> 8)."""
    return arb >> 24 & 0x1F, arb >> 8 & 0xFFFF, arb & 0xFF


# Status per field (W50a). "manual v2.0 ..." = filled from the manual (citation); "bench" = still TODO, step 1a measures it
# (the text says what); "assumed" = a conservative choice in code.
GIM_KNOWN = {
    "bit rate": ("manual v2.0 CAN §2 p42", "MIT protocol: 1 Mbit/s, standard 11-bit frames (private protocol: extended frames, CAN §1 p35)"),
    "protocol": ("manual v2.0 CAN p35", "MIT is the default CAN protocol; the private protocol is selected by a register + reboot; DIP switch on CAN (GUI §2 p1)"),
    "CONTROL": ("manual v2.0 CAN §2 p42", "commands go to register ID (7)"),
    "FEEDBACK": ("manual v2.0 CAN §2 p42", "answers come on register CAN_ID (14); recommended ID(7) < CAN_ID(14) (CAN p35)"),
    "CODEC": ("manual v2.0 CAN §2.5/§2.8 p45-47, §3 p48-50", "Ben Katz MIT layout, identical to sw/drivers/mit.py; the manual's float_to_uint truncates, ours rounds (≤ 1 LSB)"),
    "RANGES": ("manual v2.0 CAN §3 p48", "register defaults P ±12.5 rad, V ±30 rad/s, T ±10 N·m, Kp 0-100, Kd 0-5; the demo (p52) uses V ±65, T ±18, Kp 500 'as an example': re-read 330-348 on day 1 (ranges_from_drive). NB the GIM6010-8's 11 N·m peak and 420 rpm (44 rad/s) exceed the default T and V ranges if they are output-side"),
    "ENABLE": ("manual v2.0 CAN §2.5 p45", "FF×7 FC = torque on, answers one feedback frame; the MIT command needs mode 6 + torque on (CAN §1.7 p38, GUI §4.4 p10)"),
    "DISABLE": ("manual v2.0 CAN §2.6 p45-46", "FF×7 FD = torque off, no answer (the old discovery probe relied on an answer: PING / STATUS now go first)"),
    "SET_ZERO": ("manual v2.0 CAN §2.7 p46, GUI §4.3 p8", "FF×7 FE, no answer; only with the torque off. Whether it persists over power-off: bench"),
    "PARAM_READ": ("manual v2.0 CAN §2.3 p44", "3 bytes: address LE, length ≤ 8; answer = the bytes, nothing on failure"),
    "PARAM_WRITE": ("manual v2.0 CAN §2.4 p44-45", "7 bytes: address LE, length ≤ 4, value padded with FF (demo p57: 00 may be needed, bench); answer 1 byte 01 / 00"),
    "PARAM_REPLY": ("manual v2.0 CAN §2.3 p44", "a read answer has no address or opcode: matched by length and order only"),
    "FB_ID_NIBBLE": ("manual v2.0 CAN §2.5 p45, p50", "byte 0 low nibble = CAN_ID's low bits (the manual's parser masks 0x0F); VERIFY with ID 7 ≠ CAN_ID 14"),
    "STATUS_OK": ("manual v2.0 CAN §2.5 p45", "ERR nibble = motor fault; 0 = healthy. Nonzero values have no list: decode_err_nibble() flags any as a fault"),
    "faults": ("manual v2.0 CAN §1.2 p36", "register 495 bits: 0 supply voltage, 4 FOC timeout, 5 overload, 6 motor over-temp, 7 temp sensor; 1-3 reserved"),
    "REG.esc_id": ("manual v2.0 CAN p35", "register 7 (width u8 inferred: IDs 0-252)"),
    "REG.mst_id": ("manual v2.0 CAN p35", "register 14 (width u8 inferred)"),
    "REG.ctrl_mode": ("manual v2.0 demo p52, CAN §1.3 p37", "register 33 'Operating Mode', 6 = MIT"),
    "REG.ranges": ("manual v2.0 CAN §3 p48", "330-352, 2 bytes, 0.01 units (torque 0.002 N·m); signed (min −1250); the min registers must be −max / 0"),
    "STATUS_ENABLED": ("bench", "the ERR nibble has no enable state: log the nibble enabled / disabled / faulted, and whether MIT frames are answered with the torque off; else bring-up checks register 512 or the 0x02 status byte 2"),
    "STATUS_DISABLED": ("bench", "as STATUS_ENABLED"),
    "STATUS_TIMEOUT": ("bench", "no command-loss timeout documented"),
    "REFRESH": ("bench", "no side-effect-free request for one MIT feedback frame in MIT mode; STATUS (0x02) collides with feedback (both 8 bytes on CAN_ID)"),
    "CLEAR_ERROR": ("bench", "no clear-fault frame in the MIT protocol: try torque off/on, else a power cycle"),
    "REG.fw_version": ("bench", "no register given; PING returns fw major.minor.patch (CAN §2.1 p42-43): find the register in the vendor tool's table"),
    "REG.can_timeout": ("bench", "NOT DOCUMENTED (manual v2.0 has no command-loss watchdog): rig_1a 'timeout' stops sending and watches; sw/safety.py does not rely on it (host watchdog + contactor)"),
    "CAN_TIMEOUT_UNIT_S": ("bench", "as REG.can_timeout"),
    "PARAM_SAVE": ("bench", "no CAN save-to-flash command; the GUI's whole-table download is RS-485 only (GUI §5.4 p16). Test: write over CAN, power-cycle, read back"),
    "TORQUE_LIMIT_REG": ("bench", "no current / torque limit register in manual v2.0 (it is in the register-map spreadsheet); the MIT T range (338) scales τ_ff only, kp·e + kd·ė are not bounded by it (iqref formula, GUI §4.4 p11)"),
    "TORQUE_LIMIT_UNIT": ("bench", "as TORQUE_LIMIT_REG"),
    "KT_NM_PER_A": ("bench", "rig_1a stall against the luggage scale"),
    "DEFAULT_ID": ("bench", "factory ID / CAN_ID not given: read in the vendor tool before wiring"),
    "ABSOLUTE": ("assumed False", "manual v2.0 GUI §4.2 p5: dual-encoder drives remember position over power-off within (−π, π); register 403 = 60 shows both encoders calibrated. Not enough for a joint zero through 8:1"),
}
GIM_DRIVERS = {   # the three driver types this arm would mix (Fable M4)
    "SDC104 (GDS68)": dict(motor="GIM6010-8 (pitch, yaw, elbow; Step 1)", bus="CAN only, to 48 V / 15 A (reseller)",
                           mit="manual v2.0: MIT is the default CAN protocol of the GIM series", status="Step 1a confirms it on the bench"),
    "SDC303 (GDM810 / GDK810)": dict(motor="GIM8108-36 (inline roll)", bus="CAN, 24 V version (store listing)",
                                     mit="manual v2.0 covers the 'GIM series' without naming drivers",
                                     status="seller question 5; discovery again on arrival (Step 2)"),
    "GIM8108-8 driver (SDC104 / GDZ468 = SDC215 / GDS68?)": dict(motor="GIM8108-8 (hold A)", bus="GDZ468: CAN + RS-485, 12-40 V, 10 A (reseller)",
                                                                 mit="manual v2.0 covers the 'GIM series'", status="seller questions 1 + 5; hold A"),
}

# What each field means for the report / TODO printout
GIM_TODO_HELP = {
    "CONTROL": "arbitration ID of the control frame", "FEEDBACK": "arbitration ID of the drive's replies",
    "CODEC": "'mit' if the control/feedback frames are the MIT 8-byte layout", "RANGES": "MIT float ranges (p, v, τ, kp, kd)",
    "ENABLE": "enable frame", "DISABLE": "disable frame", "CLEAR_ERROR": "clear-fault frame", "REFRESH": "status-request frame",
    "PARAM_READ": "parameter read frame", "PARAM_WRITE": "parameter write frame", "PARAM_SAVE": "save-to-flash frame",
    "PARAM_REPLY": "parameter reply pattern", "STATUS_OK": "healthy status codes", "STATUS_ENABLED": "status code when enabled",
    "REG.fw_version": "firmware-version register", "REG.esc_id": "node-ID register", "REG.mst_id": "feedback-ID register",
    "REG.can_timeout": "CAN-timeout register", "TORQUE_LIMIT_REG": "current/torque-limit register",
    "TORQUE_LIMIT_UNIT": "unit of that register (Nm or A)", "CAN_TIMEOUT_UNIT_S": "seconds per CAN-timeout count",
}


class JointDriver:
    """One actuator behind a bus. Units at the joint output after the belt ratio is applied by the caller: rad, rad/s, N·m."""

    def __init__(self, bus, can_id: int, ratio: float = 1.0):
        self.bus, self.id, self.ratio = bus, can_id, ratio
        self.state = dict(p=0.0, v=0.0, t=0.0, temp=None, err=0)

    def enable(self):
        raise NotImplementedError("GIM6010 protocol: fill the GIM6010 table in sw/drivers/gim.py from the SteadyWin manual")

    def disable(self):
        raise NotImplementedError

    def command(self, p, v, kp, kd, t_ff):
        raise NotImplementedError

    def poll(self):
        raise NotImplementedError


def gim_driver(bus, name, can_id, fb_id, ratio, table=None, **kw):
    """A GIM6010 joint: the table-driven driver with the GIM table (raises ProtocolTodo on use while fields are TODO)."""
    from .protocol import TableDriver
    return TableDriver(bus, name, can_id, fb_id, ratio, table or GIM6010, **kw)


class DMJ4310(JointDriver):
    """Damiao DM-J4310 in MIT mode (sw/drivers/mit.py), minimal: command id = can_id, feedback read on `fb_id`
    (the master ID; default can_id for the simple test bus). sw/bringup.py uses the full TableDriver with mit.DM_J4310."""

    def __init__(self, bus, can_id: int, ratio: float = 1.0, ranges=None, fb_id=None):
        from .mit import Ranges
        super().__init__(bus, can_id, ratio)
        self.r = ranges or Ranges()
        self.fb = can_id if fb_id is None else fb_id

    def enable(self):
        from .mit import ENABLE
        self.bus.send(self.id, ENABLE)

    def disable(self):
        from .mit import DISABLE
        self.bus.send(self.id, DISABLE)

    def command(self, p, v, kp, kd, t_ff):
        from .mit import pack_cmd
        g = self.ratio
        self.bus.send(self.id, pack_cmd(p * g, v * g, kp / g ** 2, kd / g ** 2, t_ff / g, self.r))

    def poll(self):
        from .mit import unpack_feedback
        msg = self.bus.recv_for(self.fb)
        if msg is not None:
            fb = unpack_feedback(msg, self.r)
            g = self.ratio
            # Damiao status nibble: 0 disabled and 1 enabled are healthy, 8–14 are faults (mit.DM_J4310 STATUS_NAMES). The
            # supervisor treats any err != 0 as a fault, so only the fault code is passed as err.
            self.state = dict(p=fb["p"] / g, v=fb["v"] / g, t=fb["t"] * g, temp=max(fb["t_mos"], fb["t_rotor"]),
                              err=0 if fb["err"] in (0, 1) else fb["err"], status=fb["err"])
        return self.state


if __name__ == "__main__":
    from .protocol import missing
    m = missing(GIM6010)
    print(f"GIM6010 table: {len(m)} field(s) still TODO" if m else "GIM6010 table complete ✅")
    for k in m:
        st, why = GIM_KNOWN.get(k, ("unknown", ""))
        print(f"  TODO {k:22s} {GIM_TODO_HELP.get(k, '')}  [{st}] {why}")
    raise SystemExit(1 if m else 0)
