# SteadyWin GIM CAN protocol: what is known, what is not (2026-11-27; manual v2.0 read 2026-12-04, W50a)

Fable review M4: the safety concept (sw/safety.py total-torque bound kp·e + kd·ė + τ_ff, torque feedback for the
collision observer, a drive-side CAN timeout, a torque limit saved to flash) assumes an MIT / impedance mode on **three
different SteadyWin drivers** in one arm. If one of them only offers position or velocity modes, the supervisor's
torque bound does not apply to that joint. This note collects what is public. The maker's own manual host is blocked
from this environment and was not worked around. The machine-readable form is `GIM_KNOWN` / `GIM_DRIVERS` in
[sw/drivers/gim.py](../../sw/drivers/gim.py); `python -m sw.drivers.gim` prints every TODO field with its status.

## GIM CAN from manual v2.0 (W50a, 2026-12-04)

The SteadyWin bundle "GIM GUI software manual / 485 protocol V2.0 / CAN protocol V2.0 / MIT protocol test demo" (Chinese,
64 printed pages; "manual v2.0" below) was read in full. It covers the **GIM series** without naming driver boards, so
it is the best source for the SDC104 but does not settle the SDC303 or the GIM8108-8's driver. Citations: part, section,
printed page. Everything below is now in the `GIM6010` table, `GIM_KNOWN` and the helpers of sw/drivers/gim.py and is
tested in sw/test_gim.py against a drive simulated from the manual (not against hardware).

**Known from the manual (filled in the table):**

| Item | Manual v2.0 | Where |
|---|---|---|
| Protocol, bit rate | MIT is the **default** CAN protocol (a private 29-bit protocol is selectable by a register + reboot); MIT: **1 Mbit/s, standard 11-bit frames**. A DIP switch selects CAN or RS-485 | CAN p35, §2 p42; GUI §2 p1 |
| IDs | receive on register **ID (7)**, answer on register **CAN_ID (14)**; maker recommends ID ≠ CAN_ID and ID < CAN_ID | CAN p35, §2 p42 |
| Message types | by **data length**: 1 B 0x01 PING (→ 485 ID, CAN ID, model, fw x.y.z, drive mode), 1 B 0x02 status (→ mode, ext-encoder bits, torque switch, V_in in 0.01 V, ErrorCode, T_MOS, T_rotor), 3 B register read (addr LE, len ≤ 8 → the bytes; nothing on failure), 7 B register write (addr LE, len ≤ 4, value padded FF → 1 B 01 ok / 00 fail), 8 B special or MIT | CAN §2.1-2.4 p42-45 |
| Special frames | FF×7 **FC** torque on (answers a feedback frame); **FD** torque off (no answer); **FE** zero (no answer; GUI: only with the torque off) | CAN §2.5-2.7 p45-46; GUI §4.3 p8 |
| MIT command / feedback | the Ben Katz layout of sw/drivers/mit.py bit for bit (p 16, v / kp / kd / τ 12 bits; feedback byte 0 = CAN_ID low nibble \| ERR << 4, p 16, v 12, τ 12, T_MOS, T_rotor). Acts only in **mode 6 (MIT) with the torque on** | CAN §2.5, §2.8 p45-47, §1.7 p38; GUI §4.4 p10 |
| MIT ranges | registers 330-348 (max / min pairs, 2 B signed, 0.01 units, torque 0.002 N·m): defaults **P ±12.5 rad, V ±30 rad/s, T ±10 N·m, Kp 0-100, Kd 0-5**; 350 / 352 Kp 72 / Kd 1.5 (GUI defaults) | CAN §3 p48 |
| Control mode | register 33 "Operating Mode": 0 current, 1 speed, 3 position, **6 MIT** | demo p52; CAN §1.3 p37 |
| Other registers | 52 set zero (write 1), 403 calibration bits (60 = both encoders calibrated), 495 fault, 512 torque switch, 532 goal / 552 present position (16384 counts/turn), 570 / 571 T_MOS / T_rotor | demo p52; GUI §4.2 p5-6; CAN §1.2 p36 |
| Fault bits (reg. 495) | bit 0 supply voltage abnormal, 4 FOC timeout, 5 overload, 6 motor over-temperature, 7 temperature-sensor fault; 1-3 reserved. The MIT feedback carries only a 4-bit "motor fault" nibble (no code list) | CAN §1.2 p36, §2.5 p45 |
| Position memory | dual-encoder drives remember the position over power-off only within (−π, π) (±22.5° at the output through 8:1): ABSOLUTE stays False | GUI §4.2 p5 |

`decode_faults()` names the 495 bits for the safety supervisor (reserved bits count as a fault); the driver passes any
nonzero ERR nibble on as `err`, which sw/safety.py latches as a motor fault. The lead's summary checked: MIT default /
1 Mbps / standard frames ✓; ID (7) / CAN_ID (14) ✓; fault bits ✓ (but only via register 495, the 0x02 status or the
private protocol: the MIT nibble is undocumented); zero with the torque off ✓ (GUI button; persistence not stated);
watchdog not documented ✓. **One correction:** the manual does not say "writing registers to flash is RS-485 only". It
says the GUI's *download of the whole parameter table* works only over RS-485 (GUI §5.4 p16); it says nothing about
whether a single register write over CAN is kept over a power cycle, and documents no save command at all.

**Code changes that follow from it:** the TableDriver now takes 1-8 byte templates, two-byte register numbers, register
widths u8-i32 with a scale, length-matched read answers and a write → ack → read-back path (the DM-J4310 path is
unchanged); it refuses asymmetric MIT ranges. `sw/gim_discover.py` probed with FF×7 FD, which the manual says the GIM
**does not answer**: it now sends PING, STATUS and register reads first (no writes), and runs the `--enable` trace only
if register 33 reads 6, since "torque on" in position mode would drive to a stored goal.

**Still open: step 1a bench discovery must measure (the 9 TODO fields, `python -m sw.drivers.gim`):**

1. **CAN command timeout** (`can_timeout`, `CAN_TIMEOUT_UNIT_S`, `STATUS_TIMEOUT`): **not documented**; "FOC timeout" is
   a fault bit, not a command watchdog. rig_1a `timeout` stops sending and watches. sw/safety.py does not rely on it:
   its watchdog / stale-feedback latch drops the heartbeat and the A5 hardware watchdog opens the contactor, and a dead
   process does the same. If the GIM has no timeout, M1_BENCH_ARM's 1a exit criterion ("drive's CAN timeout disables
   it") cannot pass as written: the lead decides whether the contactor path is enough (my view: it is the primary path
   already; the drive timeout was the second layer).
2. **Torque / current limit register and its persistence** (`TORQUE_LIMIT_REG`, `TORQUE_LIMIT_UNIT`, `PARAM_SAVE`): not in
   the manual (the register map is a separate spreadsheet). The MIT T range (338) only scales τ_ff; kp·e + kd·ė are not
   bounded by it (iqref formula, GUI §4.4 p11), so it is not a torque limit. Read the vendor tool's register table; then
   write over CAN, power-cycle, read back.
3. **Enable state in the feedback** (`STATUS_ENABLED` / `STATUS_DISABLED`): log the ERR nibble enabled / disabled /
   faulted, and whether MIT frames are answered with the torque off; otherwise bring-up reads register 512.
4. **REFRESH** (one feedback frame with no side effect) and **CLEAR_ERROR**: none in the MIT protocol; STATUS (0x02)
   answers 8 bytes on CAN_ID and cannot be told from feedback, so it must not be used as REFRESH.
5. **fw_version register** (PING gives the version), the **factory IDs**, the write **pad byte** (manual FF, the demo's
   comment says 00 may be needed), the ERR nibble's codes, the register widths of 7 / 14 / 570 / 571 (u8 inferred), and
   whether the MIT ranges are output-side: the GIM6010-8's 11 N·m peak and 420 rpm (44 rad/s) exceed the default
   T ±10 / V ±30 if they are.
6. **Same protocol on the SDC303 / GIM8108-8 driver?** Still seller question 5; the manual says "GIM series" only.

## Sources found (search snippets only; the documents themselves could not be opened from here)

| Source | What it says | Weight |
|---|---|---|
| SteadyWin GIM6010-8 manual rev 1.2 (public copy on a personal GitHub Pages site, sdalal1.github.io) | Has a "CAN protocol" section; release note 1.2, 2024-05-24: "Fixed bug in CAN MIT protocol" | An MIT mode exists on the GIM6010-8's driver, firmware-dependent |
| SteadyWin GIM GUI manual v2.0 (Chinese; in NVIDIA GEAR lab's GEAR_Neck firmware folder, research.nvidia.com) | Control modes: position, speed, current, MIT ("目前支持位置、速度、电流、MIT四种控制模式"); an "MIT protocol test demo"; the tool scans IDs 1–252, IDs must be unique | MIT is a selectable mode, not necessarily the default |
| manuals.plus, GIM8108-6 manual | Two driver options (an MIT driver and an "SHS" driver, different nominal voltages); default CAN is the "SmartCAN protocol, speed 1M" | Protocol depends on the driver variant; 1 Mbit/s |
| Arduino forum, "Interfacing my GIM 8115-9 actuator…" | MIT-style frames did not move the motor; the owner suspected SteadyWin's own protocol, enabled motor mode only by changing firmware settings over a serial terminal; quotes an enter frame 0x91 00…00 from another document | Expect to configure the mode in the vendor tool first |
| Community Google Doc on the "SteadyWin V3" (MIT Cheetah / HobbyKing lineage) + Ben Katz's repos | Enter FF×7 FC, exit FF×7 FD, zero FF×7 FE; 8-byte MIT command / 6-byte reply | The candidate frames `sw/gim_discover.py` probes |
| openelab reseller page, SteadyWin driver board | GDS6 = SDC102, **GDS68 = SDC104** (CAN only, ≤ 48 V, 15 A), **GDZ468 = SDC215** (CAN + RS-485, 12–40 V, 10 A); encoders MT6816 / MA732 | Driver naming; motor-side single-turn encoders (output zero not absolute through 8:1) |
| cp-legged-robots docs, GIM8108 page | Points to SteadyWin's GIM8108 Google Doc and Ben Katz's motor-drive documentation | Same family |

Nothing public was found for the **SDC303** (GDM810 / GDK810, the inline GIM8108-36 roll), for a **CAN-command
timeout** parameter, for a **current / torque limit saved to flash**, or for **status / error codes** on any of them.

## Field by field (2026-11-27, before the manual: superseded by the section above)

| Table field | Status | What we have |
|---|---|---|
| Bit rate | candidate | 1 Mbit/s ("SmartCAN, speed 1M") |
| CODEC (MIT layout) | candidate | MIT mode in the GIM6010-8 manual and the GUI; may need selecting in the tool |
| ENABLE / DISABLE / SET_ZERO | candidate | FF×7 FC / FD / FE (Ben Katz family); 0x91… quoted for a GIM8115-9 |
| CONTROL / FEEDBACK IDs | candidate / unknown | command on the node ID; reply ID unknown (Katz firmware answers on 0) |
| RANGES (P, V, T, kp, kd) | unknown | firmware settings; the probe decodes under P 12.5 / 95.5, V 30 / 45 / 65, T 10 / 18 / 54 |
| Node ID / feedback ID registers | unknown | IDs 1–252 via the vendor tool |
| CAN timeout | **unknown** | no source; the safety step of sw/bringup.py proves or disproves it on the bench |
| Torque / current limit in flash | **unknown** | no source; the limits + safety steps prove it (write, read back, power cycle) |
| Status / error codes | unknown | — |
| ABSOLUTE (zero survives power-off) | assumed False | motor-side MT6816 / MA732 encoders: re-zero or use the AS5048A joint encoders |
| Same protocol on SDC104, SDC303, the GIM8108-8's driver? | **unknown** | seller question 5 (M1_BENCH_ARM.md) |

## What changes because of this

- **M1 kit Step 1 buys one GIM6010-8 only** (with the DM-J4310, servos, CAN adapters and the safety parts). No further
  GIM is bought until Step 1's exit criteria are met (docs/M1_READINESS.md).
- **Bring-up step 1 is protocol discovery** on that one motor: `python -m sw.gim_discover --bus socketcan:can0 --id <n>`
  (listen; the no-torque exit-motor-mode probe; with `--enable`, a zero-gain motor-mode trace while the output is turned
  by hand). The motor is alone on the bus, unloaded in its fixture, the supply limited to 1 A: on an unknown protocol any
  8-byte frame could mean something else. Rehearsal: `python -m sw.gim_discover --bus virtual --enable` (sw/test_s2.py).
- If the SDC104 has no usable impedance mode, the GIM joints need a different safety argument (drive-side current limit
  + position mode + a software torque estimate) before the arm is built: a design stop, recorded in the bring-up report.
- The GIM8108-36 (SDC303) is a different driver: the discovery runs again on it when it arrives (Step 2), before it is
  mounted in the shoulder.
