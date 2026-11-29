"""Gripper models for MuJoCo (reusable: rnd/tasks_sim can mount them on its arm).

Hand frame = the CAD hand frame of rnd/parts/hand.py: origin on the wrist-pitch axis, fingers along −z, the jaws close
along x (the fixed jaw on +x for the pivoting grippers). Lengths below are mm (converted to m in the MJCF).

    g = GRIPPERS["current"]
    body_xml, act_xml, eq_xml, asset_xml = g.mjcf("r_", mu=0.7)      # children of your hand body, plus sections
    ctrl = g.cmd_open(width_m) / g.cmd_close()                      # for the actuator named f"{prefix}grip"

Models (see docs/rnd/hand_study.md §4 for what each one stands for and its limits):
- current: rnd/parts/hand.py as drawn (jaw on the STS3215 horn, shaft 44.6 mm above the fingertip, fin-ray fingers,
  D21 hook foot, wrist camera); jaw range −93.9…+45.4° from the CAD collision sweep (rnd.hand_study.cad_geometry).
- pivot_fixed (alt c): the same servo, shaft and fixed finger, but the moving finger is cranked so its face lands on the
  fixed face at 44° (inside today's range), both fingertips get 1.5–2 mm nails reaching 2 mm below everything else,
  the D21 hook comes off the finger (a clip-on). Flat objects are pinched with the wrist pitched 25° so the jaw's
  70.8 mm arc dips ≤ 2.3 mm under the meeting point. A concept: its sweep has not been checked in CAD.
- parallel_rack (alt a): two thin tapered fingers (70 mm, 2.5 mm tips, silicone/EPDM pads) on two racks and one Ø18
  module-1 pinion on the STS3215 (Robonine-style), 0–100 mm in one turn, grip capped at 30 N (0.54 N·m).
- parallel_fixed1 (alt a′): one fixed finger, one finger on a rack (Fable's suggestion), same stroke and cap.
- parallel_finray (alt b): UMI-style, the same slide and force cap, 70 mm TPU fin-ray fingers modelled as three
  segments on sprung hinges with a coupled tip curl.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

MM = 1e-3


def _f(*v):
    return " ".join(f"{x:.6g}" for x in v)


def _box(name, lo, hi, cls, extra=""):
    c = [(a + b) / 2 * MM for a, b in zip(lo, hi)]
    h = [abs(b - a) / 2 * MM for a, b in zip(lo, hi)]
    return f'<geom name="{name}" type="box" pos="{_f(*c)}" size="{_f(*h)}" class="{cls}" {extra}/>'


def _prism(name, xz, y0, y1):
    """Mesh asset: a prism from an x-z polygon (mm) between y0 and y1."""
    v = []
    for y in (y0, y1):
        for x, z in xz:
            v += [x * MM, y * MM, z * MM]
    return f'<mesh name="{name}" vertex="{_f(*v)}"/>'


@dataclass
class Gripper:
    key: str
    label: str
    kind: str                         # "pivot" | "parallel"
    mass_kg: float                    # whole gripper below the wrist roll (ESTIMATE where not from CAD)
    cost_usd: float                   # added cost vs the current gripper (ESTIMATE)
    lowest_mm: float                  # lowest point (z, hand frame) with the jaws closed
    fixed_face_x: float = 21.0        # pivot: fixed contact face x (mm)
    jaw_range: tuple = (-93.9, 45.4)  # pivot: deg
    tau_cap: float = 1.0              # pivot: N·m at the jaw (≈ STS3215 rated; thermal limit ≈ 0.57 continuous)
    f_cap: float = 30.0               # parallel: N per jaw
    stroke_mm: float = 100.0          # parallel: max opening
    flat_tilt: float = 0.0            # pivot: wrist pitch (deg) for flat objects, so the jaw arc is ≈ tangent to the table
    v_groove: bool = False            # parallel (a), (a′): handles (power grasps) sit in the V-groove
    fixed_clear_mm: float = 10.0      # (a′): the fixed finger stands this far off the object on the way down (> the
                                      # ± 8 mm pose noise), then the moving finger sweeps the object onto it
    clear_x: float = 21.0             # pivot: innermost x of anything under the fixed face a top-down approach must miss
                                      # (current: the D21 hook foot reaches 9 mm past the face, to x = 12)
    notes: str = ""
    _gap: list = field(default_factory=list, repr=False)   # pivot: [(deg, tip gap mm)] filled by trials

    # ---------------------------------------------------------------- MJCF
    def mjcf(self, p: str = "", mu: float = 0.7):
        return getattr(self, f"_mjcf_{self.key}")(p, mu)

    def defaults(self, mu):
        soft = "0.01 1" if self.key == "parallel_finray" else "0.004 1"
        return (f'<default class="pad"><geom condim="4" friction="{mu} 0.01 0.0005" solref="{soft}" solimp="0.9 0.97 0.001" '
                f'rgba=".9 .5 .15 1" mass="0" density="0"/></default>'
                f'<default class="hard"><geom condim="3" friction="0.3 0.005 0.0001" solref="0.004 1" rgba=".75 .75 .78 1" mass="0" density="0"/></default>'
                f'<default class="nail"><geom condim="4" friction="{max(0.35, mu * 0.6)} 0.01 0.0005" solref="0.003 1" rgba=".3 .3 .35 1" mass="0" density="0"/></default>')

    def _common_body(self, p):
        """Palm + wrist-roll skirt + gripper base (current CAD envelope; shared by the pivoting variants)."""
        return "".join([
            _box(f"{p}palm", (-25, -23, -98), (35, 23, -40), "hard"),
            _box(f"{p}grip_base", (-47, -23, -110.4), (57, 23, -98.1), "hard"),
            _box(f"{p}servo_sleeve", (-36.2, -20, -137.8), (13.2, 20, -109.0), "hard"),
            _box(f"{p}jaw_stem", (26, -13, -131), (36, 13, -110.4), "hard"),
            _box(f"{p}wrist_cam", (40.2, -15, -132.4), (64.2, 15, -110.4), "hard"),
        ])

    def _mjcf_current(self, p, mu):
        assets = _prism(f"{p}m_finray_fixed", [(21, -131), (39, -131), (21, -168)], -14, 14) + \
                 _prism(f"{p}m_finray_moving", [(4.5, -25), (-13.5, -25), (4.5, -44.6)], -6, 22)
        body = self._common_body(p) + "".join([
            f'<geom name="{p}finray_fixed" type="mesh" mesh="{p}m_finray_fixed" class="pad"/>',
            _box(f"{p}hook_foot", (12, -20.5, -176), (47.5, 20.5, -168), "hard"),
            _box(f"{p}hook_rail_l", (39.5, -20.5, -176), (47.5, -16.5, -125), "hard"),
            _box(f"{p}hook_rail_r", (39.5, 16.5, -176), (47.5, 20.5, -125), "hard"),
            f'<body name="{p}jaw" pos="{_f(-24 * MM, 0, -123.4 * MM)}" gravcomp="1">'
            f'<joint name="{p}jaw" type="hinge" axis="0 -1 0" range="{self.jaw_range[0]} {self.jaw_range[1]}" damping="0.02" armature="0.002"/>'
            f'<inertial pos="0 0.008 -0.03" mass="0.03" diaginertia="1e-5 1e-5 1e-5"/>'
            f'<geom name="{p}finray_moving" type="mesh" mesh="{p}m_finray_moving" class="pad"/>',
            _box(f"{p}jaw_plate", (-12, -10, -29), (0, 30, -22), "hard"),
            _box(f"{p}jaw_lever", (-6, 24, -32.6), (6, 30, 11), "hard"),
            "</body>"])
        return body, self._pivot_act(p), "", assets

    def _mjcf_pivot_fixed(self, p, mu):
        th = math.radians(44.0)                      # closed angle: the moving face lands on x = 21
        sx, sz = -24.0, -123.4

        def to_jaw(x, z):                            # closed-pose (q = 44°) hand-frame point → jaw frame (q = 0 = CAD 0°)
            dx, dz = x - sx, z - sz                  # p = shaft + R(q)·p_j, R = rotation about −y; p_j = R(−44°)·(p − shaft)
            return dx * math.cos(th) + dz * math.sin(th), -dx * math.sin(th) + dz * math.cos(th)
        face = [(21, -140), (21, -178), (19, -178), (13, -170), (13, -140)]         # pad + nail, closed pose
        face_j = [to_jaw(x, z) for x, z in face]
        # the arm from the finger back to the horn: a web under the servo sleeve (closed pose z −146…−140, y ±12), then a
        # bridge out to the lever at y 24…30, so a long object (a wand, a handle) can pass under it along y
        web = [(19, -140), (-30, -140), (-30, -146), (19, -146)]
        bridge = [(-30, -140), (-24, -140), (-24, -146), (-30, -146)]
        assets = _prism(f"{p}m_finray_fixed", [(21, -131), (39, -131), (21, -168)], -14, 14) + \
                 _prism(f"{p}m_face", face_j, -12, 12) + \
                 _prism(f"{p}m_web", [to_jaw(*q) for q in web], -12, 12) + \
                 _prism(f"{p}m_bridge", [to_jaw(*q) for q in bridge], 12, 30)
        body = self._common_body(p) + "".join([
            f'<geom name="{p}finray_fixed" type="mesh" mesh="{p}m_finray_fixed" class="pad"/>',
            _box(f"{p}nail_fixed", (21, -12, -178), (22.5, 12, -150), "nail"),
            _box(f"{p}nail_fixed_back", (22.5, -12, -170), (30, 12, -150), "hard"),
            # no D21 hook here: anything outboard of the fixed finger and low touches the table at the pinch tilt; the
            # basket hook becomes a clip-on (see the study), not modelled
            f'<body name="{p}jaw" pos="{_f(sx * MM, 0, sz * MM)}" gravcomp="1">'
            f'<joint name="{p}jaw" type="hinge" axis="0 -1 0" range="{self.jaw_range[0]} {self.jaw_range[1]}" damping="0.02" armature="0.002"/>'
            f'<inertial pos="0.02 0.01 -0.04" mass="0.04" diaginertia="2e-5 2e-5 2e-5"/>'
            f'<geom name="{p}face" type="mesh" mesh="{p}m_face" class="pad"/>',
            f'<geom name="{p}web" type="mesh" mesh="{p}m_web" class="hard"/>',
            f'<geom name="{p}bridge" type="mesh" mesh="{p}m_bridge" class="hard"/>',
            _box(f"{p}jaw_lever", (-6, 24, -32.6), (6, 30, 11), "hard"),
            "</body>"])
        return body, self._pivot_act(p), "", assets

    def _pivot_act(self, p):
        return (f'<position name="{p}grip" joint="{p}jaw" kp="20" kv="0.3" forcerange="{-self.tau_cap} {self.tau_cap}" '
                f'ctrlrange="{math.radians(self.jaw_range[0]):.4f} {math.radians(self.jaw_range[1]) + 0.3:.4f}"/>')

    def _parallel_housing(self, p):
        return "".join([
            _box(f"{p}palm", (-25, -23, -98), (35, 23, -40), "hard"),
            _box(f"{p}housing", (-66, -20, -112), (66, 20, -96), "hard"),
            _box(f"{p}servo", (-14, -21, -96), (14, 21, -70), "hard"),
            _box(f"{p}wrist_cam", (40, -15, -96), (64, 15, -74), "hard"),
        ])

    def _finger_xz(self, side):
        s = 1 if side == "a" else -1                    # a on +x, faces −x
        return [(0, -112), (s * 9, -112), (s * 2.5, -182), (0, -182)]

    V = dict(top=-122.0, mid=-136.0, bot=-150.0, depth=4.0)     # V-groove in the inner face (mm), parallel fingers (a), (a′)

    def _finger_pieces(self, side):
        """Convex x-z pieces of a parallel finger: 12 mm at the root, 10 mm 15 mm above the tip, a 2 mm tip (Fable #1),
        with a 4 mm deep V-groove between z −122 and −150 (MuJoCo collides convex hulls, so the V is two flanks)."""
        s = 1 if side == "a" else -1
        xo = lambda z: 12 - 2 * (-112 - z) / 55 if z >= -167 else 10 - 8 * (-167 - z) / 15      # outer face
        v = self.V
        return [[(0, -112), (s * 12, -112), (s * xo(v["top"]), v["top"]), (0, v["top"])],
                [(0, v["top"]), (s * xo(v["top"]), v["top"]), (s * xo(v["mid"]), v["mid"]), (s * v["depth"], v["mid"])],
                [(s * v["depth"], v["mid"]), (s * xo(v["mid"]), v["mid"]), (s * xo(v["bot"]), v["bot"]), (0, v["bot"])],
                [(0, v["bot"]), (s * xo(v["bot"]), v["bot"]), (s * 10, -167), (s * 2, -182), (0, -182)]]

    def _finger_geoms(self, p, side, in_body=True, pos="0 0 0"):
        assets, geoms = "", ""
        for k, pc in enumerate(self._finger_pieces(side)):
            assets += _prism(f"{p}m_f{side}{k}", pc, -11, 11)
            geoms += f'<geom name="{p}finger_{side}{"" if k == 0 else k}" type="mesh" mesh="{p}m_f{side}{k}" pos="{pos}" class="pad"/>'
        return assets, geoms

    def _mjcf_parallel_rack(self, p, mu):
        assets, body = "", self._parallel_housing(p)
        for side, s in (("a", 1), ("b", -1)):
            a_, g_ = self._finger_geoms(p, side)
            assets += a_
            body += (f'<body name="{p}finger_{side}" pos="{_f(s * 0.0005, 0, 0)}" gravcomp="1">'
                     f'<joint name="{p}slide_{side}" type="slide" axis="{s} 0 0" range="0 {self.stroke_mm / 2 * MM}" damping="3" armature="0.05"/>'
                     f'<inertial pos="{_f(s * 0.003, 0, -0.15)}" mass="0.025" diaginertia="1e-5 1e-5 1e-5"/>{g_}</body>')
        eq = f'<joint joint1="{p}slide_b" joint2="{p}slide_a" polycoef="0 1 0 0 0" solref="0.004 1"/>'
        act = (f'<position name="{p}grip" joint="{p}slide_a" kp="{self.f_cap / 0.002:.0f}" kv="40" '
               f'forcerange="{-self.f_cap} {self.f_cap}" ctrlrange="-0.004 {self.stroke_mm / 2 * MM}"/>')
        return body, act, eq, assets

    def _mjcf_parallel_finray(self, p, mu):
        assets, body, eq = "", self._parallel_housing(p), ""
        segs = [(-112, -132, 20, 15), (-132, -157, 15, 9), (-157, -182, 9, 3.5)]      # z0, z1, thickness at z0, at z1
        for side, s in (("a", 1), ("b", -1)):
            for k, (z0, z1, t0, t1) in enumerate(segs):
                assets += _prism(f"{p}m_f{side}{k}", [(0, z0), (s * t0, z0), (s * t1, z1), (0, z1)], -12, 12)
            body += (f'<body name="{p}finger_{side}" pos="{_f(s * 0.0005, 0, 0)}" gravcomp="1">'
                     f'<joint name="{p}slide_{side}" type="slide" axis="{s} 0 0" range="0 {self.stroke_mm / 2 * MM}" damping="3" armature="0.05"/>'
                     f'<inertial pos="{_f(s * 0.005, 0, -0.12)}" mass="0.015" diaginertia="1e-5 1e-5 1e-5"/>'
                     f'<geom type="mesh" mesh="{p}m_f{side}0" class="pad"/>'
                     f'<body name="{p}f{side}1" pos="0 0 {-0.132}" gravcomp="1">'
                     f'<joint name="{p}h{side}1" type="hinge" axis="0 {s} 0" range="-25 25" stiffness="3.0" damping="0.01" armature="1e-5"/>'
                     f'<inertial pos="{_f(s * 0.004, 0, -0.012)}" mass="0.008" diaginertia="2e-6 2e-6 2e-6"/>'
                     f'<geom type="mesh" mesh="{p}m_f{side}1" pos="0 0 0.132" class="pad"/>'
                     f'<body name="{p}f{side}2" pos="0 0 {-0.025}" gravcomp="1">'
                     f'<joint name="{p}h{side}2" type="hinge" axis="0 {s} 0" range="-25 25" stiffness="1.5" damping="0.008" armature="1e-5"/>'
                     f'<inertial pos="{_f(s * 0.002, 0, -0.012)}" mass="0.005" diaginertia="1e-6 1e-6 1e-6"/>'
                     f'<geom type="mesh" mesh="{p}m_f{side}2" pos="0 0 0.157" class="pad"/></body></body></body>')
            # fin-ray kinematics: the middle segment pushed back curls the tip toward the object (coupled, soft)
            eq += f'<joint joint1="{p}h{side}2" joint2="{p}h{side}1" polycoef="0 -0.6 0 0 0" solref="0.02 1"/>'
        eq += f'<joint joint1="{p}slide_b" joint2="{p}slide_a" polycoef="0 1 0 0 0" solref="0.004 1"/>'
        act = (f'<position name="{p}grip" joint="{p}slide_a" kp="{self.f_cap / 0.002:.0f}" kv="40" '
               f'forcerange="{-self.f_cap} {self.f_cap}" ctrlrange="-0.004 {self.stroke_mm / 2 * MM}"/>')
        return body, act, eq, assets

    def _mjcf_parallel_fixed1(self, p, mu):
        """One fixed finger (b, inner face at x = −0.5 mm) + one finger on a rack (a), 0–100 mm (Fable's variant: the pad,
        its cable, the hook and the camera view stay static; not self-centring)."""
        aa, ga = self._finger_geoms(p, "a")
        ab, gb = self._finger_geoms(p, "b", pos="-0.0005 0 0")
        assets = aa + ab
        body = "".join([
            _box(f"{p}palm", (-25, -23, -98), (35, 23, -40), "hard"),
            _box(f"{p}housing", (-12, -20, -112), (112, 20, -96), "hard"),
            _box(f"{p}servo", (-12, -21, -96), (16, 21, -70), "hard"),
            _box(f"{p}wrist_cam", (-40, -15, -112), (-16, 15, -90), "hard"),
            gb,
            f'<body name="{p}finger_a" pos="0.0005 0 0" gravcomp="1">'
            f'<joint name="{p}slide_a" type="slide" axis="1 0 0" range="0 {self.stroke_mm * MM}" damping="3" armature="0.05"/>'
            f'<inertial pos="0.003 0 -0.15" mass="0.025" diaginertia="1e-5 1e-5 1e-5"/>'
            f'{ga}</body>'])
        act = (f'<position name="{p}grip" joint="{p}slide_a" kp="{self.f_cap / 0.002:.0f}" kv="40" '
               f'forcerange="{-self.f_cap} {self.f_cap}" ctrlrange="-0.004 {self.stroke_mm * MM}"/>')
        return body, act, "", assets

    # ---------------------------------------------------------------- W25b: the drawn (a′) and (a) (rnd/parts/gripper_rack.py)
    def _cad_finger(self, p, side, s, z_top, zv, v_len, pos="0 0 0"):
        """Convex x-z pieces of a CAD finger (gripper_rack.finger): face at x 0, back toward s·x, 10 mm thick, V-groove
        4 mm deep from zv over v_len, the last 10 mm chamfered on the outer face to a 2 mm tip at z −168, 22 mm wide."""
        t, tip, zt = 10.0, 2.0, -168.0
        v0, v1 = zv, zv - v_len
        vm = (v0 + v1) / 2
        pcs = [[(0, z_top), (s * t, z_top), (s * t, v0), (0, v0)]]
        if v_len > 0.5:
            pcs += [[(0, v0), (s * t, v0), (s * t, vm), (s * 4.0, vm)], [(s * 4.0, vm), (s * t, vm), (s * t, v1), (0, v1)]]
        pcs += [[(0, v1), (s * t, v1), (s * t, zt + 10.0), (s * tip, zt), (0, zt)]]
        assets, geoms = "", ""
        for k, pc in enumerate(pcs):
            assets += _prism(f"{p}m_f{side}{k}", pc, -11, 11)
            geoms += f'<geom name="{p}finger_{side}{"" if k == 0 else k}" type="mesh" mesh="{p}m_f{side}{k}" pos="{pos}" class="pad"/>'
        return assets, geoms

    def _mjcf_cad_rack1(self, p, mu):
        """rack1 (a′) as drawn, mirrored so the fixed face is at x = 0 and the moving finger comes from +x (sim x = 30 − CAD
        x): rods (the grasp roof at z −115.9), guard + lip, flex channel, garage floor, end block, hook lip, palm camera;
        the moving body carries the carriage, the STS3215 and the Ø38 pinion."""
        F = 30.0
        X = lambda a, b: (F - b, F - a)                    # CAD x range → sim x range
        st = "".join([                                   # v2: no static guard or flex channel beside the jaw (gripper_rack.R1 / LOOP)
            _box(f"{p}palm", (-5, -23, -98), (55, 23, -40), "hard"),
            _box(f"{p}plate", (*X(-144.6, 44.0)[:1], -30.5, -106.4), (X(-144.6, 44.0)[1], 32.0, -100.4), "hard"),
            _box(f"{p}rack", (X(-114.0, 14.0)[0], 17, -118.65), (X(-114.0, 14.0)[1], 25, -106.4), "hard"),
            _box(f"{p}rod0", (X(-144.1, 38.0)[0], -15, -120.4), (X(-144.1, 38.0)[1], -9, -114.4), "hard"),
            _box(f"{p}rod1", (X(-144.1, 38.0)[0], 3, -120.4), (X(-144.1, 38.0)[1], 9, -114.4), "hard"),
            _box(f"{p}garage", (X(-144.6, -110.6)[0], -28.7, -161.2), (X(-144.6, -110.6)[1], 32.0, -151.65), "hard"),
            _box(f"{p}end_block", (-14, -24.2, -118), (0, 15, -106.4), "hard"),
            # W29a hook lip (gripper_rack.hook_geom; sim x = 30 − CAD x): plate CAD x 40 … 44 up to z −118.6; lip root x 40 … 52
            # z −166 … −159, outer half x 52 … 60 z −164 … −159 (the rising underside as a step), up-stand x 57.5 … 60 z −159 … −157
            _box(f"{p}hook_plate", (-14, -11, -166), (-10, 11, -118.6), "hard"),
            _box(f"{p}hook_lip", (-22, -11, -166), (-10, 11, -159), "hard"),
            _box(f"{p}hook_lip2", (-30, -11, -164), (-22, 11, -159), "hard"),
            _box(f"{p}hook_stand", (-30, -11, -159), (-27.5, 11, -157), "hard"),
            _box(f"{p}wrist_cam", (-14, -66, -103), (14, -34, -71), "hard"),   # gripper_rack.CAMS (static side, above the plate)
        ])
        ab, gb = self._cad_finger(p, "b", -1, -118.0, -122.0, 28.0, pos="-0.0005 0 0")
        aa, ga = self._cad_finger(p, "a", +1, -112.4, -122.0, 28.0)
        mv = "".join([
            _box(f"{p}carriage", (10, -24.2, -149.65), (58.6, 13.4, -112.4), "hard"),
            _box(f"{p}pull_lip", (10, -11, -162), (13, 11, -158), "hard"),
            _box(f"{p}shroud", (0, 26.5, -157.15), (44, 28, -120.65), "hard"),
            _box(f"{p}shroud_lip", (0, 13.4, -157.15), (44, 28, -155.65), "hard"),
            f'<geom name="{p}pinion" type="cylinder" fromto="{_f(21.8 * MM, 17 * MM, -135.65 * MM)} {_f(21.8 * MM, 25 * MM, -135.65 * MM)}" size="{19 * MM}" class="hard"/>'])
        body = st + gb + (f'<body name="{p}finger_a" pos="0.0005 0 0" gravcomp="1">'
                          f'<joint name="{p}slide_a" type="slide" axis="1 0 0" range="0 {self.stroke_mm * MM}" damping="3" armature="0.05"/>'
                          f'<inertial pos="0.03 0 -0.13" mass="0.09" diaginertia="4e-5 4e-5 4e-5"/>{ga}{mv}</body>')
        act = (f'<position name="{p}grip" joint="{p}slide_a" kp="{self.f_cap / 0.002:.0f}" kv="40" '
               f'forcerange="{-self.f_cap} {self.f_cap}" ctrlrange="-0.004 {self.stroke_mm * MM}"/>')
        return body, act, "", ab + aa

    def _mjcf_cad_rack2(self, p, mu):
        """rack2 (a) as drawn (CAD frame, symmetric about x 0): fixed servo sleeve over the grasp zone, rods beside it, the
        finger carriages' bridges under it (grasp roof z −141.65); finger a (+x) carries the hook lip, b (−x) the pull lip."""
        st = "".join([
            _box(f"{p}palm", (-25, -23, -98), (35, 23, -40), "hard"),
            _box(f"{p}plate", (-80, -36.5, -106.4), (80, 35.5, -100.4), "hard"),
            _box(f"{p}wall_n", (-80, -36.5, -144.65), (-76, 35.5, -106.4), "hard"),
            _box(f"{p}wall_p", (76, -36.5, -144.65), (80, 35.5, -106.4), "hard"),
            _box(f"{p}sleeve", (-36.8, -24.2, -136.65), (11.8, 13.4, -106.4), "hard"),
            f'<geom name="{p}pinion" type="cylinder" fromto="{_f(0, 17 * MM, -122.65 * MM)} {_f(0, 25 * MM, -122.65 * MM)}" size="{10 * MM}" class="hard"/>',
            _box(f"{p}rod0", (-79.5, -34.5, -125.65), (79.5, -28.5, -119.65), "hard"),
            _box(f"{p}rod1", (-79.5, 27.5, -125.65), (79.5, 33.5, -119.65), "hard"),
            _box(f"{p}wrist_cam", (35, -69, -136), (61, -43, -100), "hard"),
        ])
        body = st
        assets = ""
        for side, s in (("a", 1), ("b", -1)):
            a_, g_ = self._cad_finger(p, side, s, -138.65, -142.65, 7.35)
            assets += a_
            lo = lambda x0, x1: (min(s * x0, s * x1), max(s * x0, s * x1))
            bx = lo(0, 20)
            ytop = -116.0 if side == "a" else -108.4
            g2 = "".join([
                _box(f"{p}blkm_{side}", (bx[0], -36, -138.65), (bx[1], -26.5, -116), "hard"),
                _box(f"{p}blkp_{side}", (bx[0], 27.0, -138.65), (bx[1], 35, ytop), "hard"),
                _box(f"{p}bridge_{side}", (bx[0], -36, -141.65), (bx[1], 35, -138.65), "hard"),
                _box(f"{p}rack_{side}", (lo(-61, 20)[0], 17, -136.0 if side == "a" else -113.65), (lo(-61, 20)[1], 25, -129.6 if side == "a" else -108.4), "hard"),
                _box(f"{p}hook_lip_{side}", (lo(10, 19)[0], -11, -166), (lo(10, 19)[1], 11, -158), "hard") if side == "a" else
                _box(f"{p}pull_lip_{side}", (lo(10, 13)[0], -11, -162), (lo(10, 13)[1], 11, -158), "hard")])
            body += (f'<body name="{p}finger_{side}" pos="{_f(s * 0.0005, 0, 0)}" gravcomp="1">'
                     f'<joint name="{p}slide_{side}" type="slide" axis="{s} 0 0" range="0 {self.stroke_mm / 2 * MM}" damping="3" armature="0.05"/>'
                     f'<inertial pos="{_f(s * 0.01, 0, -0.14)}" mass="0.04" diaginertia="1e-5 1e-5 1e-5"/>{g_}{g2}</body>')
        eq = f'<joint joint1="{p}slide_b" joint2="{p}slide_a" polycoef="0 1 0 0 0" solref="0.004 1"/>'
        act = (f'<position name="{p}grip" joint="{p}slide_a" kp="{self.f_cap / 0.002:.0f}" kv="40" '
               f'forcerange="{-self.f_cap} {self.f_cap}" ctrlrange="-0.004 {self.stroke_mm / 2 * MM}"/>')
        return body, act, eq, assets

    # ---------------------------------------------------------------- commands
    def cmd_close(self):
        if self.kind.startswith("parallel"):
            return -0.004                               # past contact: the force cap sets the grip
        return math.radians(self.jaw_range[1]) + 0.3

    def cmd_open(self, width_m):
        """Joint command that opens the jaws to ≈ width + 2 × 15 mm at the fingertips (or fully)."""
        need = width_m * 1000 + 30
        if self.kind == "pivot":
            need += self.fixed_face_x - self.clear_x
        if self.kind == "parallel":
            return min(self.stroke_mm, need) / 2 * MM
        if self.kind == "parallel1":
            return min(self.stroke_mm, need + self.fixed_clear_mm) * MM
        # pivot: smallest opening angle whose fingertip gap ≥ need (table from trials.calibrate)
        cand = [d for d, g in self._gap if g >= need]
        d = max(cand) if cand else min(d for d, _ in self._gap)
        return math.radians(d)

    def tcp_x(self, width_m):
        """Hand-frame x (m) where the object's centre should be: pivot = (fixed face or the hook foot's edge) − w/2 − 3 mm,
        so the fixed side clears it on the way down and the moving jaw sweeps it onto the fixed face; parallel = 0."""
        if self.kind == "parallel":
            return 0.0
        if self.kind == "parallel1":                   # fixed finger on −x, its face fixed_clear_mm off the object
            return (self.fixed_clear_mm - 0.5) * MM + width_m / 2
        return (min(self.fixed_face_x, self.clear_x) - 3) * MM - width_m / 2


GRIPPERS = {
    "current": Gripper("current", "current (CAD as drawn)", "pivot", mass_kg=0.365, cost_usd=0.0, lowest_mm=-176, clear_x=12.0,
                       notes="hook foot is the lowest point"),
    "pivot_fixed": Gripper("pivot_fixed", "(c) pivot, cranked jaw + nails", "pivot", mass_kg=0.38, cost_usd=3.0, lowest_mm=-178, flat_tilt=25.0,
                           notes="printed jaw + 2 stainless nail strips (ESTIMATE $3); D21 hook as a clip-on"),
    "parallel_rack": Gripper("parallel_rack", "(a) parallel, STS3215 rack", "parallel", mass_kg=0.40, cost_usd=25.0, lowest_mm=-182, v_groove=True,
                             notes="Robonine-class: 2 racks on one printed module-1 18T pinion (Ø18: 100 mm in one turn, "
                                   "F = τ/18 mm), Ø6 rods, 4 bushings (ESTIMATE +$25 vs today's gripper)"),
    "parallel_finray": Gripper("parallel_finray", "(b) parallel, UMI fin-ray", "parallel", mass_kg=0.42, cost_usd=27.0, lowest_mm=-182,
                               notes="as (a) + TPU fin-ray fingers"),
    "parallel_fixed1": Gripper("parallel_fixed1", "(a′) one fixed + one rack finger", "parallel1", mass_kg=0.39, cost_usd=20.0,
                               lowest_mm=-182, v_groove=True, notes="one rack, Ø36 pinion, one rod set; touch-then-close grasps (ESTIMATE +$20)"),
}


# W25b: the drawn grippers (rnd/parts/gripper_rack.py), kept apart from the study's five so hand_study.py's tables stay as
# they were; trials.py looks grippers up in ALL. Masses FROM CAD (gripper_rack.masses + the STS3215, + palm/roll as the
# study's mass_kg convention: today's 0.365 + the CAD delta); stroke 110; V-groove mid heights from the CAD.
CAD_GRIPPERS = {
    "cad_rack1": Gripper("cad_rack1", "(a′) rack1 as drawn (servo on the carriage)", "parallel1", mass_kg=0.365 + 0.15, cost_usd=8.0,
                         lowest_mm=-168, v_groove=True, stroke_mm=110.0, notes="gripper_rack.r1_parts: 36T pinion on a fixed rack"),
    "cad_rack2": Gripper("cad_rack2", "(a) rack2 as drawn (fixed servo, two racks)", "parallel", mass_kg=0.365 + 0.12, cost_usd=8.0,
                         lowest_mm=-168, v_groove=True, stroke_mm=110.0, notes="gripper_rack.r2_parts: 18T pinion, two racks"),
}
CAD_GRIPPERS["cad_rack1"].V = dict(top=-122.0, mid=-136.0, bot=-150.0, depth=4.0)   # rack1 v2 (loop layer, carriage shroud)
CAD_GRIPPERS["cad_rack2"].V = dict(top=-142.65, mid=-146.3, bot=-150.0, depth=4.0)
ALL = {**GRIPPERS, **CAD_GRIPPERS}


def hand_mount(p, g: Gripper, pos=(0, 0, 0.5), mu=0.7, dofs=("x", "y", "z", "yaw", "pitch", "roll"),
               kp_lin=3000.0, f_lin=40.0, kp_rot=30.0, t_rot=3.0):
    """A floating hand on 6 compliant position-controlled joints (stands in for the arm: stiffness ≈ 3 N/mm, ±40 N,
    ±3 N·m: ESTIMATEs of the arm + wrist at the hand). Returns (worldbody xml, actuator xml, equality xml, asset xml)."""
    axes = dict(x=("slide", "1 0 0"), y=("slide", "0 1 0"), z=("slide", "0 0 1"),
                yaw=("hinge", "0 0 1"), pitch=("hinge", "0 1 0"), roll=("hinge", "1 0 0"))
    joints, acts = "", ""
    for d in dofs:
        t, ax = axes[d]
        lin = t == "slide"
        joints += (f'<joint name="{p}{d}" type="{t}" axis="{ax}" damping="{20 if lin else 0.3}" armature="{0.5 if lin else 0.01}" '
                   f'range="{-2 if lin else -180} {2 if lin else 180}"/>')
        kp, fr = (kp_lin, f_lin) if lin else (kp_rot, t_rot)
        acts += f'<position name="{p}a_{d}" joint="{p}{d}" kp="{kp}" kv="{2 * math.sqrt(kp * (1.1 if lin else 0.012)):.3g}" forcerange="{-fr} {fr}"/>'
    body, gact, eq, assets = g.mjcf(p, mu)
    wb = (f'<body name="{p}hand" pos="{_f(*pos)}" gravcomp="1">{joints}'
          f'<inertial pos="0.005 0 -0.09" mass="0.6" diaginertia="2e-3 2e-3 1e-3"/>{body}'
          f'<site name="{p}tcp" pos="0 0 -0.156" size="0.003"/></body>')
    return wb, acts + gact, eq, assets
