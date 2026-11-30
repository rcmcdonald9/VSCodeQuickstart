"""S0.1: bench-arm simulation environment (docs/SOFTWARE_PLAN.md).  python -m sw.bench_env  (self-test)

One Pip arm (right arm kinematics, ranges and masses from rnd/params.py + rnd/twin.JR) on a bench stand at a table, with
a cube to pick. Interface conventions match the large open datasets (DROID / Open X-Embodiment), so their data and
checkpoints transfer:
- action: end-effector pose delta in the base frame [dx, dy, dz, drx, dry, drz] (m, rad per step) + gripper ∈ [0, 1]
  (1 = closed), at CONTROL_HZ. Joint targets come from damped-least-squares IK on the grasp site (W43a: the fixed pad
  face of the CAD rack1 jaw, GRIP below; the gripper is one fixed + one moving finger, 0–110 mm).
- the arm bodies are gravity-compensated (the real arm has the spring balancer + gravity feed-forward in its joint loops).
- observations: joint positions, EEF position and quaternion, gripper opening; images from a **wrist** camera and one
  **exterior** camera (DROID-style).
Gymnasium-style API: reset(seed) → obs; step(action) → obs, reward, done, info. The scripted expert lives in
`expert_action()` (used by sw/gen_demos.py).
"""
from __future__ import annotations

import math
import os

import numpy as np

os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco  # noqa: E402

from rnd.params import BASELINE, act  # noqa: E402
from rnd.twin import JR, actuator_model  # noqa: E402

CONTROL_HZ = 15
TABLE_Z = 0.75
SHOULDER_Z = TABLE_Z + 0.40         # bench stand: shoulder pitch axis 0.40 m above the table top
IMG = 160


# W43a: the CAD rack1 gripper (rnd/parts/gripper_rack.py, PIP_GRIPPER=rack1 = the default; docs/rnd/hand_study.md §5, (a′)),
# was two symmetric stand-in finger boxes (90 mm). CAD hand frame, mm, LEFT arm (origin on the wrist-pitch axis, fingers
# along −Z, the jaw closes along X); the bench hand body is 40 mm lower (z + 40) and the right arm mirrors y. Values FROM
# gripper_rack.r1_geom() / FINGER / HOOK / CAMS / STROKE (checked against the CAD by sw/test_description.py
# test_gripper_matches_cad; the same numbers as rnd/tasks_sim/robot.R1):
# - fixed finger, part of the gripper base: pad face x = F = +30, 10 mm thick (back at +X), 22 wide, root z −118 under the
#   end block, the last 10 mm chamfered on the back to a 2 mm tip at z −168; the D21 hook lip on its back.
# - moving finger on a carriage that carries the STS3215 (its Ø36 pinion rolls on a fixed rack under the 194 mm base plate):
#   one slide joint `jaw` = the opening, 0 … 110 mm, the moving pad face at x = F − opening.
# - grasp / TCP site `grasp` = the fixed pad face at the pad centre, 12 mm above the tips (z −156: l_hand 0.156 m; as
#   rnd/tasks_sim's tool site): the jaw always closes onto that face, so the hand's +X face is the reference.
# - grip 30 N (hand_study §5: 25–30 N), the STS3215's 45 rpm no-load through the Ø36 pinion ≈ 85 mm/s (joint damping).
GRIP = dict(F=30.0, t=10.0, w=22.0, tip=2.0, chamfer=10.0, z_tip=-168.0, root_fixed=-118.0, stroke=110.0, grasp_above_tip=12.0,
            x0=-144.6, x1=44.0, y_plate=(-30.5, 32.0), zb=-100.4, zp=-106.4, z_rod=-117.4, rod_d=6.0, rod_y=(-12.0, 6.0),
            rail_x1=38.0, y_pin=(17.0, 25.0), z_pitch=-117.65, c_top=-112.4, c_bot=-149.65, c_y=(-24.2, 13.4), c_len=48.6,
            z_sh=(-157.15, -120.65), y_sh=(26.5, 28.0), garage=34.0, hook_proud=20.0, hook_above=2.0, hook_h=7.0,
            cam_c=(30.0, -50.0, -87.0), cam_target=(15.0, 0.0, -160.0), cam_size=(25.0, 25.0, 16.0),
            mov_mass=0.0915, mov_com=(-29.9, -1.6, -134.3),   # kg; mm from the moving pad face (rnd/tasks_sim/robot.R1_MOV, FROM CAD)
            f_hold=30.0, v_close=0.085, closed_cmd=-0.004, pad_mu=0.7)
CUBE_HALF = 0.022


def _mm(v):
    return " ".join(f"{x / 1000:.6g}" for x in v)


def _ys(y, s):
    """A CAD (left-arm) y range in the arm of side s (−1: right, y mirrored)."""
    return tuple(sorted((s * y[0], s * y[1]))) if s < 0 else tuple(y)


def _box(lo, hi, extra=""):
    """A box geom from CAD-frame corners (mm, z already in the body frame)."""
    c = [(a + b) / 2 for a, b in zip(lo, hi)]
    h = [abs(b - a) / 2 for a, b in zip(lo, hi)]
    return f'<geom type="box" pos="{_mm(c)}" size="{_mm(h)}" mass="0" {extra}/>'


def _finger_mesh(name, face, back, z_top, s):
    """A rack1 finger as a convex prism mesh (gripper_rack.finger without the root V-groove and the pad pocket): pad face at
    x = face, back toward `back`, root z_top … the 2 mm tip at z_tip (CAD z, mm), 22 mm wide; vertices in the body frame (m)."""
    g = GRIP
    X = lambda u: face + back * u
    pts = [(X(0), z_top), (X(g["t"]), z_top), (X(g["t"]), g["z_tip"] + g["chamfer"]), (X(g["tip"]), g["z_tip"]), (X(0), g["z_tip"])]
    v = [(x, y, z + 40.0) for x, z in pts for y in (-g["w"] / 2, g["w"] / 2)]
    return f'<mesh name="{name}" vertex="{" ".join(_mm(p) for p in v)}"/>'


def _elbow_motor_geom(a, m, s):
    """W44a: a belt set's elbow motor sits in the upper-arm housing at its CAD centroid (rnd params elbow_motor_at /
    elbow_motor_y, mirrored in Y like rnd/twin.py); a mass carrier only, no contact. "" when the motor is at the elbow."""
    if a.elbow_motor_at is None:
        return ""
    return (f'<geom type="cylinder" size="0.043 0.025" pos="0 {s * a.elbow_motor_y:.5f} {-(a.elbow_motor_at - a.yaw_drop):.5f}" '
            f'euler="90 0 0" mass="{m["elbow"]}" rgba=".1 .1 .1 1" contype="0" conaffinity="0"/>')


def _gripper_xml(s=-1):
    """The rack1 gripper in the hand (wrist-roll) body: static base (plate, rails, −X end wall / garage, end block, fixed
    finger, hook lip, camera) + the moving finger body (carriage, pinion shroud, finger) on the `jaw` slide."""
    g = GRIP
    z = lambda v: v + 40.0
    ys = lambda y: _ys(y, s)
    pad = f'friction="{g["pad_mu"]} 0.02 0.002" rgba=".95 .55 .2 1"'
    hard = 'rgba=".85 .85 .82 1"'
    F, t = g["F"], g["t"]
    py, cy = ys(g["y_plate"]), ys(g["c_y"])
    rails_y = ys((min(g["rod_y"]) - g["rod_d"] / 2, g["y_pin"][1]))
    end_y = ys((g["c_y"][0], g["y_pin"][0] - 2.0))
    gar_y = ys((g["c_y"][0] - 4.5, g["y_plate"][1]))                 # −X end wall + garage (encloses the carriage when open)
    sh_y = ys((g["c_y"][1], g["y_sh"][1]))                           # pinion shroud beside the carriage
    yy = lambda y: -y if s < 0 else y
    L = [_box((g["x0"], py[0], z(g["zp"])), (g["x1"], py[1], z(g["zb"])), hard + ' name="grip_plate"'),
         _box((g["x0"], rails_y[0], z(g["z_rod"] - g["rod_d"] / 2)), (g["rail_x1"], rails_y[1], z(g["zp"])), 'rgba=".2 .2 .22 1" name="grip_rails"'),
         _box((g["x0"], gar_y[0], z(g["z_sh"][0] - 4.0)), (g["x0"] + g["garage"], gar_y[1], z(g["zp"])), hard + ' name="grip_garage"'),
         _box((F, end_y[0], z(g["root_fixed"])), (g["x1"], end_y[1], z(g["zp"])), hard + ' name="grip_endblock"'),
         f'<geom name="finger_fixed" type="mesh" mesh="finger_fixed" mass="0" {pad}/>',
         _box((F + t, -g["w"] / 2, z(g["z_tip"] + g["hook_above"])), (F + t + g["hook_proud"], g["w"] / 2, z(g["z_tip"] + g["hook_above"] + g["hook_h"])),
              'rgba=".2 .2 .22 1" name="grip_hook"')]
    c = np.array([g["cam_c"][0], yy(g["cam_c"][1]), z(g["cam_c"][2])])
    tg = np.array([g["cam_target"][0], yy(g["cam_target"][1]), z(g["cam_target"][2])])
    dn = (tg - c) / np.linalg.norm(tg - c)
    zc = -dn
    up = np.array([0.0, 0.0, 1.0])
    yc = up - (up @ zc) * zc
    yc /= np.linalg.norm(yc)
    xc = np.cross(yc, zc)
    L.append(f'<geom name="wrist_cam" type="box" pos="{_mm(c)}" size="{_mm(np.array(g["cam_size"]) / 2)}" zaxis="{dn[0]:.5f} {dn[1]:.5f} {dn[2]:.5f}" mass="0" rgba=".18 .18 .2 1"/>')
    # OV9281 board + lens (gripper_rack.CAMS rack1): above the plate, off its edge on the static side, aimed at the jaw
    L.append(f'<camera name="wrist" pos="{_mm(c + dn * (g["cam_size"][2] / 2 + 1.0))}" xyaxes="{" ".join(f"{v:.5f}" for v in (*xc, *yc))}" fovy="80"/>')
    L.append(f'<site name="grasp" pos="{F / 1000} 0 {z(g["z_tip"] + g["grasp_above_tip"]) / 1000}" size="0.005"/>')
    # moving finger body: frame on the moving pad face at opening 0 (x = F); joint jaw = opening (m)
    mc = g["mov_com"]
    damp = g["f_hold"] / g["v_close"]
    J = [f'<body name="jaw_moving" gravcomp="1" pos="{F / 1000} 0 0">',
         f' <joint name="jaw" type="slide" axis="-1 0 0" range="0 {g["stroke"] / 1000}" damping="{damp:.0f}" armature="0.05"/>',
         f' <inertial pos="{_mm((mc[0], yy(mc[1]), z(mc[2])))}" mass="{g["mov_mass"]}" diaginertia="4e-5 4e-5 4e-5"/>',
         f' <geom name="finger_moving" type="mesh" mesh="finger_moving" mass="0" {pad}/>',
         " " + _box((-t - g["c_len"], cy[0], z(g["c_bot"])), (-t, cy[1], z(g["c_top"])), hard + ' name="jaw_carriage"'),
         " " + _box((-t, cy[0], z(g["root_fixed"])), (0.0, cy[1], z(g["c_top"])), hard + ' name="jaw_root"'),
         " " + _box((-44.0, sh_y[0], z(g["z_sh"][0])), (0.0, sh_y[1], z(g["z_sh"][1])), hard + ' name="jaw_shroud"'),
         "</body>"]
    return "\n".join("       " + x for x in L + J)


def xml(d=BASELINE) -> str:
    a = d.arm
    m = {j: act(n)["mass"] for j, (n, _) in a.joints.items()}
    s = -1                              # right arm
    A = {j: actuator_model(j) for j in ARM}   # joint damping / armature: fitted actuators_<serial>.yaml when present, else datasheet
    return f"""<mujoco model="pip_bench_arm">
<option timestep="0.002" cone="elliptic" impratio="10"/>
<visual><headlight ambient=".4 .4 .4"/><global offwidth="640" offheight="640"/></visual>
<asset><texture name="grid" type="2d" builtin="checker" rgb1=".55 .5 .45" rgb2=".5 .45 .4" width="64" height="64"/>
 <material name="tbl" texture="grid" texrepeat="6 6"/>
 {_finger_mesh("finger_fixed", GRIP["F"], +1, GRIP["root_fixed"], s)}
 {_finger_mesh("finger_moving", 0.0, -1, GRIP["c_top"], s)}</asset>
<worldbody>
 <light name="key" pos="0.4 -0.6 2.0" dir="-0.2 0.3 -1" diffuse=".7 .7 .7"/>
 <geom name="floor" type="plane" size="3 3 .1" rgba=".7 .7 .72 1"/>
 <geom name="table" type="box" pos="0.45 0 {TABLE_Z - 0.02}" size="0.35 0.45 0.02" material="tbl" friction="1 0.01 0.001"/>
 <geom name="stand" type="box" pos="0 {-s * 0.10} {(SHOULDER_Z - 0.06) / 2}" size="0.04 0.04 {(SHOULDER_Z - 0.06) / 2}" rgba=".2 .2 .22 1"/>  <!-- top 6 cm under the pitch axis, 0.10 m inboard (the bracket clamps the shoulder from the torso side): with the inline roll (offset 69 mm, was 83) a post centred under the pitch axis sat inside the upper arm's sweep, and the twin's upper arm jammed on it -->
 <camera name="exterior" pos="1.15 -0.55 1.35" xyaxes="0.45 0.89 0 -0.42 0.21 0.88" fovy="55"/>
 <body name="sh" gravcomp="1" pos="0 {-s * 0.0} {SHOULDER_Z}">
  <joint name="pitch" axis="0 1 0" range="{JR['pitch'][0]} {JR['pitch'][1]}" damping="{A["pitch"]["viscous_nms"]}" armature="{A["pitch"]["armature"]}"/>
  <geom type="sphere" size="0.04" mass="{m['shoulder_pitch'] * 0.3}" rgba=".1 .1 .1 1"/>
  <body name="roll" gravcomp="1" pos="0 {s * a.roll_offset_y} 0">
   <joint name="roll" axis="{s} 0 0" range="{JR['roll'][0]} {JR['roll'][1]}" damping="{A["roll"]["viscous_nms"]}" armature="{A["roll"]["armature"]}"/>
   <geom type="sphere" size="0.038" mass="{m['shoulder_roll'] + a.roll_stage_mass}" rgba=".1 .1 .1 1"/>
   <body name="upper" gravcomp="1" pos="0 0 {-a.yaw_drop}">
    <joint name="yaw" axis="0 0 1" range="{JR['yaw'][0]} {JR['yaw'][1]}" damping="{A["yaw"]["viscous_nms"]}" armature="{A["yaw"]["armature"]}"/>
    <geom type="capsule" fromto="0 0 0 0 0 {-(a.l_upper - a.yaw_drop)}" size="0.032" mass="{a.bone_mass_upper + m['upper_yaw'] + a.yaw_stage_mass}" rgba=".9 .9 .9 1"/>
{_elbow_motor_geom(a, m, s)}
    <body name="fore" gravcomp="1" pos="0 0 {-(a.l_upper - a.yaw_drop)}">
     <joint name="elbow" axis="0 1 0" range="{JR['elbow'][0]} {JR['elbow'][1]}" damping="{A["elbow"]["viscous_nms"]}" armature="{A["elbow"]["armature"]}"/>
     <geom type="capsule" fromto="0 0 0 0 0 {-(a.l_fore - 0.06)}" size="0.026" mass="{a.bone_mass_fore + (m['elbow'] if a.elbow_motor_at is None else a.elbow_hub_mass)}" rgba=".9 .9 .9 1"/>
     <body name="wrist" gravcomp="1" pos="0 0 {-a.l_fore}">
      <joint name="wpitch" axis="0 1 0" range="{-a.wrist_pitch_range_deg} {a.wrist_pitch_range_deg}" damping="{A["wpitch"]["viscous_nms"]}" armature="{A["wpitch"]["armature"]}"/>
      <geom type="sphere" size="0.028" mass="{m['wrist_pitch']}" rgba=".1 .1 .1 1"/>
      <body name="hand" gravcomp="1" pos="0 0 -0.04">
       <joint name="wroll" axis="0 0 1" range="{JR['wroll'][0]} {JR['wroll'][1]}" damping="{A["wroll"]["viscous_nms"]}" armature="{A["wroll"]["armature"]}"/>
       <geom type="box" size="0.032 0.02 0.025" pos="0 0 -0.035" mass="{m['wrist_roll'] + m['gripper'] + a.gripper_mech_mass - GRIP['mov_mass']}" rgba=".15 .15 .15 1"/>
{_gripper_xml(s)}
      </body>
     </body>
    </body>
   </body>
  </body>
 </body>
 <body name="cube" pos="0.45 0 {TABLE_Z + 0.025}"><freejoint/>
  <geom type="box" size="0.022 0.022 0.022" mass="0.1" friction="1.2 0.01 0.001" rgba=".2 .5 .9 1"/></body>
 <site name="goal" pos="0.40 -0.15 {TABLE_Z + 0.002}" size="0.03 0.001" type="cylinder" rgba=".2 .8 .3 .5"/>
</worldbody>
<actuator>
 {''.join(f'<position name="a_{j}" joint="{j}" kp="{kp}" kv="{kv}"/>' for j, kp, kv in (("pitch", 600, 40), ("roll", 600, 40), ("yaw", 300, 20), ("elbow", 400, 25), ("wpitch", 120, 6), ("wroll", 40, 2)))}
 <position name="a_grip" joint="jaw" kp="{GRIP['f_hold'] / 0.002:.0f}" forcerange="{-GRIP['f_hold']} {GRIP['f_hold']}" ctrllimited="true" ctrlrange="{GRIP['closed_cmd']} {GRIP['stroke'] / 1000}"/>
</actuator></mujoco>"""


ARM = ["pitch", "roll", "yaw", "elbow", "wpitch", "wroll"]


def grip_ctrl(a6):
    """Gripper action (0 open … 1 closed) → the jaw servo's opening target (m): fully open 110 mm; closed commands 4 mm
    past contact, so the servo's 30 N force cap sets the grip (rnd/tasks_sim jaw_closed)."""
    a6 = min(max(float(a6), 0.0), 1.0)
    return (1 - a6) * GRIP["stroke"] / 1000 + a6 * GRIP["closed_cmd"]


class BenchEnv:
    def __init__(self, render=True, img=IMG, xml_path=None):
        # xml_path: load an exported MJCF instead (W42a: sw/description/pip_bench_arm.xml with the CAD meshes; same bodies,
        # joints, actuators and masses as xml(), see sw/export_description.py)
        self.m = mujoco.MjModel.from_xml_path(str(xml_path)) if xml_path else mujoco.MjModel.from_xml_string(xml())
        self.d = mujoco.MjData(self.m)
        self.render_on = render
        self.renderer = mujoco.Renderer(self.m, img, img) if render else None
        self.site = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, "grasp")
        self.goal = self.m.site_pos[mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, "goal")].copy()
        self.qadr = [self.m.jnt_qposadr[mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, j)] for j in ARM]
        self.dadr = [self.m.jnt_dofadr[mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, j)] for j in ARM]
        self.cube = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, "cube")
        self.n_sub = int(round(1 / CONTROL_HZ / self.m.opt.timestep))
        self.rng = np.random.default_rng(0)
        self._d2 = mujoco.MjData(self.m)
        self.jaw_q = self.m.jnt_qposadr[mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, "jaw")]
        self._reset_n = 0
        self.jrange = np.array([self.m.jnt_range[mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, j)] for j in ARM])

    WS_LO, WS_HI = np.array([0.15, -0.40, TABLE_Z + 0.015]), np.array([0.75, 0.40, TABLE_Z + 0.55])   # commanded-target workspace box

    # ---- helpers
    def eef(self):
        p = self.d.site_xpos[self.site].copy()
        R = self.d.site_xmat[self.site].reshape(3, 3).copy()
        return p, R

    SEEDS = (np.array([-0.8, 0, 0, -1.0, 1.8, 0]), np.array([-0.5, 0.3, 0, -1.4, 1.9, 0]), np.array([-1.0, 0.6, 0.5, -0.8, 1.8, 0]))

    def _ik(self, p_t, R_t, iters=30):
        """Warm-started DLS; if it stalls (> 5 mm), retry from fixed seed poses and keep the best."""
        q = self._ik_from(self.ctrl_q, p_t, R_t, iters)
        if self._ik_err > 0.005:
            best = (self._ik_err, q)
            for sd in self.SEEDS:
                q2 = self._ik_from(sd, p_t, R_t, 60)
                if self._ik_err < best[0]:
                    best = (self._ik_err, q2)
            self._ik_err, q = best
        return q

    def _ik_from(self, q0, p_t, R_t, iters):
        """Damped least squares on a scratch copy of the state; returns joint targets."""
        d2 = self._d2
        d2.qpos[:] = self.d.qpos
        q = np.array(q0, float).copy()
        for k, a in enumerate(self.qadr):
            d2.qpos[a] = q[k]
        jp, jr = np.zeros((3, self.m.nv)), np.zeros((3, self.m.nv))
        for _ in range(iters):
            mujoco.mj_kinematics(self.m, d2); mujoco.mj_comPos(self.m, d2)
            p = d2.site_xpos[self.site]; R = d2.site_xmat[self.site].reshape(3, 3)
            ep = p_t - p
            er = 0.5 * (np.cross(R[:, 0], R_t[:, 0]) + np.cross(R[:, 1], R_t[:, 1]) + np.cross(R[:, 2], R_t[:, 2]))
            self._ik_err = float(np.linalg.norm(ep))
            if self._ik_err < 1e-4 and np.linalg.norm(er) < 1e-3:
                break
            mujoco.mj_jacSite(self.m, d2, jp, jr, self.site)
            J = np.vstack([jp[:, self.dadr], 0.3 * jr[:, self.dadr]])
            e = np.concatenate([ep, 0.3 * er])
            dq = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), e)
            q = q + dq
            q = np.clip(q, self.jrange[:, 0], self.jrange[:, 1])
            for k, a in enumerate(self.qadr):
                d2.qpos[a] = q[k]
        return q

    def _pose_err(self, q, p_t, R_t):
        d2 = self._d2
        for k, a in enumerate(self.qadr):
            d2.qpos[a] = q[k]
        mujoco.mj_kinematics(self.m, d2); mujoco.mj_comPos(self.m, d2)
        p = d2.site_xpos[self.site]; R = d2.site_xmat[self.site].reshape(3, 3)
        er = 0.5 * (np.cross(R[:, 0], R_t[:, 0]) + np.cross(R[:, 1], R_t[:, 1]) + np.cross(R[:, 2], R_t[:, 2]))
        e = np.concatenate([p_t - p, 0.3 * er])
        return e, float(e @ e)

    def _ik_continuous(self, q0, p_t, R_t, iters=30):
        """Teleop IK (sw/teleop_sim.py): _ik_from's DLS (same weighted pose error, same damping, warm start, no re-seeding:
        a teleop target must not jump branch) with two changes. (1) Active set: a joint at its limit that the step would
        push further out is taken out of the Jacobian for that iteration, so the other joints make up for it instead of
        the clip throwing the step away. (2) The best iterate is returned (q0 included), never a worse one.
        Why (W14a): plain DLS with the joint clip diverges against a limit. Teleop seed 3's hand-down pose needs the wrist
        pitch at its 119° bound; its clipped iterates wandered 0.15–0.7 m off the target, so the joint target thrashed at
        the 1.8 rad/s slew for the whole episode (on the pre-W13c masses it never left phase 0 in 260 steps; on W13c's the
        hand left the workspace box and a 20° wrist-pitch lag ended it on a tracking-error stop). 40 seeds: 36 placed and
        2 tracking-error stops with _ik_from → 39 placed, no stops."""
        d2 = self._d2
        d2.qpos[:] = self.d.qpos
        lo, hi = self.jrange[:, 0], self.jrange[:, 1]
        q = np.clip(np.array(q0, float), lo, hi)
        e, c = self._pose_err(q, p_t, R_t)
        best = (c, q.copy(), e)
        jp, jr = np.zeros((3, self.m.nv)), np.zeros((3, self.m.nv))
        for _ in range(iters):
            if c < 1e-9:
                break
            mujoco.mj_jacSite(self.m, d2, jp, jr, self.site)          # d2 is at q (_pose_err)
            J = np.vstack([jp[:, self.dadr], 0.3 * jr[:, self.dadr]])
            free = np.ones(len(q), bool)
            for _k in range(len(q)):
                dq = np.zeros(len(q))
                Jf = J[:, free]
                dq[free] = Jf.T @ np.linalg.solve(Jf @ Jf.T + 1e-4 * np.eye(6), e)
                out = free & (((q <= lo + 1e-9) & (dq < 0)) | ((q >= hi - 1e-9) & (dq > 0)))
                if not out.any():
                    break
                free &= ~out
            q = np.clip(q + dq, lo, hi)
            e, c = self._pose_err(q, p_t, R_t)
            if c < best[0]:
                best = (c, q.copy(), e)
        c, q, e = best
        self._pose_err(q, p_t, R_t)
        self._ik_err = float(np.linalg.norm(e[:3]))
        return q

    def obs(self):
        p, R = self.eef()
        quat = np.zeros(4); mujoco.mju_mat2Quat(quat, R.flatten())
        o = dict(qpos=np.array([self.d.qpos[a] for a in self.qadr]), eef_pos=p, eef_quat=quat,
                 gripper=float(1.0 - self.d.qpos[self.jaw_q] / (GRIP["stroke"] / 1000)),   # 0 open (110 mm) … 1 closed
                 cube_quat=self.d.xquat[self.cube].copy(),
                 cube_pos=self.d.xpos[self.cube].copy())
        if self.render_on:
            for cam in ("wrist", "exterior"):
                self.renderer.update_scene(self.d, camera=cam)
                o[f"image_{cam}"] = self.renderer.render().copy()
        return o

    # ---- API
    def reset(self, seed=None):
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        mujoco.mj_resetData(self.m, self.d)
        home = {"pitch": -0.9, "roll": 0.0, "yaw": 0.0, "elbow": -1.2, "wpitch": -0.5, "wroll": 0.0}
        for j, a in zip(ARM, self.qadr):
            self.d.qpos[a] = home[j]
        qa = self.m.jnt_qposadr[mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, "cube")] if False else self.m.body_jntadr[self.cube]
        adr = self.m.jnt_qposadr[qa]
        # spawn inside the verified top-down workspace of this arm (IK map + tracking: x 0.40–0.50, y −0.20…0.00; across the body, y > 0.02, the arm tracks poorly near its roll/yaw limits)
        self.d.qpos[adr:adr + 3] = [self.rng.uniform(0.40, 0.50), self.rng.uniform(-0.20, 0.0), TABLE_Z + 0.023]
        yaw = self.rng.uniform(-0.6, 0.6)
        self.d.qpos[adr + 3:adr + 7] = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
        # domain randomisation (light, cube colour), part of S0.3
        self.m.light_diffuse[0] = self.rng.uniform(0.5, 0.9, 3)
        self.m.geom_rgba[-1][:3] = self.rng.uniform(0.1, 0.9, 3)
        mujoco.mj_forward(self.m, self.d)
        self.ctrl_q = np.array([self.d.qpos[a] for a in self.qadr])
        self.d.ctrl[:6] = self.ctrl_q
        p, R = self.eef()
        self.target_p, self.target_R = p, R
        self.t = 0
        self._reset_n += 1
        self.plan_log = []
        return self.obs()

    def step(self, action):
        a = np.clip(np.asarray(action, float), [-0.02] * 3 + [-0.1] * 3 + [0], [0.02] * 3 + [0.1] * 3 + [1])
        self.target_p = np.clip(self.target_p + a[:3], self.WS_LO, self.WS_HI)
        dR = np.zeros(9); mujoco.mju_quat2Mat(dR, self._rotvec_quat(a[3:6]))
        self.target_R = dR.reshape(3, 3) @ self.target_R
        q = self._ik(self.target_p, self.target_R)
        self.ctrl_q = q
        self.d.ctrl[:6] = q
        self.d.ctrl[6] = grip_ctrl(a[6])
        for _ in range(self.n_sub):
            mujoco.mj_step(self.m, self.d)
        self.t += 1
        o = self.obs()
        success = bool(np.linalg.norm(o["cube_pos"][:2] - self.goal[:2]) < 0.04 and o["cube_pos"][2] < TABLE_Z + 0.03 and a[6] < 0.5)
        return o, float(success), success or self.t >= 200, dict(success=success)

    @staticmethod
    def _rotvec_quat(v):
        th = np.linalg.norm(v)
        if th < 1e-9:
            return np.array([1.0, 0, 0, 0])
        ax = v / th
        return np.concatenate([[math.cos(th / 2)], math.sin(th / 2) * ax])

    # ---- scripted expert (S0.3): top-down pick, carry, place
    GRIP_HOLD = 14          # steps (0.93 s) the expert holds a jaw command: the rack jaw sweeps 110 → 44 mm at ≈ 85 mm/s
    GRASP_CLEAR = 0.003     # the fixed pad face stops this far off the cube face on the way down; the moving jaw sweeps the cube onto it
    HAND_CLEAR = 0.010      # planner: wanted distance of the hand / jaw collision geometry from the arm at every waypoint (m)
    TWIST_STEP = 0.07       # rad per step about the vertical (1.05 rad/s): the wrist roll's STS3215 lags 0.36 rad at 0.1 (teleop's 0.35 rad tracking stop)
    TRAVEL_W = 0.05         # planner: cost per rad of joint travel between waypoints
    CLEAR_BODIES = ("fore", "upper", "roll", "sh", "torso_pitch_module")   # the arm links the hand can fold onto (the wrist is its parent)

    @staticmethod
    def _Rz(yaw):
        """Hand pointing down (fingers along world −z), its jaw axis (hand +x, toward the fixed finger) at `yaw`."""
        c, s = math.cos(yaw), math.sin(yaw)
        return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])

    @staticmethod
    def _down_heading(R):
        """Heading (world yaw of the hand's +x jaw axis) the hand would have after the shortest tilt to pointing down: the
        expert tilts that way, so planned yaws and the twist are measured from it (at the home pose the hand points
        forward-up, where the raw heading of +x is the opposite one)."""
        a, b = R[:, 2], np.array([0.0, 0.0, 1.0])
        k, c = np.cross(a, b), float(a @ b)
        s = float(np.linalg.norm(k))
        k = k / s if s > 1e-9 else np.array([1.0, 0.0, 0.0])
        v = R[:, 0]
        v = v * c + np.cross(k, v) * s + k * (k @ v) * (1 - c)
        return math.atan2(v[1], v[0])

    def _clear_sets(self):
        if not hasattr(self, "_hand_g"):
            m = self.m
            bid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
            hand = {bid("hand"), bid("jaw_moving")}
            arm = {bid(n) for n in self.CLEAR_BODIES} - {-1}
            live = lambda g: m.geom_contype[g] or m.geom_conaffinity[g]
            self._hand_g = [g for g in range(m.ngeom) if m.geom_bodyid[g] in hand and live(g)]
            self._arm_g = [g for g in range(m.ngeom) if m.geom_bodyid[g] in arm and live(g)]
            self._jaw_adr = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "jaw")]
        return self._hand_g, self._arm_g

    def clearance(self, q, opening=None):
        """Smallest distance (m, < 0 = penetration) between the hand + moving jaw and the arm links at arm pose q (jaw at
        `opening` m, else as it is now). Planner check (W43a): the rack gripper's 194 mm base reaches the forearm when the
        wrist folds with the plate in the pitch plane."""
        hg, ag = self._clear_sets()
        d2 = self._d2
        d2.qpos[:] = self.d.qpos
        for k, a in enumerate(self.qadr):
            d2.qpos[a] = q[k]
        if opening is not None:
            d2.qpos[self._jaw_adr] = opening
        mujoco.mj_kinematics(self.m, d2)
        best = 0.1
        for g1 in hg:
            for g2 in ag:
                best = min(best, mujoco.mj_geomDistance(self.m, d2, g1, g2, best, None))
        return best

    def _score(self, q, yaw, points, opening):
        """IK through `points` (site positions, hand down at `yaw`) from q: (cost, last q, smallest clearance). Cost = IK
        error, clearance deficit below HAND_CLEAR and joint travel (TRAVEL_W per rad: of two clear yaws, the one nearer the
        arm's current pose, which a warm-started teleop IK also reaches without wandering) at each point."""
        Rt, cost, clr = self._Rz(yaw), 0.0, 1.0
        for p in points:
            q0 = q
            q = self._ik_from(q, p, Rt, 60)
            err = self._ik_err
            if err > 0.005:
                for sd in self.SEEDS:
                    q2 = self._ik_from(sd, p, Rt, 60)
                    if self._ik_err < err:
                        q, err = q2, self._ik_err
            c = self.clearance(q, opening)
            clr = min(clr, c)
            cost += 50 * err + 20 * max(0.0, self.HAND_CLEAR - c) + self.TRAVEL_W * float(np.abs(q - q0).sum())
        return cost, q, clr

    def plan_yaws(self, cy, pick_pts, place_pts):
        """W43a planner: the hand yaw for the pick (cy + k·90°: the cube's faces, within 135° of the current hand yaw; the
        expert's rotation error ½ Σ eᵢ × e*ᵢ is blind to a half turn) and for the place (the pick yaw + j·90°, j = −1…1),
        chosen together: IK through the pick waypoints (jaw open, then on the cube) and on through the place waypoints,
        scored by IK error, clearance deficit at each waypoint and the turns. A fixed modulo-90° yaw (W42a) could leave the
        gripper's 194 mm base in the wrist-pitch plane, where a folded wrist lays it on the forearm (4/10 meshed seeds); a
        place yaw chosen only after the grasp could find no clear pose from there."""
        cur = self._down_heading(self.target_R)
        wrap = lambda x: abs((x + math.pi) % (2 * math.pi) - math.pi)
        held = 2 * CUBE_HALF
        best = None
        for k in (-2, -1, 0, 1, 2):
            yp = cy + k * math.pi / 2
            if wrap(yp - cur) > math.radians(135):
                continue
            pts = pick_pts(yp)
            c1, q1, r1 = self._score(self.ctrl_q, yp, pts[:2], GRIP["stroke"] / 1000)
            c2, q2, r2 = self._score(q1, yp, pts[2:], held)
            for j in (-1, 0, 1):
                yl = yp + j * math.pi / 2
                pts = place_pts(yl)
                cm, qm, rm = self._score(q2, yp + j * math.pi / 4, pts[:1], held) if j else (0.0, q2, 1.0)   # mid-twist on the carry
                c3, _, r3 = self._score(qm, yl, pts, held)
                c3, r3 = c3 + cm, min(r3, rm)
                cost = c1 + c2 + c3 + 0.002 * (wrap(yp - cur) + abs(j) * math.pi / 2)
                if best is None or cost < best[0]:
                    best = (cost, yp, yl, min(r1, r2, r3))
        self.plan_log = getattr(self, "plan_log", []) + [dict(t=self.t, yaw_pick=best[1], yaw_place=best[2], cost=best[0], clearance=best[3])]
        return best[1], best[2]

    def expert_action(self, o, phase):
        p = self.target_p; g = self.goal                                  # commanded pose (DROID-style deltas on the command)
        if phase <= 2 or not hasattr(self, "_latch"):
            self._latch = o["cube_pos"].copy()                            # cube position latched at the grasp
        c = self._latch
        q = o["cube_quat"]; cy = 2 * math.atan2(q[3], q[0])          # cube yaw; grasp across faces → align the jaw modulo 90°
        cy = (cy + math.pi / 4) % (math.pi / 2) - math.pi / 4
        off = lambda yaw, d: np.array([math.cos(yaw), math.sin(yaw), 0.0]) * d   # site (fixed pad face) from the cube centre
        gp_of = lambda y: c + off(y, CUBE_HALF + self.GRASP_CLEAR)            # grasp: site 2 mm over the cube centre, tips 10 mm off the table
        pl_of = lambda y: np.array([g[0], g[1], 0.0]) + off(y, CUBE_HALF)     # place: the cube (now against the fixed pad) over the goal
        if getattr(self, "_plan_n", None) != self._reset_n:
            self._plan_n = self._reset_n
            yp, yl = self.plan_yaws(cy, lambda y: [gp_of(y) + [0, 0, z] for z in (0.12, 0.002, 0.15)],
                                    lambda y: [pl_of(y) + [0, 0, z] for z in (c[2] + 0.13, TABLE_Z + 0.03)])   # (the retreat after release is not scored)
            self._k_pick, self._yaw_place = round((yp - cy) / (math.pi / 2)), yl
        yaw = cy + self._k_pick * math.pi / 2 if phase <= 3 else self._yaw_place
        R_t = self._Rz(yaw)
        R = self.target_R
        er = 0.5 * (np.cross(R[:, 0], R_t[:, 0]) + np.cross(R[:, 1], R_t[:, 1]) + np.cross(R[:, 2], R_t[:, 2]))
        # command = the shortest tilt to hand-down + a twist about the hand's own axis (the wrist roll) toward the planned yaw,
        # not the geodesic to the target: with a yaw up to 135° away the geodesic swings the whole arm (teleop's warm-started
        # IK wandered to the yaw joint's far side) and lays a still-untwisted base on the forearm
        tilt = np.cross(R[:, 2], [0.0, 0.0, 1.0])
        dyaw = (yaw - self._down_heading(R) + math.pi) % (2 * math.pi) - math.pi
        rot = np.clip(tilt * 0.8, -0.1, 0.1) + R[:, 2] * float(np.clip(dyaw * 0.8, -self.TWIST_STEP, self.TWIST_STEP))
        gp, pl = gp_of(yaw), pl_of(yaw)
        plan = {0: (gp + [0, 0, 0.12], 0.0), 1: (gp + [0, 0, 0.002], 0.0), 2: (gp + [0, 0, 0.002], 1.0), 3: (gp + [0, 0, 0.15], 1.0),
                4: (pl + [0, 0, c[2] + 0.13], 1.0), 5: (pl + [0, 0, TABLE_Z + 0.03], 1.0), 6: (pl + [0, 0, TABLE_Z + 0.03], 0.0),
                7: (pl + [0, 0, TABLE_Z + 0.18], 0.0)}
        tgt, grip = plan[phase]
        if phase == 0:                                   # stay high until the hand points down: tilted, the 194 mm base reaches far below the site
            tgt = tgt + [0, 0, max(0.0, c[2] + 0.12 + 0.25 * (1 - R[2, 2]) - tgt[2])]
        e = tgt - p
        act_ = np.concatenate([np.clip(e * 0.6, -0.02, 0.02), rot, [grip]])
        track = np.linalg.norm(o["eef_pos"] - self.target_p) < 0.015                 # the arm has caught up with the command
        done_phase = np.linalg.norm(e) < (0.006 if phase in (1, 5) else 0.015) and np.linalg.norm(er) < 0.08 and track
        return act_, done_phase


def rollout_expert(env, seed, max_steps=200, record=False):
    o = env.reset(seed); phase, hold, frames = 0, 0, []
    for _ in range(max_steps):
        a, ok = env.expert_action(o, phase)
        if phase in (2, 6):
            hold += 1; ok = hold > env.GRIP_HOLD
        if ok:
            phase, hold = phase + 1, 0
        if phase > 7:
            break
        if record:
            frames.append((o, a))
        o, r, done, info = env.step(a)
        if info["success"] and phase >= 7:
            break
    final = env.obs()
    ok = bool(np.linalg.norm(final["cube_pos"][:2] - env.goal[:2]) < 0.04 and final["cube_pos"][2] < TABLE_Z + 0.03)
    return ok, frames


if __name__ == "__main__":
    import time
    env = BenchEnv(render=True)
    t0 = time.time(); res = [rollout_expert(env, s)[0] for s in range(10)]
    dt = time.time() - t0
    print(f"scripted expert: {sum(res)}/10 succeed; {dt / 10:.1f} s per episode with 2 cameras at {IMG}px")
