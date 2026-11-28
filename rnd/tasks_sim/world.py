"""Furniture and objects with real dimensions (m, kg) for the task scenes.

Furniture is static (contype 2 / conaffinity 3: the robot's geoms collide with it and a contact is a failure; the IK
model checks clearance against the same XML). Objects are free bodies (contype 3 / conaffinity 3).
Dimensions: table 0.75 m (R1), kitchen counter 0.90 m with a 75 × 100 mm toe kick, bed 0.55 m, shelves 1.20 / 1.40 m
(R1), 24" dishwasher (door open flat at 0.20 m, lower rack pulled out onto it), laundry basket 60 × 45 × 28 cm / 9.07 kg
(R2d, rnd/basket.py), stick vacuum 2.6 kg (handheld unit 1.6 kg, wand 0.3 kg, floor head 0.7 kg; ESTIMATE from common
lightweight cordless sticks).
"""
from __future__ import annotations

import math

FURN = 'contype="2" conaffinity="3"'
OBJ = 'contype="3" conaffinity="3"'
WOOD = ".62 .47 .33 1"
WHITE = ".93 .93 .92 1"


def box(name, pos, half, rgba=WOOD, extra=""):
    return (f'<geom name="{name}" type="box" pos="{pos[0]:.4f} {pos[1]:.4f} {pos[2]:.4f}" size="{half[0]:.4f} {half[1]:.4f} {half[2]:.4f}" '
            f'rgba="{rgba}" {FURN} {extra}/>')


def table(name, cx, cy, lx=0.80, ly=1.20, top=0.75, t=0.03, apron=0.08, rgba=WOOD):
    """Table with four 50 mm legs and an apron; the base can go under the top between the legs (apron underside at
    top − t − apron)."""
    out = [box(f"{name}_top", (cx, cy, top - t / 2), (lx / 2, ly / 2, t / 2), rgba)]
    for i, sx in enumerate((-1, 1)):
        for k, sy in enumerate((-1, 1)):
            out.append(box(f"{name}_leg{i}{k}", (cx + sx * (lx / 2 - 0.04), cy + sy * (ly / 2 - 0.04), (top - t) / 2), (0.025, 0.025, (top - t) / 2), rgba))
    for sx in (-1, 1):
        out.append(box(f"{name}_apx{sx}", (cx + sx * (lx / 2 - 0.035), cy, top - t - apron / 2), (0.01, ly / 2 - 0.06, apron / 2), rgba))
    return "".join(out)


def counter(name, x_front, cy, ly=1.8, depth=0.60, top=0.90, kick=(0.075, 0.10), facing=-1, rgba=WHITE):
    """Kitchen counter whose front face is at x = x_front, the cabinet extending away from the robot (facing = −1: the
    front faces −x). Toe kick: 75 mm deep × 100 mm high."""
    s = -facing
    out = [box(f"{name}_top", (x_front + s * depth / 2 - s * 0.02, cy, top - 0.02), (depth / 2 + 0.02, ly / 2, 0.02), ".75 .75 .72 1"),
           box(f"{name}_cab", (x_front + s * (depth + kick[0]) / 2, cy, (top - 0.04 + kick[1]) / 2), ((depth - kick[0]) / 2, ly / 2, (top - 0.04 - kick[1]) / 2), rgba),
           box(f"{name}_kick", (x_front + s * (kick[0] + (depth - kick[0]) / 2), cy, kick[1] / 2), ((depth - kick[0]) / 2, ly / 2, kick[1] / 2), ".3 .3 .3 1")]
    return "".join(out)


def bed(name, x_edge, cy, lx=2.0, ly=1.4, top=0.55, rgba=".85 .85 .95 1"):
    """Bed (mattress + frame to the floor) whose near long edge is at x = x_edge."""
    return box(f"{name}", (x_edge + lx / 2, cy, top / 2), (lx / 2, ly / 2, top / 2), rgba)


def shelf(name, x_front, cy, width=0.80, depth=0.30, boards=(0.10, 0.45, 0.80, 1.20, 1.40, 1.75), t=0.018, rgba=WOOD):
    """Open bookcase, front at x = x_front, boards (top surfaces) at the given heights, side panels and back."""
    out = []
    for i, z in enumerate(boards):
        out.append(box(f"{name}_b{i}", (x_front + depth / 2, cy, z - t / 2), (depth / 2, width / 2, t / 2), rgba))
    h = boards[-1]
    for sy in (-1, 1):
        out.append(box(f"{name}_side{sy}", (x_front + depth / 2, cy + sy * (width / 2 + t / 2), h / 2), (depth / 2, t / 2, h / 2), rgba))
    out.append(box(f"{name}_back", (x_front + depth + 0.005, cy, h / 2), (0.005, width / 2, h / 2), rgba))
    return "".join(out)


def dishwasher(name, x_face, cy, door_z=0.20, door_len=0.55, rack_z=0.215, tine_h=0.12, tine_dy=0.032, width=0.56):
    """24" dishwasher in a counter run, door open flat (top at door_z) towards −x from the face at x = x_face; the lower
    rack pulled out onto the door (wire floor at rack_z, from 0.03 to 0.53 m in front of the face). Plate tines: rows
    along x (front to back), tine_dy apart, tine_h high; a plate stands in a slot with its plane along x–z."""
    out = [box(f"{name}_door", (x_face - door_len / 2, cy, door_z - 0.03), (door_len / 2, width / 2, 0.03), ".8 .8 .82 1"),
           box(f"{name}_tub", (x_face + 0.30, cy, 0.45), (0.30, width / 2 + 0.02, 0.41), ".7 .7 .72 1")]
    x0, x1 = x_face - 0.53, x_face - 0.03
    out.append(box(f"{name}_rack", ((x0 + x1) / 2, cy, rack_z - 0.004), ((x1 - x0) / 2, width / 2 - 0.02, 0.004), ".55 .55 .6 1"))
    for sy in (-1, 1):
        out.append(box(f"{name}_rackside{sy}", ((x0 + x1) / 2, cy + sy * (width / 2 - 0.02), rack_z + 0.06), ((x1 - x0) / 2, 0.003, 0.06), ".55 .55 .6 1"))
    out.append(box(f"{name}_rackfront", (x0, cy, rack_z + 0.04), (0.003, width / 2 - 0.02, 0.04), ".55 .55 .6 1"))
    n = int((width - 0.10) / tine_dy)
    for k in range(n + 1):
        y = cy - (width - 0.10) / 2 + k * tine_dy
        for xi in range(5):                                             # wire tines, 3 mm, 10 cm apart along the row
            x = x0 + 0.06 + xi * 0.10
            out.append(f'<geom name="{name}_t{k}_{xi}" type="capsule" fromto="{x:.4f} {y:.4f} {rack_z:.4f} {x + 0.01:.4f} {y:.4f} {rack_z + tine_h:.4f}" '
                       f'size="0.0018" rgba=".5 .5 .55 1" {FURN}/>')
    return "".join(out), [cy - (width - 0.10) / 2 + (k + 0.5) * tine_dy for k in range(n)]


def body(name, pos, geoms, euler=(0, 0, 0)):
    return f'<body name="{name}" pos="{pos[0]:.4f} {pos[1]:.4f} {pos[2]:.4f}" euler="{euler[0]} {euler[1]} {euler[2]}"><freejoint name="{name}_free"/>{geoms}</body>'


def obj_box(name, pos, size, mass, rgba=".85 .2 .1 1", mu=0.8, euler=(0, 0, 0)):
    g = f'<geom name="{name}_g" type="box" size="{size[0] / 2} {size[1] / 2} {size[2] / 2}" mass="{mass}" rgba="{rgba}" friction="{mu} 0.02 0.002" condim="6" {OBJ}/>'
    return body(name, pos, g, euler)


def obj_cyl(name, pos, r, h, mass, rgba=".85 .15 .1 1", mu=0.8, euler=(0, 0, 0)):
    g = f'<geom name="{name}_g" type="cylinder" size="{r} {h / 2}" mass="{mass}" rgba="{rgba}" friction="{mu} 0.02 0.002" condim="6" {OBJ}/>'
    return body(name, pos, g, euler)


# ------------------------------------------------------------------------------------------- laundry basket (R2d)
BASKET = dict(L=0.60, W=0.45, H=0.28, wall=0.006, bar_t=0.012, bar_h=0.030, slot_w=0.13, slot_h=0.035, mass=9.07, empty=1.0)


def basket(name, pos, yaw_deg=0.0, mass=None, mu=0.6):
    """Laundry basket (60 long along its y, 45 wide, 28 tall), a hand-hold slot in each short end just under the rim:
    the bar above the slot (12 mm thick, 30 mm tall) is what the D21 hook goes under. Laundry: a soft mass whose COM is
    0.12 m under the handles (rnd/tip.py BASKET_DROP). Body origin: basket bottom centre."""
    B = BASKET
    m_total = B["mass"] if mass is None else mass
    w, L, W, H = B["wall"], B["L"], B["W"], B["H"]
    g = []
    fr = f'friction="{mu} 0.02 0.002" condim="4" {OBJ}'
    m_shell = B["empty"]
    g.append(f'<geom type="box" size="{W / 2} {L / 2} {w / 2}" pos="0 0 {w / 2}" mass="{m_shell * 0.3}" rgba=".3 .6 .85 1" {fr}/>')
    for sx in (-1, 1):                                                  # long side walls (along y)
        g.append(f'<geom type="box" size="{w / 2} {L / 2} {H / 2}" pos="{sx * (W / 2 - w / 2)} 0 {H / 2}" mass="{m_shell * 0.15}" rgba=".3 .6 .85 1" {fr}/>')
    zt = H - B["bar_h"] - B["slot_h"]                                    # slot bottom
    for sy in (-1, 1):                                                  # end walls with the hand slot
        y = sy * (L / 2 - w / 2)
        g.append(f'<geom type="box" size="{W / 2 - w} {w / 2} {zt / 2}" pos="0 {y} {zt / 2}" mass="{m_shell * 0.08}" rgba=".3 .6 .85 1" {fr}/>')
        side_w = (W - 2 * w - B["slot_w"]) / 2
        for sx in (-1, 1):
            g.append(f'<geom type="box" size="{side_w / 2} {w / 2} {B["slot_h"] / 2}" pos="{sx * (B["slot_w"] / 2 + side_w / 2)} {y} {zt + B["slot_h"] / 2}" '
                     f'mass="0.01" rgba=".3 .6 .85 1" {fr}/>')
        yb = sy * (L / 2 - B["bar_t"] / 2)                               # the bar, flush with the outer face
        g.append(f'<geom name="{name}_bar{"p" if sy > 0 else "m"}" type="box" size="{W / 2 - w} {B["bar_t"] / 2} {B["bar_h"] / 2}" '
                 f'pos="0 {yb} {H - B["bar_h"] / 2}" mass="{m_shell * 0.04}" rgba=".2 .45 .7 1" {fr}/>')
    m_load = m_total - m_shell
    zc = H - 0.015 - 0.12                                               # handles ≈ H − 15 mm; COM 0.12 below
    g.append(f'<geom type="box" size="{W / 2 - 0.03} {L / 2 - 0.03} 0.07" pos="0 0 {zc:.3f}" mass="{m_load:.3f}" rgba=".95 .95 .9 1" contype="0" conaffinity="0"/>')
    return body(name, pos, "".join(g), (0, 0, yaw_deg))


# ------------------------------------------------------------------------------------------------- stick vacuum
VAC = dict(head=(0.10, 0.25, 0.045), m_head=0.7, wand_L=0.62, wand_r=0.016, m_wand=0.3, unit_L=0.26, m_unit=1.6, handle_L=0.12, handle_r=0.015)


def vacuum(name, head_pos, tilt_deg=55.0, yaw_deg=180.0):
    """Stick vacuum: floor head (free body) → neck (pitch + yaw hinges) → wand (Ø32) → handheld unit (motor, bin,
    battery) → handle (Ø30). tilt: wand angle from the floor; yaw 180: the wand leans back toward −x (toward the robot).
    Returns XML; the handle mid-point and the unit's grip point are sites."""
    V = VAC
    hx, hy, hz = V["head"]
    t = math.radians(tilt_deg)
    g_head = (f'<geom name="{name}_head" type="box" size="{hx / 2} {hy / 2} {hz / 2}" pos="0 0 {hz / 2}" mass="{V["m_head"]}" rgba=".25 .25 .28 1" '
              f'friction="0.35 0.01 0.001" condim="4" {OBJ}/>')
    L, Lu = V["wand_L"], V["unit_L"]
    wand = (f'<body name="{name}_neck" pos="0 0 {hz}">'
            f'<joint name="{name}_nyaw" type="hinge" axis="0 0 1" range="-80 80" damping="0.05"/>'
            f'<joint name="{name}_npitch" type="hinge" axis="0 1 0" range="-5 85" damping="0.05"/>'
            f'<body name="{name}_wand" euler="0 {-(90 - tilt_deg)} 0">'
            f'<geom type="capsule" fromto="0 0 0.03 0 0 {L}" size="{V["wand_r"]}" mass="{V["m_wand"]}" rgba=".7 .1 .1 1" {OBJ} friction="0.9 0.02 0.002" condim="6"/>'
            f'<geom name="{name}_unit" type="box" size="0.045 0.04 {Lu / 2}" pos="0.03 0 {L + Lu / 2}" mass="{V["m_unit"]}" rgba=".55 .1 .6 1" {OBJ} friction="0.9 0.02 0.002" condim="6"/>'
            f'<geom name="{name}_grip" type="capsule" fromto="-0.025 0 {L + Lu + 0.005} -0.025 0 {L + Lu + 0.005 + V["handle_L"]}" size="{V["handle_r"]}" mass="0.05" rgba=".15 .15 .15 1" {OBJ} friction="0.9 0.02 0.002" condim="6"/>'
            f'<geom name="{name}_wgrip" type="capsule" fromto="0 0 {L - 0.16} 0 0 {L - 0.02}" size="{V["wand_r"] + 0.001}" mass="0.01" rgba=".15 .15 .15 1" {OBJ} friction="0.9 0.02 0.002" condim="6"/>'
            f'<site name="{name}_handle" pos="-0.025 0 {L + Lu + 0.005 + V["handle_L"] / 2}"/>'
            f'<site name="{name}_wandgrip" pos="0 0 {L - 0.09}"/>'
            f'</body></body>')
    return body(name, head_pos, g_head + wand, (0, 0, yaw_deg))


# ----------------------------------------------------------------------------------------------------- cloth
def towel(name, pos, nx=15, ny=11, spacing=0.035, mass=0.12, rgba=".25 .55 .9 1"):
    """Hand towel 0.49 × 0.35 m (15 × 11 nodes), MuJoCo flex shell with self-collision; ≈ 0.7 kg/m² (terry, ESTIMATE)."""
    return (f'<flexcomp name="{name}" type="grid" count="{nx} {ny} 1" spacing="{spacing} {spacing} {spacing}" pos="{pos[0]} {pos[1]} {pos[2]}" '
            f'radius="0.003" dim="2" mass="{mass}" rgba="{rgba}">'
            f'<contact condim="3" solref="0.01 1" selfcollide="auto" friction="0.9" contype="3" conaffinity="3"/>'
            f'<edge damping="0.002"/><elasticity young="5e3" poisson="0.2" thickness="0.003" damping="0.001"/></flexcomp>')


def tshirt_points(spacing=0.04):
    """Flat T-shirt outline (adult M, laid flat: body 0.52 wide × 0.68 long, short sleeves to 0.80 total width, 0.18
    deep at the shoulder), as grid nodes inside the outline + triangles. x along the body length (hem at x = 0, collar
    at x = 0.68), y across. Front and back are one sheet with the mass of both (simplification)."""
    import numpy as np
    W, Lb, Ws, sl = 0.52, 0.68, 0.80, 0.18
    xs = np.arange(0, Lb + 1e-9, spacing)
    ys = np.arange(-Ws / 2, Ws / 2 + 1e-9, spacing)

    def inside(x, y):
        if abs(y) <= W / 2 + 1e-9:
            return not (x > Lb - 0.05 and abs(y) < 0.09)               # collar notch
        return Lb - sl - 1e-9 <= x <= Lb - 0.02 + 1e-9                  # sleeves
    idx, pts = {}, []
    for i, x in enumerate(xs):
        for j, y in enumerate(ys):
            if inside(x, y):
                idx[(i, j)] = len(pts); pts.append((x, y))
    tris = []
    for (i, j), k in idx.items():
        a, b, c = idx.get((i + 1, j)), idx.get((i, j + 1)), idx.get((i + 1, j + 1))
        if a is not None and c is not None and b is not None:
            tris += [(k, a, c), (k, c, b)]
    return np.array(pts), tris


def tshirt(name, pos, mass=0.30, spacing=0.04, rgba=".9 .3 .3 1"):
    pts, tris = tshirt_points(spacing)
    p = " ".join(f"{x + pos[0]:.4f} {y + pos[1]:.4f} {pos[2]:.4f}" for x, y in pts)
    e = " ".join(f"{a} {b} {c}" for a, b, c in tris)
    return (f'<flexcomp name="{name}" type="direct" point="{p}" element="{e}" radius="0.003" dim="2" mass="{mass}" rgba="{rgba}">'
            f'<contact condim="3" solref="0.01 1" selfcollide="auto" friction="0.9" contype="3" conaffinity="3"/>'
            f'<edge damping="0.002"/><elasticity young="4e3" poisson="0.2" thickness="0.003" damping="0.001"/></flexcomp>'), pts
