"""D37: holder for PaXini's off-the-shelf fingertip sensor (PX-6AX GEN3 DP-S2015-Elite, 52 points, 20 × 15 × 10 mm) in the open
bay of ORCA's touch fingers (2026-12-29). Same bay, envelope and screws as rnd/parts/touch_tip.py; same frame.

The sensor sits on the holder's front face, tip toward the fingertip, held from behind by four M1.4 screws in its own holes (2 mm deep).
Order: screw the sensor to the holder, plug in the cable, then screw the holder into the finger. The sensor shape below is
from the maker's manual and STEP file (not copied into the repo)."""
from __future__ import annotations

from build123d import Align, Box, Cylinder, Part, Plane, Pos, Rot, Vector

from . import touch_tip as tt

MIN = (Align.CENTER, Align.CENTER, Align.MIN)
# sensor in its seat frame: x along the finger from the base end, y across, z out of the back plane (mm)
S = dict(l=20.0, w=15.0, h=10.0, holes=((2.80, 4.90), (13.73, 3.40)), hole_deep=2.0, cable=(-6.0, 1.0, 5.0))
SCREW = dict(d=1.45, head=2.7, under=1.3)            # M1.4 × 3 pan head; 1.3 mm of holder under the head
BITE = 2.5                                                        # ORCA's screws may go this far into the holder, no more: the sensor is right in front
# seat: distance of the sensor's back plane below the bare-pad face (touch_tip face), sensor base end from the board centre, tilt change
SEAT = {"finger": dict(depth=9.7, x0=-0.3, tilt=30.0), "thumb": dict(depth=8.0, x0=-6.5, tilt=4.0)}


def seat(name) -> Plane:
    """Plane at the sensor's back, origin at its base end; x along the finger, z out of the pad."""
    c = SEAT[name]
    pl = tt._plane(dict(tt.TIPS[name], tilt=c["tilt"]), c["depth"])
    return Plane(origin=pl.origin + pl.x_dir * c["x0"], x_dir=pl.x_dir, z_dir=pl.z_dir)


def holder(name) -> Part:
    t, c, pl = tt.TIPS[name], SEAT[name], seat(name)
    p = tt.body(name) - pl * Box(100, 100, 60, align=MIN)
    x0, x1, w = S["cable"]                                          # the plug sits in the sensor's own recess; only its 8 wires pass the holder
    p -= pl * Pos((x0 + x1) / 2, 0, -12) * Box(x1 - x0, w, 13, align=MIN)
    for x, y in S["holes"]:
        for s in (-1, 1):
            p -= pl * Pos(x, s * y, -20) * Cylinder(SCREW["d"] / 2, 21, align=MIN)
            p -= pl * Pos(x, s * y, -20 - SCREW["under"]) * Cylinder(SCREW["head"] / 2, 20, align=MIN)
    for y, x, z, a in t["screws"]:                                                                # ORCA's M1.4 screws
        for s in (-1, 1):
            p -= Pos(x, s * y, z) * Rot(0, -90 - a, 0) * Pos(0, 0, -1) * Cylinder(0.55, 1.0 + BITE, align=MIN)
    return max(p.solids(), key=lambda q: q.volume) if len(p.solids()) > 1 else p


def place(name, sensor: Part) -> Part:
    """The maker's STEP part moved onto the seat: its back plane is tilted 12° in its own YZ plane, tip toward +Y."""
    n, u = Vector(0, -0.20791, 0.97815), Vector(0, 0.97815, 0.20791)          # out of its pad; toward its tip
    base = u * -0.631 + n * -4.382                                            # back plane at the base end
    src = Plane(origin=base, x_dir=u, z_dir=n)
    return seat(name).location * src.location.inverse() * sensor
