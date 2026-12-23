"""Shoulder joint: 42:1 two-stage gearbox driven by one 17HS4401.

Axes run along Z. The joint axis is at (0, 0); Z = 0 is the inner face of plate A.
Run `python cad/shoulder.py` to write STL and STEP files.
"""
import math
from pathlib import Path
import cadquery as cq
from gears import gear

# ---- gearing ----
M1, Z1, Z2 = 1.25, 12, 72
M2, Z3, Z4 = 2.0, 13, 91
SHIFT, THIN = 0.3, 0.06
C1, C2 = M1 * (Z1 + Z2) / 2, M2 * (Z3 + Z4) / 2   # 52.5, 104
RATIO = Z2 / Z1 * Z4 / Z3
MID = (0, -C2)
MOTOR = (C1, -C2)
# ---- stack along Z ----
GAP = 60.0          # between the plates
T = 10.0            # plate thickness
G1 = (1.7, 11.7)    # stage 1 teeth; an M8 washer fills the first 1.6
G2 = (13.5, 33.5)   # stage 2 teeth
LINK = (33.5, 57.5)
# ---- hardware and fits (hole diameters, tuned with the fit coupon) ----
B_OD, B_W = 22.0, 7.0   # 608 bearing
B_FIT = 0.10
M8, M4, M3 = 8.4, 4.4, 3.4
NUT4, NUT4_H = 7.3, 3.5
NUT3, NUT3_H = 5.8, 2.7
FLOOR = -156.0      # top of base plate
BRACES = [(-75, -95), (86, -82)]
FEET = [-70, 5, 80]
BC = 30.0           # gear to link bolt circle radius


def solid(poly, z0, z1):
    return cq.Workplane("XY", origin=(0, 0, z0)).polyline(
        list(poly.exterior.coords)[:-1]).close().extrude(z1 - z0)


def cyl(d, z0, z1, at=(0, 0)):
    return cq.Workplane("XY", origin=(at[0], at[1], z0)).circle(d / 2).extrude(z1 - z0)


def hexa(af, z0, z1, at=(0, 0)):
    return cq.Workplane("XY", origin=(at[0], at[1], z0)).polygon(
        6, af / math.cos(math.pi / 6)).extrude(z1 - z0)


def ring(r, n, start=0):
    return [(r * math.cos(math.radians(start + 360 / n * i)),
             r * math.sin(math.radians(start + 360 / n * i))) for i in range(n)]


def motor_pinion():
    """Local origin on the motor shaft. D bore plus M3 screw and trapped nut."""
    s = solid(gear(Z1, M1, SHIFT, THIN), 1, 12).union(cyl(18, 12, 19))
    bore = cyl(5.15, 0, 20).cut(cq.Workplane("XY").box(10, 10, 60).translate((2.1 + 5, 0, 0)))
    s = s.cut(bore)
    s = s.cut(cq.Workplane("YZ", origin=(0, 0, 15.5)).circle(1.7).extrude(12))
    # nut drops in from the free end
    return s.cut(cq.Workplane("XY").box(NUT3_H, NUT3, 5.5).translate((5.2, 0, 16.5)))


def mid_gear():
    """72T gear and 13T pinion in one piece, clamped between two 608s by an M8x90."""
    s = solid(gear(Z2, M1, -SHIFT, THIN), *G1)
    s = s.union(solid(gear(Z3, M2, SHIFT, THIN), 11.7, 34.5))
    s = s.union(cyl(14, 34.5, 59.8))
    for p in ring(29, 6):
        s = s.cut(cyl(19, 0, 12, p))
    return s.cut(cyl(M8, 0, 60))


def output_gear():
    s = solid(gear(Z4, M2, -SHIFT, THIN), *G2)
    for p in ring(62, 8, 22.5):
        s = s.cut(cyl(34, 0, 40, p))
    s = s.cut(cyl(B_OD + B_FIT, G2[0], G2[0] + B_W)).cut(cyl(18, 0, 40))
    for p in ring(BC, 6):
        s = s.cut(cyl(M4, 0, 40, p)).cut(cyl(8, G2[0], G2[0] + 8, p))
    return s


LEVER_HOLES = (100, 180)


def test_lever():
    z0, z1 = LINK
    h = z1 - z0
    s = cyl(76, z0, z1)
    arm = cq.Workplane("XY", origin=(0, 0, z0)).polyline(
        [(0, -36), (180, -13), (180, 13), (0, 36)]).close().extrude(h)
    s = s.union(arm).union(cyl(26, z0, z1, (180, 0)))
    s = s.cut(cq.Workplane("XY", origin=(0, 0, z0)).polyline(
        [(48, -20), (84, -15), (84, 15), (48, 20)]).close().extrude(h))
    s = s.cut(cq.Workplane("XY", origin=(0, 0, z0)).polyline(
        [(116, -11), (162, -6), (162, 6), (116, 11)]).close().extrude(h))
    s = s.cut(cyl(B_OD + B_FIT, z1 - B_W, z1)).cut(cyl(18, z0, z1))
    for p in ring(BC, 6):
        s = s.cut(cyl(M4, z0, z1, p)).cut(hexa(NUT4, z1 - 5, z1, p))
    for x in LEVER_HOLES:
        s = s.cut(cyl(M8, z0, z1, (x, 0)))
    return s


def _plate(z0):
    s = cq.Workplane("XY", origin=(0, 0, z0)).polyline(
        [(-90, FLOOR), (100, FLOOR), (100, -66), (24, 14), (-24, 14), (-90, -80)]
    ).close().extrude(T).union(cyl(56, z0, z0 + T))
    s = s.cut(cyl(M8, z0, z0 + T))
    for b in BRACES:
        for dy in (-7, 7):
            s = s.cut(cyl(M4, z0, z0 + T, (b[0], b[1] + dy)))
    for x in FEET:   # M4x25 up through the base into a trapped nut
        s = s.cut(cq.Workplane("XZ", origin=(x, FLOOR, z0 + T / 2)).circle(M4 / 2).extrude(-22))
        s = s.cut(cq.Workplane("XY").box(NUT4, NUT4_H, T).translate((x, FLOOR + 13, z0 + T / 2)))
    return s


def plate_a():
    s = _plate(-T)
    s = s.cut(cyl(B_OD + B_FIT, -B_W, 0, MID)).cut(cyl(18.5, -T, 0, MID))
    mx, my = MOTOR
    s = s.cut(cq.Workplane("XY", origin=(mx, my, -T)).rect(42.8, 42.8).extrude(4))
    s = s.cut(cyl(22.6, -T, 0, MOTOR))
    for dx in (-15.5, 15.5):
        for dy in (-15.5, 15.5):
            at = (mx + dx, my + dy)   # M3x6, heads sunk so the gear clears them
            s = s.cut(cyl(M3, -T, 0, at)).cut(cyl(6.2, -3.3, 0, at))
    return s


def plate_b():
    s = _plate(GAP)
    return s.cut(cyl(B_OD + B_FIT, GAP, GAP + B_W, MID)).cut(cyl(18.5, GAP, GAP + T, MID))


def brace(at=(0, 0)):
    s = cq.Workplane("XY").box(20, 28, GAP, centered=(True, True, False))
    for dy in (-7, 7):
        for z, cz in ((0, 8), (GAP - 18, GAP - 8)):
            s = s.cut(cyl(M4, z, z + 18, (0, dy)))
            s = s.cut(cq.Workplane("XY").box(20, NUT4, NUT4_H).translate((5, dy, cz)))
    return s.translate((at[0], at[1], 0))


def base():
    s = cq.Workplane("XZ", origin=(5, FLOOR, GAP / 2)).rect(200, 140).extrude(10)
    for x in FEET:
        for z in (-T / 2, GAP + T / 2):
            s = s.cut(cq.Workplane("XZ", origin=(x, FLOOR, z)).circle(M4 / 2).extrude(10))
            s = s.cut(cq.Workplane("XZ", origin=(x, FLOOR - 5, z)).circle(4.2).extrude(5))
    for x in (-85, 95):
        for z in (-32, GAP + 32):
            s = s.cut(cq.Workplane("XZ", origin=(x, FLOOR, z)).circle(2.75).extrude(10))
    return s


def spacer(z0, z1):
    return cyl(12, z0, z1).cut(cyl(M8, z0, z1))


SPACERS = {"spacer_a": (0, G2[0]), "spacer_mid": (G2[0] + B_W, LINK[1] - B_W),
           "spacer_b": (LINK[1], GAP)}


def fit_coupon():
    """608 pocket, M8 hole, M4 nut trap and motor-shaft D bore on one small tile."""
    s = cq.Workplane("XY").box(64, 32, 10, centered=(False, True, False))
    s = s.cut(cyl(B_OD + B_FIT, 3, 10, (15, 0))).cut(cyl(18.5, 0, 10, (15, 0)))
    s = s.cut(cyl(M8, 0, 10, (36, 0))).cut(cyl(M4, 0, 10, (36, 11)))
    s = s.cut(hexa(NUT4, 6, 10, (52, 8)).union(cyl(M4, 0, 10, (52, 8))))
    d = cyl(5.15, 0, 10).cut(cq.Workplane("XY").box(10, 10, 60).translate((7.1, 0, 0)))
    return s.cut(d.translate((52, -8, 0)))


def parts():
    """Every printed part, in its assembled position."""
    p = {"motor_pinion": motor_pinion().rotate((0, 0, 0), (0, 0, 1), PIN_DEG).translate((*MOTOR, 0)),
         "mid_gear": mid_gear().rotate((0, 0, 0), (0, 0, 1), MID_DEG).translate((*MID, 0)),
         "output_gear": output_gear().rotate((0, 0, 0), (0, 0, 1), OUT_DEG),
         "test_lever": test_lever(), "plate_a": plate_a(), "plate_b": plate_b(),
         "brace_1": brace(BRACES[0]), "brace_2": brace(BRACES[1]), "base": base()}
    p.update({k: spacer(*v) for k, v in SPACERS.items()})
    return p


# Rotations that put a tooth of one gear into a space of the next.
# gear() has a space at angle 0; the stage pairs meet along -Y and +X.
OUT_DEG = 0.0       # fixed so its six bolt holes line up with the lever


def phase(z_drive, deg_drive, z_driven, direction):
    """Angle for the driven gear so it meshes; direction = driver->driven, degrees."""
    # driver has a space at deg_drive + k*360/z; find its offset from the contact line
    pd, pn = 360 / z_drive, 360 / z_driven
    off = ((direction - deg_drive) / pd) % 1          # fraction of a pitch past a space
    return direction + 180 + pn / 2 + off * pn


MID_DEG = phase(Z4, OUT_DEG, Z3, -90) % (360 / Z3)
PIN_DEG = phase(Z2, MID_DEG, Z1, 0) % 360


def printable():
    out = {}
    src = {"motor_pinion": motor_pinion(), "mid_gear": mid_gear(), "output_gear": output_gear(),
           "test_lever": test_lever(), "plate_a": plate_a(), "plate_b": plate_b(),
           "brace_x2": brace(), "base": base(), "fit_coupon": fit_coupon()}
    src.update({k: spacer(*v) for k, v in SPACERS.items()})
    for n, s in src.items():
        r = {"plate_a": (1, 0, 0, 180), "plate_b": (1, 0, 0, 180), "output_gear": (1, 0, 0, 180),
             "base": (1, 0, 0, 90), "brace_x2": (0, 1, 0, -90)}.get(n)
        if r:
            s = s.rotate((0, 0, 0), r[:3], r[3])
        b = s.val().BoundingBox()
        out[n] = s.translate((-(b.xmin + b.xmax) / 2, -(b.ymin + b.ymax) / 2, -b.zmin))
    return out


if __name__ == "__main__":
    root = Path(__file__).parent.parent
    (root / "stl").mkdir(exist_ok=True)
    (root / "step").mkdir(exist_ok=True)
    for n, s in printable().items():
        cq.exporters.export(s, str(root / "stl" / f"{n}.stl"), tolerance=0.02, angularTolerance=0.1)
    a = cq.Assembly()
    for n, s in parts().items():
        a.add(s, name=n)
    a.export(str(root / "step" / "shoulder_assembly.step"))
    print(f"ratio {RATIO:g}:1, centres {C1} and {C2} mm")
