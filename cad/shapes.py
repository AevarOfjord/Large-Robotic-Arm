"""Small modelling helpers and the fits that every part shares."""
import math
import cadquery as cq
from gears import gear, ring_gear

# ---- fits to tune with the coupon (diameters unless noted) ----
FIT_BEARING = 0.10      # added to every bearing pocket
FIT_JOURNAL = -0.05     # added to every printed journal inside a bearing
SHAFT = 5.10            # motor shaft bore, a push fit
SHAFT_FLAT = 2.05       # flat distance from the shaft centre
PIN_PRESS = 4.95        # planet pin hole in the carrier
M3, M4 = 3.4, 4.4       # clearance holes
TAP3 = 2.7              # M3 screw cutting its own thread in plastic
INSERT3, INSERT4 = 4.1, 5.6   # brass heat-set inserts
NUT3, NUT3H = 5.8, 2.6
THIN = 0.04             # taken off each tooth flank of every gear except the planets

# Every planet turns on HK0509 needle bearings, which roll on the hardened 5 mm pins.
NEEDLE = (5, 9, 9)      # bore, outside, length
NEEDLE_PRESS = 8.95     # hole for the bearing in the planet
NEEDLE_SLACK = 0.015    # bearing on pin, from the usual tolerances (5.010-5.028 on 5.004-5.012)

# Planets touch both the sun and the ring, so they alone set the play in a gearbox. They come in four fits,
# tightest first: what is taken off each planet tooth flank. gear_test shows which one a printer can do.
FITS = {1: -0.02, 2: 0.0, 3: 0.02, 4: 0.04}
FIT = 2                 # the fit used in the model

B10, B06 = (50, 65, 7), (30, 42, 7)     # 6810 and 6806 bearings
MOT = 42.3


def cyl(d, z0, z1, at=(0, 0)):
    return cq.Workplane("XY", origin=(at[0], at[1], z0)).circle(d / 2).extrude(z1 - z0)


def ycyl(d, y0, y1, xz=(0, 0)):
    return cq.Workplane("XZ", origin=(xz[0], y1, xz[1])).circle(d / 2).extrude(y1 - y0)


def xcyl(d, x0, x1, yz=(0, 0)):
    return cq.Workplane("YZ", origin=(x0, yz[0], yz[1])).circle(d / 2).extrude(x1 - x0)


def box(x, y, z):
    return cq.Workplane("XY").box(x[1] - x[0], y[1] - y[0], z[1] - z[0], centered=False
                                  ).translate((x[0], y[0], z[0]))


def csk(p, z_top, z_tip, depth=20):
    """Clearance hole for a countersunk M3 whose head ends flush at z_top. Opens towards larger z."""
    c = cq.Workplane("XY", origin=(*p, z_top - 1.9)).circle(1.7).workplane(offset=2.05).circle(3.2).loft()
    return cyl(M3, z_tip, z_top - 1.8, p).union(c).union(cyl(6.4, z_top + 0.15, z_top + depth, p))


def slot(l, w, t0, t1):
    """Vent slot with round ends, along x, centred, from z = t0 to t1."""
    return cq.Workplane("XY", origin=(0, 0, t0)).slot2D(l, w).extrude(t1 - t0)


def hexa(af, z0, z1, at=(0, 0), turn=0):
    h = cq.Workplane("XY").polygon(6, af / math.cos(math.pi / 6)).extrude(z1 - z0)
    return h.rotate((0, 0, 0), (0, 0, 1), turn).translate((at[0], at[1], z0))


def ring(r, n, start=0.0):
    return [(r * math.cos(math.radians(start + 360 / n * i)),
             r * math.sin(math.radians(start + 360 / n * i))) for i in range(n)]


def capsule(r0, r1, length, z0, z1):
    """Two circles joined by tangents: the arm's side profile."""
    if r0 == r1 and length == 0:
        return cyl(2 * r0, z0, z1)
    s = (r0 - r1) / length
    c = math.sqrt(1 - s * s)
    return (cq.Workplane("XY", origin=(0, 0, z0))
            .moveTo(r0 * s, r0 * c).lineTo(length + r1 * s, r1 * c)
            .threePointArc((length + r1, 0), (length + r1 * s, -r1 * c))
            .lineTo(r0 * s, -r0 * c).threePointArc((-r0, 0), (r0 * s, r0 * c))
            .close().extrude(z1 - z0))


def teeth(z, m, shift, z0, z1, bore, holes=(), thin=THIN):
    """Gear ring with round holes; built in one extrusion because booleans on teeth are slow."""
    pts = [cq.Vector(x, y, z0) for x, y in gear(z, m, shift, thin).exterior.coords[:-1]]
    outer = cq.Wire.makePolygon(pts, close=True)
    inner = [cq.Wire.makeCircle(d / 2, cq.Vector(x, y, z0), cq.Vector(0, 0, 1))
             for d, x, y in [(bore, 0, 0), *holes]]
    return cq.Workplane(obj=cq.Solid.extrudeLinear(outer, inner, cq.Vector(0, 0, z1 - z0)))


def ring_teeth_cut(z, p, m, shift, z0, z1):
    """Solid to subtract from a housing to leave an internal gear."""
    pts = [cq.Vector(x, y, z0) for x, y in ring_gear(z, p, m, shift, THIN).exterior.coords[:-1]]
    return cq.Workplane(obj=cq.Solid.extrudeLinear(cq.Wire.makePolygon(pts, close=True), [], cq.Vector(0, 0, z1 - z0)))


def pocket(b, z0, z1, at=(0, 0)):
    return cyl(b[1] + FIT_BEARING, z0, z1, at)


def chamfer(s, sel, d):
    return s.faces(sel).edges().chamfer(d)


def polar(r, a):
    return (r * math.cos(math.radians(a)), r * math.sin(math.radians(a)))


def sector(r0, r1, a0, a1, z0, z1):
    """Block between two radii and two angles (degrees)."""
    n = max(2, int((a1 - a0) / 6) + 1)
    an = [a0 + (a1 - a0) * i / n for i in range(n + 1)]
    pts = [polar(r1, a) for a in an] + [polar(r0, a) for a in reversed(an)]
    return cq.Workplane("XY", origin=(0, 0, z0)).polyline(pts).close().extrude(z1 - z0)


def capsule_points(r0, r1, length, inset, spec):
    """Points inside a capsule's edge. spec: ("a"|"b", angle) at an end, ("t"|"u", x) along top or bottom."""
    out = []
    s = (r0 - r1) / length
    c = math.sqrt(1 - s * s)
    for k, v in spec:
        if k == "a":
            out.append(polar(r0 - inset, v))
        elif k == "b":
            x, y = polar(r1 - inset, v)
            out.append((length + x, y))
        else:
            r = r0 + (r1 - r0) * v / length - inset
            out.append((v + r * s, (1 if k == "t" else -1) * r * c))
    return out
