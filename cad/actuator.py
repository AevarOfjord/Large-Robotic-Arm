"""Planetary gearboxes that bolt straight onto a 17HS4401.

One recipe, three sizes. Everything is measured along `w` from the motor's
front face: the motor body fills w = -40..0 and the output turns at w = END.

    sun on the motor shaft > planets > carrier with the next sun > planets > output

The ring gear stays still and is part of the housing. Planets turn on needle bearings on 5 mm steel pins.
"""
import math
from dataclasses import dataclass
import cadquery as cq
from shapes import *

S = 0.3        # profile shift: suns +S, planets -S
STAGES = {     # module, sun, planet, ring teeth
    "shoulder 1": (1.0, 12, 42, 96), "shoulder 2": (1.5, 12, 30, 72),
    "base/elbow": (1.25, 12, 18, 48), "wrist tilt": (1.0, 12, 18, 48)}
CAVITY = 14.0  # ring-shaped space for the cable loop, between the cap and the next link


@dataclass(frozen=True)
class Size:
    name: str
    stages: tuple
    width: tuple        # tooth width of each stage's planets
    body_r: float
    bearing: tuple
    spread: float       # gap between the two output bearings
    bolt_r: float       # output bolt circle
    cavity: float

    @property
    def ratio(self):
        r = 1
        for m, s, p, g in self.stages:
            r *= 1 + g / s
        return r

    def z(self):
        """Key heights along w."""
        out, w = [], 7.0
        for i, h in enumerate(self.width):
            last = i == len(self.width) - 1
            t = (10.0 if self.name == "large" else 8.0) if last else 5.0
            out.append((w, w + h, w + h + 0.5, w + h + 0.5 + t))   # planet, planet top, carrier
            w += h + 0.5 + t + 0.5
        top = out[-1][3]
        b1 = top + 1.0
        b2 = b1 + self.bearing[2] + self.spread
        face = b2 + self.bearing[2] + 3
        return out, b1, b2, face, face + self.cavity


LARGE = Size("large", (STAGES["shoulder 1"], STAGES["shoulder 2"]), (10, 21), 62.0, B10, 6, 17.0, CAVITY)
MEDIUM = Size("medium", (STAGES["base/elbow"],) * 2, (10, 19), 40.0, B10, 5, 17.0, CAVITY)
SMALL = Size("small", (STAGES["wrist tilt"],), (12,), 31.0, B06, 3, 9.5, 11.0)
FLANGE_T = 5.0
KEY_TURN = 16.0


def dist(st):
    return st[0] * (st[1] + st[2]) / 2


def face(size):
    return size.z()[3]


def end(size):
    return size.z()[4]


def body(size):
    """Housing with the ring gears cut in. The motor bolts underneath."""
    zs, b1, b2, fc, _ = size.z()
    top = body_top(size)
    big = size.body_r
    if size is LARGE:       # narrow first stage, then a 45 degree flare
        s = cyl(108, 0, 11).union(cq.Workplane("XY", origin=(0, 0, 11)).circle(54).workplane(offset=8).circle(big).loft())
        s = s.union(cyl(2 * big, 19, top))
    else:
        s = cyl(2 * big, 0, top)
    last = zs[-1][0] - 0.75
    m, sn, p, r = size.stages[-1]
    root = m * r / 2 + m * 1.2
    s = s.cut(ring_teeth_cut(r, p, m, -S, last if len(zs) > 1 else 6, zs[-1][1] + 0.6))
    s = s.cut(cyl(2 * root, zs[-1][1] + 0.5, top))
    if len(zs) > 1:
        m1, _, p1, r1 = size.stages[0]
        s = s.cut(ring_teeth_cut(r1, p1, m1, -S, 6, last + 0.01))
    s = s.cut(cyl(22.6, 0, 6))
    for dx in (-15.5, 15.5):
        for dy in (-15.5, 15.5):
            if size is SMALL:
                # The heads cannot pass the ring teeth. The motor comes with its screws in, goes through
                # the round ends of these slots and turns by KEY_TURN; then the screws are tightened.
                a = math.degrees(math.atan2(dy, dx))
                r = math.hypot(dx, dy)
                s = s.cut(cyl(M3, 0, 6, (dx, dy))).cut(cyl(6.2, 2.8, 6, (dx, dy)))
                s = s.cut(cyl(6.2, 0, 6, polar(r, a + KEY_TURN))).cut(sector(r - M3 / 2, r + M3 / 2, a, a + KEY_TURN, 0, 6))
                s = s.cut(sector(r - 3.1, r + 3.1, a, a + KEY_TURN, 2.8, 6))
            else:
                s = s.cut(cyl(M3, 0, 6, (dx, dy))).cut(cyl(6.2, 2.8, 6, (dx, dy)))
    for q in body_screws(size):
        s = s.cut(cyl(TAP3, top - 14, top, q))
    return s


def body_top(size):
    """The shoulder housing is wide enough to swallow the bearing barrel; the others sit under it."""
    return face(size) - FLANGE_T if size is LARGE else size.z()[1] - 0.3


def body_screws(size):
    if size is LARGE:
        # the lowest place belongs to the cable trough, so two screws stand either side of it
        return [polar(size.body_r - 3, a) for a in (30, 90, 150, 210, 250.5, 289.5, 330)]
    return ring((size.body_r + size.bearing[1] / 2) / 2 + (0.15 if size is MEDIUM else 0), 6, 30)


def sun(size):
    """Pushed onto the motor shaft with a drop of threadlocker; it cannot walk off once closed."""
    m, sn, _, _ = size.stages[0]
    a, b = size.z()[0][0][:2]
    bore = cyl(SHAFT, a - 1, b + 1).cut(box((SHAFT_FLAT, 9), (-9, 9), (a - 2, b + 2)))
    return teeth(sn, m, S, a - 0.4, b, SHAFT - 1.2).cut(bore)


def tooth_radii(z, m, shift):
    r = [math.hypot(*p) for p in gear(z, m, shift, THIN).exterior.coords]
    return min(r), max(r)


def cone(r0, r1, z0, h):
    return cq.Workplane("XY", origin=(0, 0, z0)).circle(r0).workplane(offset=h).circle(r1).loft()


HUB = 1.5


def planet(size, stage, fit=FIT):
    m, _, p, _ = size.stages[stage]
    a, b = size.z()[0][stage][:2]
    thin, bore = FITS[fit], NEEDLE_PRESS
    holes = [(9, *q) for q in ring(m * p * 0.29, 5)] if m * p > 30 else []
    if stage == 0:
        s = teeth(p, m, -S, a, b, bore, holes, thin)
    else:       # stands on a short hub, so that its teeth pass above the flare of the gear below
        s = teeth(p, m, -S, a + HUB, b, bore, holes, thin).union(cyl(bore + 4, a, a + HUB + 0.1).cut(cyl(bore, a, a + 2)))
    # bevels lead the bearing in and swallow the wide first layer
    return s.cut(cone(bore / 2 + 0.4, bore / 2, a, 0.4)).cut(cone(bore / 2, bore / 2 + 0.4, b - 0.4, 0.4))


def needles(size, stage):
    """Heights of the lower ends of the needle bearings in a planet: one in the middle, or two level with its top."""
    a, b = size.z()[0][stage][:2]
    l = NEEDLE[2]
    return [(a + b - l) / 2] if b - a < 2 * l else [b - 2 * l, b - l]


def needle(z=0.0):
    return cyl(NEEDLE[1] - 0.06, z, z + NEEDLE[2] - 0.1).cut(cyl(NEEDLE[0] + 0.02, z - 1, z + NEEDLE[2] + 1))


def play(size, fit=FIT):
    """Free turn at the output in degrees, both ways together, with the motor held.

    A planet leans on the sun one way and on the ring the other, so the gaps at both meshes add up to one
    full gap. The slack of its bearing comes on top. Earlier stages count less by the ratio after them.
    """
    slack = 2 * THIN + 2 * FITS[fit] + NEEDLE_SLACK
    out = 0
    for st in size.stages:
        out = out / (1 + st[3] / st[1]) + math.degrees(slack / dist(st))
    return out


def gear_test():
    """One real gear stage with a set of planets in each fit. A planet has as many dots as its fit number.

    The same three needle bearings move from set to set, so the holes for them are a hand fit here.
    """
    m, sn, p, r = STAGES["base/elbow"]
    c = dist(STAGES["base/elbow"])
    out = [cyl(78, 0, 10).cut(ring_teeth_cut(r, p, m, -S, -1, 11)).translate((-40, 42, 0))]
    plate = cyl(72, 0, 8)                      # stands in for the carrier; pins tap out again from below
    for q in [(0, 0), *ring(c, 3)]:
        plate = plate.cut(cyl(PIN_PRESS, -1, 9, q))
    out.append(plate.translate((40, 42, 0)))
    sun = cyl(24, 0, 5).cut(box((10.5, 13), (-1, 1), (-1, 6))).union(teeth(sn, m, S, 4.9, 15.5, 1.0)).cut(cyl(5.1, 1.5, 16))
    out.append(sun.translate((-40, 42, 0)))
    for f, thin in FITS.items():
        dots = [(1.6, *polar(6.6, 90 - 40 * i)) for i in range(f)]
        for k in range(3):
            out.append(teeth(p, m, -S, 0, 10, NEEDLE[1], dots, thin).translate((28 * f - 70, -14 - 28 * k, 0)))
    s = out[0]
    for o in out[1:]:
        s = s.add(o)
    return cq.Workplane(obj=cq.Compound.makeCompound([x for x in s.vals()]))


def carrier(size, stage):
    """First-stage carriers float and carry the next sun; the last one is the output shaft."""
    zs, b1, b2, fc, e = size.z()
    st = size.stages[stage]
    c = dist(st)
    _, top, c0, c1 = zs[stage]
    last = stage == len(zs) - 1
    s = cyl(2 * (c + (6.2 if size is SMALL else 8)), c0, c1)
    if last:
        bore = size.bearing[0]
        s = s.union(cyl(bore + 5, c1, b1)).union(cyl(bore + FIT_JOURNAL, c1, e))
        ins, n = (INSERT4, 6) if bore == 50 else (INSERT3, 4)
        for q in ring(size.bolt_r, n, OUT_START):
            s = s.cut(cyl(ins, e - 10, e, q))
        if bore == 50:
            s = s.cut(cyl(21, c0, e))            # hollow to save weight out on the arm
            for q in ring(size.bolt_r, 2, OUT_START + 30):
                s = s.cut(cyl(PIN_PRESS, e - 11, e, q))
    else:
        m, sn, p, r = size.stages[stage + 1]
        # The teeth start on a 45 degree bevel above a round neck. Fused straight to the disc they peel off it.
        lo, hi = tooth_radii(sn, m, S)
        top = zs[stage + 1][1]
        trim = cone(lo, hi + 0.1, c1 + 2.0, hi + 0.1 - lo).union(cyl(2 * hi + 1, c1 + 2.0 + hi + 0.1 - lo, top))
        s = s.union(teeth(sn, m, S, c1 + 2.0, top, 0.8).intersect(trim)).union(cyl(2 * lo, c1 - 0.05, c1 + 3.5))
        s = s.union(cone(lo + 2.2, lo + 0.7, c1 - 0.02, 0.7)).union(cone(lo + 0.7, lo, c1 + 0.67, 1.2))
    for q in ring(c, 3):
        s = s.cut(cyl(PIN_PRESS, c0 - 1, c1, q))
    return s if last and len(zs) > 1 else s.cut(cyl(6.0, c0 - 1, 25))      # room for the end of the motor shaft


OUT_START = 30


PIN_L = {"large": (15, 30), "medium": (15, 25), "small": (20,)}       # standard dowel lengths, pushed right home


def pins(size, stage):
    """5 mm steel dowels: length is planet width plus carrier thickness."""
    a, b, c0, c1 = size.z()[0][stage]
    return [cyl(5, max(a, c1 - 0.1 - PIN_L[size.name][stage]), c1 - 0.1, q) for q in ring(dist(size.stages[stage]), 3)]


def seat(size):
    """Height of the screw heads in a cap. Something sits on top of the two smaller caps, so their heads go below the face."""
    return face(size) - (2.8 if size is LARGE else 3.2)


def cap(size, r_flange, outline=None, screws=(), flush=False):
    """Closes the gearbox and holds both output bearings. The rim screws to the outer shell."""
    zs, b1, b2, fc, _ = size.z()
    f0 = fc - FLANGE_T
    od = size.bearing[1]
    s = outline if outline is not None else cyl(2 * r_flange, f0, fc)
    s = s.union(cyl(od + 24 if size is LARGE else 2 * size.body_r, b1 - 0.3, fc))
    s = s.cut(cyl(od + FIT_BEARING, b1 - 1, fc - 3)).cut(cyl(size.bearing[0] + 8, b1 - 1, fc))
    for q in body_screws(size):
        s = s.cut(cyl(M3, b1 - 1, fc, q)).cut(cyl(6.2, seat(size), fc, q))
    for q in screws:
        if flush:                   # these stay in sight, so they are countersunk
            s = s.cut(csk(q, fc, f0 - 1))
        else:
            s = s.cut(cyl(M3, f0, fc, q)).cut(cyl(5.8, fc - (3.2 if size is SMALL else 2.8), fc, q))
    return s


def bearing_spacer(size):
    od = size.bearing[1]
    return cyl(od - 0.3, 0, size.spread).cut(cyl(od - 6, 0, size.spread))


def journal_sleeve(size):
    """Sits between the outer bearing and the next link so the output bolts preload the bearings."""
    _, _, b2, _, e = size.z()
    b = size.bearing[0]
    return cyl(b + 5, 0, e - b2 - size.bearing[2]).cut(cyl(b + 0.3, 0, 40))


def assembled(size, prefix="", turn=0.0, plug=0.0):
    """Printed parts in place, w axis up. Planets are spun so that the teeth mesh.

    `turn` is how far the output has turned; every gear in front of it turns along.
    `plug` is the way the motor's connector points.
    """
    th = [turn]                     # angle of each carrier, last stage first
    for m, sn, pl, rg in size.stages[:0:-1]:
        th.insert(0, th[0] * (1 + rg / sn))
    sun_turn = th[0] * (1 + size.stages[0][3] / size.stages[0][1])
    spin = lambda s, a: s.rotate((0, 0, 0), (0, 0, 1), a % 360) if a % 360 else s
    zs, b1, b2, fc, e = size.z()
    p = {f"{prefix}sun": spin(sun(size), sun_turn), f"{prefix}body": body(size)}
    for i, st in enumerate(size.stages):
        m, sn, pl, rg = st
        for k in range(3):
            a = 120 * k + th[i]
            g = planet(size, i).rotate((0, 0, 0), (0, 0, 1), 180 / pl + a - a * rg / pl)
            x, y = polar(dist(st), a)
            p[f"{prefix}planet{i+1}_{k}"] = g.translate((x, y, 0))
            for j, z in enumerate(needles(size, i), 1):
                p[f"{prefix}planet{i+1}_{k}_needle{j}"] = needle(z).translate((x, y, 0))
            p[f"{prefix}pin{i+1}_{k}"] = spin(pins(size, i)[k], th[i])
        p[f"{prefix}carrier{i+1}"] = carrier(size, i) if i == len(size.stages) - 1 else spin(carrier(size, i), th[i])
    p[f"{prefix}bearing_a"] = _bearing(size.bearing, b1)
    p[f"{prefix}bearing_b"] = _bearing(size.bearing, b2)
    p[f"{prefix}spacer"] = bearing_spacer(size).translate((0, 0, b1 + size.bearing[2]))
    p[f"{prefix}sleeve"] = journal_sleeve(size).translate((0, 0, b2 + size.bearing[2]))
    p[f"{prefix}motor"] = spin(motor(sun_turn - plug), plug)
    return p


def _bearing(b, z):
    return cyl(b[1] - 0.02, z, z + b[2]).cut(cyl(b[0], z, z + b[2]))


def motor(shaft=0.0):
    """17HS4401. `shaft` turns the shaft and its flat."""
    s = cq.Workplane("XY", origin=(0, 0, -40)).rect(MOT, MOT).extrude(40).edges("|Z").chamfer(4)
    for x in (-15.5, 15.5):
        for y in (-15.5, 15.5):
            s = s.cut(cyl(2.6, -4.5, 1, (x, y)))
    sh = cyl(5, 0, 24).cut(box((2, 9), (-9, 9), (4, 30))).rotate((0, 0, 0), (0, 0, 1), shaft)
    s = s.union(cyl(22, 0, 2)).union(sh)
    return s.union(box((21, 28.5), (-8, 8), (-39, -29)))     # connector


if __name__ == "__main__":
    for s in (LARGE, MEDIUM, SMALL):
        zs, b1, b2, fc, e = s.z()
        print(f"{s.name}: {s.ratio:g}:1, {2*s.body_r:g} mm across, face {fc:g}, output {e:g}, play by fit "
              + ", ".join(f"{f}: {play(s, f):.2f}" for f in FITS) + " degrees")
