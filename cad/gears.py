"""Spur gear outlines, cut by simulating a rack so the roots clear properly."""
import math
from functools import lru_cache
import numpy as np
from shapely import affinity
from shapely.geometry import Point, Polygon
from shapely.ops import unary_union

PA = math.radians(20)


@lru_cache(None)
def gear(teeth, module, shift=0.0, thin=0.0, extra=0.0):
    """Outline with a tooth space centred on +X.

    shift: profile shift coefficient. thin: mm removed from each tooth flank
    (measured along the pitch line) to give backlash. extra: added tip height,
    in modules, used only for the cutter that shapes ring gears.
    """
    m, z = module, teeth
    rp = m * z / 2
    ra = rp + m * (1 + shift + extra)
    ded = 1.25 * m
    pitch = 2 * math.pi / z
    sector = Polygon([(0, 0)] + [
        (ra * math.cos(a), ra * math.sin(a))
        for a in np.linspace(-pitch / 2, pitch / 2, 25)])
    # Rack tooth in the space at angle 0: reference line at x = rp + shift*m
    ref = rp + shift * m
    half = math.pi * m / 4 + thin
    top, bot = 2.0 * m, ded
    t = math.tan(PA)
    rack = Polygon([(ref + top, half + top * t), (ref - bot, half - bot * t),
                    (ref - bot, -half + bot * t), (ref + top, -half - top * t)])
    cuts = []
    span = 2.6 * m / math.sin(PA) / rp + pitch
    for a in np.linspace(-span, span, 361):
        cuts.append(affinity.rotate(affinity.translate(rack, 0, rp * a), -a,
                                    origin=(0, 0), use_radians=True))
    space = unary_union(cuts)
    one = sector.difference(space)
    if one.geom_type != "Polygon":
        one = max(one.geoms, key=lambda g: g.area)
    one = one.buffer(1e-4)
    full = unary_union([affinity.rotate(one, i * pitch, origin=(0, 0), use_radians=True)
                        for i in range(z)])
    full = Polygon(full.exterior)
    return full.simplify(0.008)


def place(poly, deg, x=0, y=0):
    return affinity.translate(affinity.rotate(poly, deg, origin=(0, 0)), x, y)


@lru_cache(None)
def ring_gear(teeth, planet, module, shift, thin):
    """Hole of an internal gear, shaped by rolling a slightly fat planet inside it.

    The hole has a tooth space centred on +X. shift is the planet's shift.
    """
    m = module
    c = m * (teeth - planet) / 2
    cutter = gear(planet, m, shift, -thin, 0.22)
    pn, pr = 2 * math.pi / planet, 2 * math.pi / teeth
    cutter = affinity.rotate(cutter, math.degrees(pn / 2), origin=(0, 0))   # tooth on +X
    cuts = []
    for a in np.linspace(-3 * pr, 3 * pr, 241):
        # planet centre at orbit angle a, rolling on the fixed ring
        spin = a - a * teeth / planet
        g = affinity.rotate(cutter, spin, origin=(0, 0), use_radians=True)
        cuts.append(affinity.translate(g, c * math.cos(a), c * math.sin(a)))
    swept = unary_union(cuts)
    r_tip = m * teeth / 2 - 0.9 * m
    big = m * teeth
    wedge = Polygon([(0, 0)] + [(big * math.cos(x), big * math.sin(x))
                                for x in np.linspace(-pr / 2, pr / 2, 9)])
    one = swept.intersection(wedge).union(Point(0, 0).buffer(r_tip, 256).intersection(wedge)).buffer(1e-4)
    full = unary_union([affinity.rotate(one, i * pr, origin=(0, 0), use_radians=True) for i in range(teeth)])
    return Polygon(full.exterior).simplify(0.008)
