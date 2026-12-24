"""The enclosed arm: every printed part, in millimetres.

Axes: X forward, Y up, Z sideways. The shoulder axis is the origin and points
along Z; the base axis is the vertical line x = 0, z = 0. Upper arm, forearm and
wrist parts are each modelled pointing along +X from their own joint.

Each joint is a motor with a planetary gearbox (actuator.py) hanging from a cap.
The cap closes the outer shell. The next link bolts to the output and hides a
ring-shaped space where the cables loop and the end stops and sensor live.
"""
import math
import cadquery as cq
import actuator as act
from actuator import LARGE, MEDIUM, SMALL, face, end
from shapes import *

L1, L2, TOOL = 205.0, 205.0, 140.0
# soft limits in degrees; positive leans or bends forward and down
LIMITS = {"base": (-165, 165), "shoulder": (-110, 110), "elbow": (-135, 135),
          "wrist": (-100, 100), "roll": (-150, 150)}
HOME = {"base": -1, "shoulder": -1, "elbow": 1, "wrist": -1, "roll": -1}   # which end has the sensor
PAST_HOME, PAST_OTHER = 8, 5        # hard stops, degrees beyond the soft limit
# Degrees from the home stop to the middle of the sensor, still further out. A magnet switches its sensor 4 to 5 mm
# before it is over it, so a sensor at the stop itself would already trip inside the joint's travel.
SENSOR_PAST = {"base": 1.2, "shoulder": 4.8, "elbow": 5.6, "wrist": 6.0, "roll": 9.4}
CAPZ = 37.0                         # shoulder and elbow cap face
HUBZ = CAPZ + act.CAVITY            # face of the upper arm that bolts to both outputs
W = 6.0                             # shell wall that takes screws
# end stops: the moving lug grows out of a part collar around the output (inner, collar, outer radius)
STOP_R = {"shoulder": (28.7, 33.4, 42.6), "elbow": (28.2, 30.5, 37.6)}
MAG_R = {"shoulder": 38.0, "elbow": 34.0}      # magnet and sensor
MAG, MAG_H = 6.15, 3.2              # 6 x 3 mm magnet pocket


def up(s, y):
    """Turn a part built along +Z so that +Z points up, with its zero at height y."""
    return s.rotate((0, 0, 0), (1, 0, 0), -90).translate((0, y, 0))


def travel(joint):
    a, b = LIMITS[joint]
    return (a - PAST_HOME, b + PAST_OTHER) if HOME[joint] < 0 else (a - PAST_OTHER, b + PAST_HOME)


def stops(joint, a0, sgn, half_moving, mu=0.0):
    """Angles for the end stops. The moving lug sits at a0 + sgn*q + mu in the fixed frame.

    Returns (fixed start, fixed end, sensor angle).
    """
    lo, hi = travel(joint)
    ends = sorted((a0 + sgn * lo + mu, a0 + sgn * hi + mu))
    p = SENSOR_PAST[joint]
    home = a0 + sgn * (lo - p if HOME[joint] < 0 else hi + p) + mu
    return ends[1] + half_moving, ends[0] - half_moving + 360, home


def screw(p, z_head, z_tip, d=M3, head=6.2, depth=20):
    """Clearance hole plus a head recess that opens towards larger z."""
    return cyl(d, z_tip, z_head + depth, p).union(cyl(head, z_head, z_head + depth, p))


def hall_pocket(r, ang, z):
    """Seat for an hall sensor (TO-92 size) lying flat, printed side up, with a groove for its legs and wires."""
    s = box((r - 1.7, r + 1.7), (-2.3, 2.3), (z - 1.7, z + 1)).union(box((r, r + 9), (-2.3, 2.3), (z - 1.7, z + 1)))
    return s.rotate((0, 0, 0), (0, 0, 1), ang)


def output_holes(z0, z1, z_head, head=8.4):
    """Six M4 and two 5 mm dowels into a 6810 journal."""
    s = None
    for q in ring(17, 6, act.OUT_START):
        h = cyl(M4, z0, z1, q).union(cyl(head, z_head, z1 + 1, q))
        s = h if s is None else s.union(h)
    for q in ring(17, 2, act.OUT_START + 30):
        s = s.union(cyl(5.05, z0, z1, q))
    return s


# ================= base =================
R_B = 110.0
TT_Y = -110.0                       # underside of the turntable plate = base output face
DECK_Y = TT_Y - act.CAVITY          # top of the base deck
SHELL_Y = (DECK_Y - 155.0, DECK_Y - act.FLANGE_T)
FLOOR_T = 4.0
TABLE_Y = SHELL_Y[0] - FLOOR_T
PILLARS = [30, 90, 150, 210, 270, 330]
R_PIL = 101.5
TABS = [20, 65, 115, 245, 295, 340]
STOP_B = (82.5, 91.0)
MAG_B = 76.0
B_HALF = 4.0                        # moving lug half width, degrees; travel leaves 17 in all


DECK_RIBS = [0, 15, 45, 60, 75, 105, 120, 135, 225, 240, 255, 285, 300, 315, 345]


def deck():
    """Cap of the base gearbox and lid of the base. Local z = height above the gearbox motor face."""
    fc = face(MEDIUM)
    f0 = fc - act.FLANGE_T
    o = cyl(2 * R_B, f0, fc).edges(">Z").chamfer(1.5)
    s = act.cap(MEDIUM, R_B, o, [polar(R_PIL, a) for a in PILLARS], flush=True)
    for a in DECK_RIBS:             # carry the arm's tipping load out to the pillars
        rib = cq.Workplane("XZ", origin=(0, 4.5, 0)).polyline(
            [(38.5, f0 + 0.1), (38.5, f0 - 17), (46, f0 - 17), (103, f0 - 0.8), (103, f0 + 0.1)]).close().extrude(9)
        s = s.union(rib.rotate((0, 0, 0), (0, 0, 1), a))
    s = s.cut(sector(46, 68, 150, 210, f0 - 11, fc + 1))           # cables rise here
    a, b, h = stops("base", 0, 1, B_HALF)
    s = s.cut(hall_pocket(MAG_B, h + 180, fc)).cut(cyl(4, f0 - 11, fc + 1, polar(MAG_B + 6, h + 180)))
    c = (a + b) / 2                 # keyed pocket and one screw from below for the end stop
    s = s.cut(sector(STOP_B[0] - 0.65, STOP_B[1] + 0.65, c - 9.15, c + 9.15, fc - 2.5, fc + 1))
    return s.cut(cyl(M3, f0 - 11, fc, polar(86.5, c)))


def base_stop():
    """Fixed base stop. Its foot is keyed into the deck. Local z from the deck top."""
    a, b, _ = stops("base", 0, 1, B_HALF)
    c = (a + b) / 2
    s = sector(STOP_B[0], STOP_B[1], a, b, -2.4, 12.0)
    s = s.union(sector(STOP_B[0] - 0.5, STOP_B[1] + 0.5, c - 9, c + 9, -2.4, 0))
    return s.cut(cyl(TAP3, -3, 9, polar(86.5, c)))


R_T = 96.0                          # any wider and the parked arm rests on its edge
TURRET_BOLTS = [(x, z) for x in (-60, 60) for z in (-54, -18, 18)]


def turntable():
    """Local z from its underside."""
    s = cyl(2 * R_T, -13, 8).edges(">Z").chamfer(7)
    s = s.cut(cyl(2 * R_T - 7, -14, 0))
    s = s.cut(output_holes(0, 8, 8))
    s = s.union(sector(STOP_B[0], R_T - 2, -B_HALF, B_HALF, -12.4, 0.1))
    s = s.union(cyl(10, -12, 0.1, (-MAG_B, 0))).cut(cyl(MAG, -12.1, -12 + MAG_H, (-MAG_B, 0)))
    s = s.cut(sector(42, 54, 158, 202, -1, 9))
    for x, z in TURRET_BOLTS:
        s = s.cut(cyl(M4, -1, 9, (x, -z))).cut(cyl(8.4, -1, 3.4, (x, -z)))
    return s


PANEL_X, PANEL_W, PANEL_H = -92.0, 104.0, 36.0


def base_shell():
    """Local z from the bottom edge."""
    h = SHELL_Y[1] - SHELL_Y[0]
    s = cyl(2 * R_B, 0, h).cut(cyl(2 * R_B - 7, 0, h))
    s = s.union(box((-R_B, PANEL_X), (-60, 60), (0, PANEL_H + 10)).intersect(cyl(2 * R_B, 0, h)))
    s = s.union(box((99, R_B), (-16, 16), (5, 37)).intersect(cyl(2 * R_B - 2, 0, h)))
    # the shell prints upside down; these slopes carry the two thick places on its wall without supports
    for prof, y in (([(-R_B, PANEL_H + 9.9), (PANEL_X, PANEL_H + 9.9), (-R_B, PANEL_H + 10 + R_B + PANEL_X)], 60),
                    ([(R_B, 36.9), (99, 36.9), (R_B, 37 + R_B - 99)], 16)):
        w = cq.Workplane("XZ", origin=(0, y, 0)).polyline(prof).close().extrude(2 * y)
        s = s.union(w.intersect(cyl(2 * R_B - 1, 0, h)))
    for a in PILLARS:
        p = polar(R_PIL, a)
        z0 = 48 if a in (150, 210) else 0.5
        s = s.union(cyl(12, z0, h, p).intersect(cyl(2 * R_B - 1, 0, h))).cut(cyl(TAP3, h - 14, h, p))
    s = s.cut(box((-R_B - 1, PANEL_X - 5), (-PANEL_W / 2, PANEL_W / 2), (-1, PANEL_H + 6.2)))
    s = s.cut(box((-R_B - 1, PANEL_X + 1), (-PANEL_W / 2 + 4, PANEL_W / 2 - 4), (-1, PANEL_H)))
    for y in PANEL_SCREWS:
        s = s.cut(xcyl(TAP3, PANEL_X - 6, PANEL_X + 1, (y, PANEL_Z)))
    # stop button at the front
    s = s.cut(xcyl(16.3, 90, R_B + 1, (0, 21))).cut(xcyl(27, R_B - 5, R_B + 1, (0, 21))).cut(xcyl(27, 90, 102, (0, 21)))
    # fan intake one side, exhaust the other
    vent = slot(28, 2.8, 95, R_B + 2).rotate((0, 0, 0), (0, 1, 0), 90).translate((0, 0, 21))
    for side in (90, 270):
        for i in range(-5, 6):
            s = s.cut(vent.rotate((0, 0, 0), (0, 0, 1), side + i * 3.6))
    r = R_B - 1.2                   # shadow line, sloped on the side that hangs while printing
    s = s.cut(cq.Workplane("XZ").polyline([(r, 58), (r, 56), (R_B + 1, 56 - (R_B + 1 - r)), (R_B + 1, 58)]).close().revolve(360, (0, 0, 0), (0, 1, 0)))
    for a in TABS:
        q = csk((0, 0), R_B - 0.4, 95).rotate((0, 0, 0), (0, 1, 0), 90).translate((0, 0, 9))
        s = s.cut(q.rotate((0, 0, 0), (0, 0, 1), a))
    return s


PANEL_SCREWS, PANEL_Z = [-46, 0, 46], PANEL_H + 3.1


def _switch_hole(x):
    """Snap-in hole for a ZF KC round rocker. It clips to 1.5 to 2.5 mm, so the panel is thinned behind it.
    The small notch at the top takes the switch's key; its size is read from the drawing's numbers, not from the part."""
    s = xcyl(20.2, x - 4, x + 1, (0, 17)).union(xcyl(27, x - 0.8, x + 1, (0, 17)))
    return s.union(box((x - 4, x + 1), (-1.2, 1.2), (17, 28.1)))


def rear_panel():
    """16 mm round power socket, round 20 mm rocker switch and USB-C, from the electronics plan."""
    x = PANEL_X - 5
    s = box((x - 3, x), (-PANEL_W / 2 + 0.3, PANEL_W / 2 - 0.3), (0.3, PANEL_H + 5.9))
    for y in PANEL_SCREWS:
        s = s.cut(csk((0, 0), 0, -5).rotate((0, 0, 0), (0, 1, 0), -90).translate((x - 3, y, PANEL_Z)))
    for y, word in ((-32, "12 V DC"), (0, "POWER"), (32, "USB")):
        t = cq.Workplane(cq.Plane((x - 3, y, 32.7), (0, -1, 0), (-1, 0, 0))).text(word, 3.8, -0.5, font="DejaVu Sans", kind="bold")
        s = s.cut(t)
    s = s.cut(xcyl(16.2, x - 4, x + 1, (-32, 17)))
    s = s.cut(_switch_hole(x))
    return s.cut(box((x - 4, x + 1), (25.5, 38.5), (13, 21)).edges("|X").fillet(3))


def floor():
    """Bolts to the bench first; the shell drops over it. Local z from the table."""
    t = FLOOR_T
    s = cyl(2 * R_B, 0, t).edges("<Z").chamfer(1)
    for a in TABS:
        q = box((96, 106), (-7, 7), (t - 1, t + 14)).cut(xcyl(INSERT3, 95, 107, (0, t + 9)))
        s = s.union(q.rotate((0, 0, 0), (0, 0, 1), a))
    for a in (45, 135, 225, 315):
        s = s.cut(cyl(5.5, 0, t, polar(88, a))).cut(cyl(10.5, 2, t, polar(88, a)))
    # tray for an 80 x 100 board, 5 mm off the floor: one edge tucks into slots, two screws hold the other
    for y in (-36, 36):
        p = box((-43, -36), (y - 8, y + 8), (t - 1, t + 9)).cut(box((-40.4, -35), (y - 9, y + 9), (t + 5, t + 7.2)))
        s = s.union(p)
        p = box((36, 47), (y - 8, y + 8), (t - 1, t + 6.5)).cut(box((35, 40.4), (y - 9, y + 9), (t + 5, t + 8)))
        s = s.union(p.cut(cyl(TAP3, t - 1.5, t + 7, (BOARD_X, y))))
        s = s.cut(cyl(TAP3, t - 1.5, t + 1, (BOARD_X, y)))
    s = s.union(box((-10, 10), (50.4, 53), (t - 1, t + 9))).union(box((-10, 10), (-53, -50.4), (t - 1, t + 9)))
    # 40 mm fan stands in a slot on the +y side; converter sits on the other
    for x in (-23.4, 20.4):
        q = box((x, x + 3), (76, 92.1), (t - 1, t + 20)).cut(box((-20.3, 20.3), (78.6, 90.1), (t, t + 21)))
        s = s.union(q)
    s = s.union(box((-20, 20), (76, 78.4), (t - 1, t + 3))).union(box((-20, 20), (90.3, 92.1), (t - 1, t + 3)))
    for x in (-32.5, 30.3):
        s = s.union(box((x, x + 2.2), (-83, -60), (t - 1, t + 8)))
    return s


BOARD_X = 42.4


# ================= turret =================
T_R, T_BOT = 72.0, TT_Y + 8
T_Z = (-60.0, CAPZ - act.FLANGE_T)
T_CAP = [(67.2, a) for a in (0, 45, 90, 135, 180, 225, 315)]


def t_outline(z0, z1, o=0.0):
    r = T_R - o
    return (cq.Workplane("XY", origin=(0, 0, z0)).moveTo(-r, T_BOT + o).lineTo(r, T_BOT + o).lineTo(r, 0)
            .threePointArc((0, r), (-r, 0)).close().extrude(z1 - z0))


T_BEVEL = 12.0


def _bevel(c, grow=0.0):
    """Wedge along the two upright front corners of the turret, below the round shoulder boss."""
    b, s = T_Z[1], None
    for m in (1, -1):
        p = [(T_R - c, b), (T_R, b - c), (T_R + grow, b - c), (T_R + grow, b + grow), (T_R - c, b + grow)] if grow else [(T_R - c, b), (T_R, b - c), (T_R, b)]
        w = cq.Workplane("XZ").polyline([(m * x, z) for x, z in p]).close().extrude(-T_BOT + grow)
        s = w if s is None else s.union(w)
    return s


def turret():
    a, b = T_Z
    s = t_outline(a, b).cut(t_outline(a, b - 4, W))
    s = s.union(_bevel(T_BEVEL + 6))        # thicker inside, where the bevel takes the corner away
    for x in (-T_R, 28):                    # the lower screws pull hardest here
        s = s.union(box((x, x + T_R - 28), (T_BOT, -20), (b - 9, b)))
    s = s.cut(cyl(125.5, a, b))
    s = s.cut(box((-15.6, 15.6), (-71, -50), (b - 5, b)))        # cable trough
    for r, g in T_CAP:
        p = polar(r, g)
        col = cyl(9, b - 14 if g > 180 else a, b, p)        # screw columns, front to back
        s = s.union(col.intersect(t_outline(a, b)) if g <= 180 else col)
        s = s.cut(cyl(TAP3, b - 14, b, p))
    s = s.union(box((-T_R, T_R), (T_BOT, T_BOT + 8), (a, b)))
    for x, z in TURRET_BOLTS:
        s = s.cut(ycyl(INSERT4, T_BOT - 1, T_BOT + 8.5, (x, z)))
    s = s.cut(ycyl(48, T_BOT - 1, T_BOT + 9)).cut(box((-64, -10), (T_BOT - 1, T_BOT + 9), (-22, 22)).intersect(
        ycyl(112, T_BOT - 1, T_BOT + 9)))
    for x in (-67.2, 67.2):
        s = s.union(cyl(9, a, b, (x, -62)).intersect(t_outline(a, b)))
    for p in T_BACK_IN:
        s = s.cut(cyl(TAP3, a, a + 14, p))
    return s.cut(_bevel(T_BEVEL, 1).cut(cyl(2 * T_R, a, b)))


T_BACK_IN = [polar(67.2, a) for a in (0, 45, 90, 135, 180)] + [(67.2, -62), (-67.2, -62), (35, T_BOT + 4), (-35, T_BOT + 4)]


def turret_back():
    a, b = -86.0, T_Z[0]

    def dome(z, o, c):              # bevelled all round except along the turntable
        r = T_R - o
        s = (cq.Workplane("XY", origin=(0, 0, z)).moveTo(-r, T_BOT - 40).lineTo(r, T_BOT - 40).lineTo(r, 0)
             .threePointArc((0, r), (-r, 0)).close().extrude(b - z))
        return chamfer(s, "<Z", c).intersect(box((-99, 99), (T_BOT + o, 99), (a, b)))
    out = dome(a, 0, T_BACK_BEVEL)
    s = out.cut(dome(a + 3, 3, T_BACK_BEVEL - 1.8))
    for p in T_BACK_IN:
        s = s.union(cyl(11, a, b, p).intersect(out)).cut(cyl(M3, a, b, p)).cut(cyl(6.4, a, b - 4, p))
    for i in range(6):
        s = s.cut(slot(52, 3, a - 1, a + 4).translate((0, 15.5 - 7 * i, 0)))
    return s


T_BACK_BEVEL = 17.0
SENSOR_LEAD = {"shoulder": (44.4, 47.6), "elbow": (38.4, 41.6)}
SENSOR_GROOVE = {"shoulder": (-74, 29), "elbow": (232, 342)}
SH_STOP = dict(joint="shoulder", a0=90, sgn=-1, half_moving=32, mu=180)
EL_STOP = dict(joint="elbow", a0=0, sgn=1, half_moving=20, mu=90)


def shoulder_cap():
    """Local z from the gearbox motor face, as for every cap."""
    fc = face(LARGE)
    s = act.cap(LARGE, T_R, chamfer(cyl(2 * T_R, fc - 5, fc), ">Z", 2), [polar(r, a) for r, a in T_CAP], flush=True)
    # trough takes the cables under the arm's rim and down into the turret
    s = s.union(box((-15, 15), (-66, -40), (fc - 11, fc - 1)))
    s = s.cut(box((-12.5, 12.5), (-68, -44), (fc - 9, fc + 1)))
    s = s.cut(box((-12.5, 12.5), (-68, -61), (fc - 12, fc)))
    s = s.union(box((-13, 13), (-68.5, -53), (fc - 1.6, fc)))
    return _cap_extras(s, fc, SH_STOP)


def _cap_extras(s, fc, st):
    a, b, h = stops(**st)
    s = s.cut(hall_pocket(MAG_R[st["joint"]], h, fc))
    g0, g1 = SENSOR_GROOVE[st["joint"]]                     # lead runs round to the cable slot
    s = s.cut(sector(*SENSOR_LEAD[st["joint"]], g0, g1, fc - 1.7, fc + 1))
    for q in stop_screws(st):
        s = s.cut(cyl(TAP3, fc - 11, fc + 1, q))
    return s


def fixed_r(st):
    _, m, o = STOP_R[st["joint"]]
    return m + 0.4, o


def stop_screws(st):
    a, b, _ = stops(**st)
    n = 5 if st["joint"] == "shoulder" else 2       # the elbow's must straddle a gearbox screw at 270
    return [polar(sum(fixed_r(st)) / 2, a + 7 + (b - a - 14) * i / (n - 1)) for i in range(n)]


def flared(r0, r1, a0, a1, z0, z1, by=3.0, up=True):
    """A lug whose two loaded ends widen by `by` mm towards one end of its height."""
    d = math.degrees(by / ((r0 + r1) / 2))
    s = sector(r0, r1, a0, a1, z0, z1)
    n = 8
    ring_ = lambda x, z: [cq.Vector(*q, z) for q in [polar(r1, x[0] + (x[1] - x[0]) * i / n) for i in range(n + 1)]
                          + [polar(r0, x[1] - (x[1] - x[0]) * i / n) for i in range(n + 1)]]
    za, zb = (z1 - by, z1) if up else (z0 + by, z0)
    w = [cq.Wire.makePolygon(ring_(x, z), close=True) for x, z in (((a0, a1), za), ((a0 - d, a1 + d), zb))]
    return s.union(cq.Workplane(obj=cq.Solid.makeLoft(w, True)))


def stop_block(st):
    """Fixed end stop, screwed to the cap. Local z from the cap face. Its top edges clear the flare of the moving lug."""
    a, b, _ = stops(**st)
    r = fixed_r(st)
    d = math.degrees(3.6 / (sum(r) / 2))
    s = sector(*r, a, b, 0, 9.0).union(sector(*r, a + d, b - d, 0, 12.6))
    for q in stop_screws(st):
        s = s.cut(cyl(M3, -1, 14, q)).cut(cyl(5.8, 8, 14, q))
    return s


def shoulder_stop():
    return stop_block(SH_STOP)


def elbow_stop():
    return stop_block(EL_STOP)


def shoulder_body():
    """Large gearbox housing with a notch for the cable trough."""
    top = act.body_top(LARGE)
    return act.body(LARGE).cut(box((-15.4, 15.4), (-64, -50), (top - 6.4, top + 1)))


# ================= upper arm =================
U_R0, U_R1 = 57.0, 49.5        # the elbow end leaves room for 18 wires to fold inside it, see cables.py
UZ = (CAPZ + 1.0, HUBZ, HUBZ + 12, HUBZ + 31)      # rim, plate, plate top, cover top
U_COVER = capsule_points(U_R0, U_R1, L1, 10.5, [("a", 180), ("a", 110), ("a", 250), ("t", 102), ("u", 102),
                                              ("b", 70), ("b", -70), ("b", 0)])


def upper_link():
    a, h, t, _ = UZ
    # solid between the two joints: a closed box once sliced, which is what keeps the arm from twisting
    s = capsule(U_R0, U_R1, L1, a, t).cut(cyl(2 * U_R0 - 6, a, h)).cut(cyl(2 * U_R1 - 6, a, h, (L1, 0)))
    holes = output_holes(h, t, t - 0.01, 11.6)
    s = s.cut(holes).cut(holes.translate((L1, 0, 0)))
    s = s.cut(sector(39, 53, -28, 28, h - 1, t + 1))
    s = s.cut(sector(38, 46.1, 152, 208, h - 1, t + 1).translate((L1, 0, 0)))
    for st, x in ((SH_STOP, 0), (EL_STOP, L1)):
        hm, mu = st["half_moving"], st["mu"]
        r0, r1, r2 = STOP_R[st["joint"]]
        reach = 60 if st["joint"] == "shoulder" else 35     # how far the collar runs on past the lug
        lug = flared(r0 + 0.5, r2, mu - hm, mu + hm, a + 0.4, h + 0.1).union(
            flared(r0, r1, mu - hm - reach, mu + hm + reach, a + 0.4, h + 0.1, 5))
        lug = lug.cut(cyl(MAG, a, a + 0.4 + 0.5 + MAG_H, polar(MAG_R[st["joint"]], mu)))
        s = s.union(lug.translate((x, 0, 0)))
    for p in U_COVER:
        s = s.cut(cyl(TAP3, h - 1, t, p))
    return s


def upper_cover():
    _, _, a, b = UZ
    full = chamfer(capsule(U_R0, U_R1, L1, a, b), ">Z", 7)
    s = full.cut(chamfer(capsule(U_R0 - 3, U_R1 - 3, L1, a, b - 3), ">Z", 5.5))
    for p in U_COVER:
        s = s.union(cyl(11, a, b, p).intersect(full)).cut(cyl(M3, a, b, p)).cut(cyl(6.4, a + 4, b, p))
    # a fine line that follows the edge
    return s.cut(capsule(U_R0 - 17, U_R1 - 17, L1, b - 0.8, b).cut(capsule(U_R0 - 18.4, U_R1 - 18.4, L1, b - 0.8, b)))


# ================= forearm =================
A_R0, A_R1 = 49.5, 38.0
AZ = (-80.5, -42.0, CAPZ - act.FLANGE_T)      # floor, split, roof
X_END = 150.0
A_W, A_WL = 3.0, 2.5 # forearm side walls, upper and lower half; thin because every gram out here costs payload
TILT_FACE = -37.0
A_BEVEL, A_BEVEL_LOW = 8.0, 3.5     # roof and floor edges
A_JOIN = capsule_points(A_R0, A_R1, L2, 5.2, [("a", 180), ("a", 110), ("a", 250), ("t", 60), ("u", 60), ("t", 135), ("u", 135)])
A_CAP = [(45.7, a) for a in (40, 80, 120, 180, 240, 280, 320)]
A_LID = [(205 + x, y) for x, y in (polar(34.2, a) for a in (60, 0, 300, 100, 260))] +         capsule_points(A_R0, A_R1, L2, 3.8, [("t", 156), ("u", 156)])


def _fore(o, z0, z1):
    return capsule(A_R0 - o, A_R1 - o, L2, z0, z1)


def _columns(pts, z0, z1, keep_out):
    """Screw columns inside the thin forearm shell, trimmed to clear a gearbox (radius, x)."""
    out = None
    for p in pts:
        c = cyl(10, z0, z1, p)
        out = c if out is None else out.union(c)
    out = out.intersect(_fore(0, z0, z1))
    for rad, x in keep_out:
        out = out.cut(cyl(2 * rad, z0, z1, (x, 0)))
    return out


def fore_upper():
    a, b = AZ[1], AZ[2]
    s = _fore(0, a, b).intersect(box((-60, X_END), (-60, 60), (a, b)))
    s = chamfer(s.edges("|Z and >X").chamfer(11), ">Z", A_BEVEL)
    s = s.union(cyl(2 * A_R0, b - A_BEVEL - 1, b))                 # the elbow stays a full round boss
    out = s
    inner = _fore(A_W, a, b - 3).intersect(box((-60, X_END - A_W), (-60, 60), (a, b)))
    s = s.cut(chamfer(inner.edges("|Z and >X").chamfer(10), ">Z", A_BEVEL - 1.8))
    s = s.cut(cyl(2 * (A_R0 - W), b - 4, b)).cut(sector(38, 51.5, -22, 22, b - 4, b))
    # columns run up to the roof because the part is printed roof down
    s = s.union(_columns([polar(r, g) for r, g in A_CAP], b - 24, b, [(41, 0)]))
    for r, g in A_CAP:          # fade each column into the wall
        p, q = polar(r, g), polar(47.7, g)
        w = [cq.Wire.makeCircle(d, cq.Vector(*c, z), cq.Vector(0, 0, 1)) for d, c, z in ((4.9, p, b - 23.9), (1.0, q, b - 40))]
        s = s.union(cq.Workplane(obj=cq.Solid.makeLoft(w, True)).intersect(_fore(0, a, b)).cut(cyl(82, a, b, (0, 0))))
    s = s.union(_columns(A_JOIN, a, b - 0.5, [(41, 0)]))
    s = s.cut(sector(38, 51.5, -22, 22, b - 25, b))
    for r, g in A_CAP:
        s = s.cut(cyl(TAP3, b - 18, b, polar(r, g)))
    for p in A_JOIN:
        s = s.cut(cyl(TAP3, a, a + 14, p))
    return s.intersect(out)


def elbow_cap():
    fc = face(MEDIUM)
    o = chamfer(cyl(2 * A_R0, fc - 5, fc), ">Z", 1)
    s = act.cap(MEDIUM, A_R0, o, [polar(r, a) for r, a in A_CAP])
    s = s.cut(sector(38, 48, -20, 20, 0, fc + 1))
    return _cap_extras(s, fc, EL_STOP)


def elbow_body():
    s = act.body(MEDIUM)
    return s.cut(sector(38, 51.5, -20, 20, 0, 90))


def fore_lower():
    a, b = AZ[0], AZ[1]
    out = chamfer(_fore(0, a, b), "<Z", A_BEVEL_LOW).union(chamfer(cyl(2 * A_R1 - 0.04, a, a + 8, (L2, 0)), "<Z", 1))
    s = out.cut(chamfer(_fore(A_WL, a + 3, b), "<Z", 2))
    s = s.union(_columns(A_JOIN, a + 2, b, [(41, 0)])).union(_columns(A_LID, a + 2, b, [(31.7, L2)]))
    s = s.union(cyl(2 * A_R1 - 4, a, a + 20, (L2, 0)))
    s = s.cut(cyl(63.4, a, b, (L2, 0))).cut(cyl(68.4, a, a + 11.2, (L2, 0)))
    s = s.cut(act.cone(34.3, 31.7, a + 11.1, 2.6).translate((L2, 0, 0)))
    for i in range(5):
        s = s.cut(slot(32, 3, a - 1, a + 4).rotate((0, 0, 0), (0, 0, 1), 90).translate((-14.5 + 7 * i, 0, 0)))
    s = s.intersect(out)
    for p in A_JOIN:
        s = s.cut(cyl(M3, a, b, p)).cut(cyl(7.4, a, b - 6, p))
    for p in A_LID:
        s = s.cut(cyl(TAP3, b - 14, b, p))
    s = s.cut(box((L2 - 46, L2 - 30), (-6, 6), (a + 4, a + 13)))     # tilt motor lead
    s = s.cut(box((L2 - 36, L2 - 30), (-6, 6), (a - 1, a + 5)))
    for g in CUP_SCREWS:
        q = csk((0, 0), A_R1 - 0.4, 30).rotate((0, 0, 0), (0, 1, 0), 90).translate((0, 0, a + 7))
        s = s.cut(q.rotate((0, 0, 0), (0, 0, 1), g).translate((L2, 0, 0)))
    return s


CUP_SCREWS = [0, 80, 280]


def tilt_cup():
    """Round cover for the wrist tilt motor."""
    a, z = AZ[0], -129.0
    s = chamfer(cyl(2 * A_R1, z, a), "<Z", 6).cut(chamfer(cyl(2 * A_R1 - 4.2, z + 2.2, a), "<Z", 5))
    cone = cq.Workplane("XY", origin=(0, 0, a - 13)).circle(35).workplane(offset=3.4).circle(31.7).loft()
    s = s.union(cyl(2 * A_R1 - 2, a - 13, a).cut(cyl(63.4, a - 9.7, a)).cut(cone))
    s = s.union(cyl(68, a - 9, a + 12.6).edges(">Z").chamfer(1.8).cut(cyl(63.4, a - 9, a + 12.6)))
    for i in range(5):
        s = s.cut(slot(32, 3, z - 1, z + 4).rotate((0, 0, 0), (0, 0, 1), 90).translate((-14.5 + 7 * i, 0, 0)))
    s = s.cut(box((-35.5, -28), (-7, 7), (z + 8, a + 13)))           # tilt motor lead
    for g in CUP_SCREWS:
        s = s.cut(xcyl(TAP3, 28, 36, (0, a + 7)).rotate((0, 0, 0), (0, 0, 1), g))
    return s.translate((L2, 0, 0))


T_HALF = 25.0
TI_STOP = dict(joint="wrist", a0=0, sgn=-1, half_moving=T_HALF, mu=180)
TI_LUG = (18.4, 21.4)
TI_MAG_R = 33.5
TI_PLATE, TI_SENSOR = 3.0, 8.6       # trim thickness; height of the sensor face
TI_SKIRT = 27.0                     # inside of the dust skirt


def tilt_cap():
    """Cap of the wrist gearbox and lid of the forearm tip. Local origin on the wrist axis."""
    fc = face(SMALL)
    o = _fore(0, fc - 5, fc).intersect(box((X_END + 0.4, 260), (-60, 60), (0, 99))).translate((-L2, 0, 0))
    s = act.cap(SMALL, A_R1, o, [(x - L2, y) for x, y in A_LID])
    s = s.cut(box((-45, -32.2), (-8, 8), (fc - 6, fc + 1)))
    for q in COLLAR_SCREWS:
        s = s.cut(cyl(TAP3, fc - 5.1, fc + 1, q))
    h = stops("wrist", 0, -1, 5, 0)[2]                     # sensor lead runs under the collar
    s = s.cut(sector(29.6, 36, h - 4, h + 8, fc - 2, fc + 1))
    return s.cut(sector(29.6, 32.6, h - 16, 172, fc - 2, fc + 1))


COLLAR_SCREWS = [polar(33.5, a) for a in (30, 330, 150, 210)]


def tilt_collar():
    """Trim over the whole forearm tip, with dust skirt, end stop, sensor post and cable hood. Local z from the cap face.
    It covers the cap screws, and the sensor sits inside the post under a 0.6 mm skin."""
    s = cyl(74, 0, 2).cut(cyl(2 * TI_LUG[0], 0, 2)).intersect(cyl(74, 0, 2).union(box((-60, 0), (-30, 30), (0, 2))))
    s = s.union(cyl(57, 0, 10.2).cut(cyl(2 * TI_SKIRT, 0, 10.2)))
    a, b, _ = stops(**TI_STOP)
    s = s.union(sector(TI_LUG[0], TI_SKIRT + 0.5, a, b, 0, 10))         # tied into the skirt: on its own it snaps when the motor jams
    s = s.union(chamfer(box((-47, -24), (-10, 10), (0, 9.4)), ">Z", 1.5).cut(cyl(2 * TI_SKIRT, 0, 10)))
    rim = _fore(0.4, 0, TI_PLATE).intersect(box((X_END + 0.8, 260), (-60, 60), (0, 99))).translate((-L2, 0, 0))
    s = s.union(chamfer(rim, ">Z", 1.2).cut(cyl(2 * TI_SKIRT + 1, -1, 9)))
    s = s.cut(box((-45, -20), (-8, 8), (-1, 7.6)).cut(cyl(43.4, -1, 11)))       # the way in for the cables
    h = stops("wrist", 0, -1, 5, 0)[2]
    post = box((26.5, 37.2), (-3.4, 5), (0, TI_SENSOR + 0.6)).edges("|Z and >X").fillet(1.5)
    s = s.union(post.rotate((0, 0, 0), (0, 0, 1), h))
    s = s.cut(box((TI_MAG_R - 2.3, TI_MAG_R + 2.3), (-1.7, 3.6), (-1, TI_SENSOR)).rotate((0, 0, 0), (0, 0, 1), h))
    for q in COLLAR_SCREWS:
        s = s.cut(csk(q, TI_PLATE, -1))
    s = s.cut(sector(TI_LUG[1] + 0.2, TI_SKIRT, 165, 306, 1, 3))      # the wires fold here; the stop is on the other side
    return s.cut(cyl(2 * TI_SKIRT, 2, 12).cut(cyl(2 * TI_LUG[1] + 0.2, 2, 12)).cut(sector(TI_LUG[0], TI_SKIRT + 0.5, a, b, 0, 12)))


# ================= wrist and roll joint =================
WY, WZ = 28.0, (-26.0, 33.0)
NOSE = [(y, z) for y in (-21.8, 21.8) for z in (-21.8, 21.8)]


def _wbox(x0, x1, o=0.0):
    return box((x0, x1), (-WY + o, WY - o), (WZ[0] + o, WZ[1] - o)).edges("|X").fillet(7 - min(o, 3))


def wrist_body():
    """Bolts to the tilt gearbox and holds the roll motor."""
    full = _wbox(-29, 20).faces("<X").edges().chamfer(4)
    full = full.intersect(cq.Workplane("XY", origin=(0, 0, -40)).polyline(
        [(-29, -WY + 9), (-20, -WY), (21, -WY), (21, WY), (-20, WY), (-29, WY - 9)]).close().extrude(80))      # narrows towards the back
    s = full.cut(box((-21, 21), (-21.4, 21.4), (-21.4, 21.4)))
    s = s.cut(box((-25, -20), (-19, 19), (-21.4, 28)))          # behind the motor
    s = s.cut(box((-25, 21), (-15, 15), (21, 30)))              # connector and servo lead
    s = s.cut(box((-22, -6), (-10, 10), (29, 31.6)))            # lets the motor's wires turn over the top of its connector
    for y, z in NOSE:
        s = s.union(xcyl(7.2, 4, 20, (y, z)).intersect(full)).cut(xcyl(TAP3, 4, 21, (y, z)))
    for q in ring(SMALL.bolt_r, 4, act.OUT_START):              # countersunk M3
        s = s.cut(cyl(M3, -27, -20, q)).cut(cyl(6.4, 29, 34, q))         # way in for screw and driver, plugged later
        s = s.cut(cq.Workplane("XY", origin=(q[0], q[1], -23.4)).circle(1.7).workplane(offset=2.05).circle(3.2).loft())
    s = s.cut(box((-25, -21.8), (-8, 8), (-27, -20)))           # cables from the tilt joint
    lug = sector(*TI_LUG, 180 - T_HALF, 180 + T_HALF, -36 + 2.4, -25.9)
    return s.union(lug)


def motor_flange():
    """The roll motor bolts to this; its front face carries the roll sensor."""
    s = _wbox(20, 26).cut(xcyl(22.6, 19, 27))
    for y in (-15.5, 15.5):
        for z in (-15.5, 15.5):
            s = s.cut(xcyl(M3, 19, 27, (y, z))).cut(xcyl(6.2, 22.8, 27, (y, z)))
    for p in NOSE:
        s = s.cut(xcyl(M3, 19, 27, p))
    s = s.union(_xsector(17.8, 23.3, _ra, _rb, 25.9, 30.8))         # fixed stop; in the nose it would bar the bearing's way in
    y, z = polar(20, R_SENS)
    q = box((24.3, 27), (-2.3, 2.3), (-1.7, 9)).rotate((0, 0, 0), (1, 0, 0), R_SENS - 90).translate((0, y, z))
    s = s.cut(q)
    return s.cut(box((19, 27), (-6, 16), (22.5, 29)))           # servo and sensor leads


R_HALF = 11.0
# puts the roll sensor under the cable slot at the top and the fixed stop between it and a motor screw
RO_A0 = 247.0



def _roll():
    return stops("roll", RO_A0, 1, R_HALF)


_ra, _rb, R_SENS = _roll()
NX = 45.0                                                        # front of the nose


def _xsector(r0, r1, a0, a1, x0, x1):
    """Sector around the X axis; angle 0 is +Y, 90 is +Z."""
    s = sector(r0, r1, a0, a1, 0, x1 - x0)
    return s.rotate((0, 0, 0), (1, 1, 1), 120).translate((x0, 0, 0))


def nose():
    s = _wbox(26, NX).faces(">X").edges().chamfer(4.5)
    s = s.cut(xcyl(47, 26, 36)).cut(xcyl(42 + FIT_BEARING, 26, 36 + 6.4)).cut(xcyl(38, 26, NX + 1))
    s = s.cut(box((25.9, 36), (-6, 16), (22, 28.5)))
    for p in NOSE:
        s = s.cut(xcyl(M3, 25, NX + 1, p)).cut(xcyl(6.4, 33, NX + 1, p))
    mag = polar(TI_MAG_R, 0)
    return s.cut(cyl(MAG, -27, -26 + MAG_H, mag))                # magnet for the tilt sensor


HUB_X = (26.6, 47.0)
HUB_BOLTS = [polar(10.5, a) for a in (60, 120, 300)]     # clear of the servo; the fourth corner carries its lead


def roll_hub():
    """On the roll motor shaft, steadied by the third 6806."""
    a, b = HUB_X
    s = xcyl(34, a, 35.4).union(xcyl(30 + FIT_JOURNAL, a, b))
    s = s.union(_xsector(10, 23, RO_A0 - R_HALF, RO_A0 + R_HALF, a, 30.6))
    s = s.cut(xcyl(MAG, a - 0.1, a + MAG_H, polar(20 - 0.3, RO_A0)))
    bore = xcyl(SHAFT, a - 1, 45).cut(box((0, 50), (SHAFT_FLAT, 9), (-9, 9)))
    s = s.cut(bore).cut(ycyl(M3, 0, 20, (32.6, 0)))
    s = s.cut(box((a - 1, 35.6), (5, 5 + NUT3H), (-NUT3 / 2, NUT3 / 2)))
    for p in HUB_BOLTS:
        s = s.cut(xcyl(INSERT3, b - 7, b + 1, p))
    s = s.cut(xcyl(7, 33, b + 1, (-7.6, -7.6)))
    return s.cut(box((31.5, 35.5), (-18, -6), (-12, -4)))        # servo lead dives in from the side


# ================= gripper =================
GX0 = 5.0      # the gripper is drawn 5 mm further back, then moved to the hub
GM, GT = 1.25, 16
G_SHIFT = 0.2
G_RACK = GM * GT / 2 + G_SHIFT * GM       # pitch line of each rack
G_X = (74.0, 82.0)
G_Y, G_Z = 36.0, 26.0
STROKE = 20.0
SERVO = (6.1, 16.9, 12.3)                 # +y, -y from the shaft, width


def grip_body():
    s = box((54, 82.5), (-G_Y, G_Y), (-G_Z, G_Z)).edges("|X").fillet(6)
    r = lambda x, y, z, f: cq.Sketch().rect(2 * y, 2 * z).vertices().fillet(f).moved(cq.Location(cq.Vector(0, 0, x)))
    for p, q in ((r(42, 26.5, 20.5, 5), r(43.5, 28, 22, 5.2)), (r(43.5, 28, 22, 5.2), r(54, G_Y, G_Z, 6))):    # tapers down to the wrist
        s = s.union(cq.Workplane("YZ").placeSketch(p, q).loft())
    s = s.cut(box((46, 63), (-28, 18), (-14, 14)))                      # room for servo and lead
    s = s.cut(box((66, 83), (-29.5, 29.5), (-18.6, 18.6)))              # racks run here
    deck_ = box((58, 63), (-28, 18), (-14, 14))
    s = s.union(deck_)
    s = s.cut(box((57, 67), (-SERVO[1] - 0.3, SERVO[0] + 0.3), (-SERVO[2] / 2 - 0.2, SERVO[2] / 2 + 0.2)))
    s = s.cut(box((63, 67), (-22.2, 11.4), (-6.6, 6.6)))                # tabs
    for y in (-SERVO[1] - 2.4 + 0.0, SERVO[0] + 2.4):
        s = s.cut(xcyl(1.7, 57, 64, (y, 0)))
    for p in HUB_BOLTS:
        s = s.cut(xcyl(M3, 41, 47, p)).cut(xcyl(6.4, 57, 67, p))        # screw and driver come through the servo deck
    s = s.cut(xcyl(7, 41, 47, (-7.6, -7.6)))
    # front opening lets the servo and its bracket in before the lid goes on
    for p in GRIP_SCREWS:
        s = s.cut(xcyl(TAP3, 68, 83, p))
    return s


GRIP_SCREWS = [(y, z) for y in (-31.6, -4.5, 4.5, 31.6) for z in (-21.9, 21.9)]


def _rack_profile():
    """Tooth outline of the upper rack, teeth facing -z, in (y, z)."""
    m, t = GM, math.tan(math.radians(20))
    p = math.pi * m
    a, d = 0.95 * m, 1.25 * m
    half = p / 4 - THIN
    pts = []
    n0, n1 = -8, 2
    for i in range(n0, n1 + 1):
        c = i * p
        pts += [(c - half - d * t, G_RACK + d), (c - half + a * t, G_RACK - a),
                (c + half - a * t, G_RACK - a), (c + half + d * t, G_RACK + d)]
    return pts


JAW_Y = (-27.0, 9.0)        # slider extent when closed


def _round(s, corners):
    """Fillet upright edges, each given by where it stands: {(x, y): radius}."""
    for (x, y), r in corners.items():
        s = s.edges("|Z").edges(cq.selectors.BoxSelector((x - .1, y - .1, -99), (x + .1, y + .1, 99))).fillet(r)
    return s


def jaw():
    """Closed position, upper (+z) rack; the other jaw is the same part turned over."""
    y0, y1 = JAW_Y
    pts = [q for q in _rack_profile() if y0 + 0.2 < q[0] < y1 - 0.2]
    top = 18.2
    prof = [(y0, top), (y0, G_RACK + 1.25 * GM), *pts, (y1, G_RACK + 1.25 * GM), (y1, top)]
    s = cq.Workplane("YZ", origin=(G_X[0], 0, 0)).polyline(prof).close().extrude(G_X[1] - G_X[0])
    # neck through the lid, then a finger centred on z = 0
    # wide neck, braced along the first part of the finger; it passes beside the other finger
    brace = [(80, -y1), (95, -y1), (107, 0.15), (107, 6), (100, y1 + 3), (87, y1 + 3), (87, y1), (80, y1)]
    s = s.union(cq.Workplane("XY", origin=(0, 0, 11.7)).polyline(brace).close().extrude(top - 11.7))
    outer = [(87.2, -y1), (95, -y1), (107, 0.15), (107, y1 + 3), (87.2, y1 + 3)]      # thicker once clear of the lid
    s = s.union(_round(cq.Workplane("XY", origin=(0, 0, 11.6)).polyline(outer).close().extrude(21.5 - 11.6),
                       {(95, -y1): 5, (107, 0.15): 3, (107, y1 + 3): 9}).faces(">Z").edges().chamfer(2))
    s = s.union(cq.Workplane("XY", origin=(0, 0, 10)).polyline([(87, 0.15), (107, 0.15), (107, 6), (100, y1 + 3), (87, y1 + 3)]).close().extrude(top - 10))
    s = s.union(box((87, 96), (0.15, y1), (-11, top)).edges("|Y and >X").chamfer(3))
    fin = (cq.Workplane("XY", origin=(0, 0, -11)).polyline(
        [(87, 0.15), ((TOOL - GX0), 0.15), ((TOOL - GX0), 4), (112, y1 + 3), (87, y1 + 3)]).close().extrude(22))
    fin = _round(fin, {(TOOL - GX0, 4): 3, (112, y1 + 3): 20})
    s = s.union(fin.faces("<Z or >Z").edges().filter(lambda e: e.Center().y > 2.2 and e.Center().x > 87.1).chamfer(1.5))
    for i in range(6):       # grip ridges
        s = s.cut(box((108 + 5 * i, 109.5 + 5 * i), (-1, 0.9), (-12, 12)))
    # shallow V keeps round objects centred
    v = cq.Workplane("XY", origin=(0, 0, -12)).polyline([(116, -0.1), (124, 3.0), (132, -0.1)]).close().extrude(24)
    return s.cut(v)


def jaw_pair(open_=0.0):
    """Both jaws, each moved open_ mm (0 closed, STROKE fully open)."""
    j = jaw().mirror("XZ")     # rising servo pulse turns the pinion so that this way opens
    return (j.translate((0, -open_, 0)),
            j.rotate((0, 0, 0), (1, 0, 0), 180).translate((0, open_, 0)))


def grip_pinion():
    """Presses onto the MG90S spline, whose metal teeth bite into the bore."""
    g = teeth(GT, GM, G_SHIFT, 0, 7.5, 4.7).cut(cyl(5.4, 5, 8))
    return g


def grip_lid():
    """One half of the lid; the other is the same part turned over. A whole lid cannot pass over the fingers,
    so the halves slide in from the sides behind them and lap in the middle."""
    s = box((82.6, 86), (-G_Y, G_Y), (-G_Z, G_Z)).edges("|X").fillet(6)
    s = s.faces(">X").edges().chamfer(1.0)
    s = s.cut(box((82, 87), (-29.6, 9.4), (11.3, 18.6))).cut(box((82, 87), (-9.4, 29.6), (-18.6, -11.3)))
    s = s.cut(xcyl(8, 82, 87))
    for p in GRIP_SCREWS:
        s = s.cut(xcyl(M3, 82, 87, p)).cut(csk((0, 0), 86, 81).rotate((0, 0, 0), (0, 0, 1), 0).rotate((0, 0, 0), (0, 1, 0), 90).translate((0, *p)))
    keep = box((82, 87), (-40, -0.1), (-40, 40)).union(box((84.4, 87), (-0.2, 6), (0.15, 11)))
    return s.intersect(keep.cut(box((84.2, 87), (-6.2, 0), (-11.3, 0.15))))


def grip_lids():
    a = grip_lid()
    return a, a.rotate((0, 0, 0), (1, 0, 0), 180)


# ================= extras =================


def plug(d=6.35, l=5, bevel=None):
    """Pushes in to hide a cover screw. With `bevel` its top follows a 45 degree edge that starts at that x."""
    s = cyl(d, 0, l).edges("<Z").chamfer(0.4)
    if bevel is None:
        return s
    return s.cut(cq.Workplane("XZ", origin=(0, 20, 0)).polyline([(bevel, l), (bevel + 30, l - 30), (bevel + 30, l + 1), (bevel, l + 1)]).close().extrude(40))


PLUG_BACK = dict(d=6.35, l=12, bevel=-6)                            # on the bevel of the turret back
PLUG_FORE = dict(d=7.35, l=5, bevel=5.2 - A_BEVEL_LOW)              # on the forearm's lower edge


def fit_coupon():
    s = box((0, 104), (0, 78), (0, 9)).union(box((0, 46), (77, 92), (0, 9)))
    s = s.cut(cyl(65 + FIT_BEARING, 2.6, 9, (37, 39))).cut(cyl(58, 0, 9, (37, 39)))
    d = cyl(SHAFT, 0, 9).cut(box((SHAFT_FLAT, 9), (-9, 9), (-1, 10)))
    s = s.cut(d.translate((80, 66, 0)))
    s = s.cut(cyl(PIN_PRESS, 0, 9, (80, 54)))
    for i, d in enumerate((NEEDLE_PRESS - 0.05, NEEDLE_PRESS, NEEDLE_PRESS + 0.05)):       # one, two, three dots
        x = 9 + 13.5 * i
        s = s.cut(cyl(d, 0, 9, (x, 85)))
        for j in range(i + 1):
            s = s.cut(cyl(1.4, 8, 9, (x - 2.2 * i / 2 + 2.2 * j, 78.6)))
    s = s.cut(cyl(TAP3, 0, 9, (80, 42))).cut(cyl(M3, 0, 9, (93, 42)))
    s = s.cut(cyl(INSERT3, 0, 9, (80, 29))).cut(cyl(INSERT4, 0, 9, (93, 29)))
    s = s.cut(cyl(MAG, 9 - MAG_H, 9, (80, 14)))
    return s.cut(hall_pocket(95, 0, 9))
