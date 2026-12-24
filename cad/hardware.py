"""Every bought part of the arm, in place: screws, washers, inserts, pins, magnets, sensors and electronics.

The checks in fit_check.py, the shopping list and the Fusion assembly all read this one list.
A screw is described by its seat (the point under its head), the way it points and its length.
"""
import math
from dataclasses import dataclass, field
import numpy as np
import cadquery as cq
import actuator as act
import arm
import assembly as asm
from actuator import LARGE, MEDIUM, SMALL, face
from arm import CAPZ, L1, L2, TILT_FACE, TT_Y, SHELL_Y, TABLE_Y, DECK_Y
from shapes import box, cyl, polar, ring, xcyl

HEAD = {"M3": (5.5, 3.0), "M4": (7.0, 4.0), "M5": (8.5, 5.0)}       # cap head: diameter, height
WASHER = {"M3": (7.0, 3.2, 0.5), "M4": (9.0, 4.3, 0.8)}
INSERT = {"M3": (4.1, 5.7), "M4": (5.6, 8.1)}                       # hole size, length


def frame(origin=(0, 0, 0), z=(0, 0, 1), x=(1, 0, 0)):
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = x, np.cross(z, x), z, origin
    return m


def upright(y):
    return frame((0, y, 0), (0, 1, 0), (1, 0, 0))


G = {"base": upright(asm.BY), "shoulder": frame((0, 0, asm.ZL)), "elbow": frame((0, 0, asm.ZM)), "tilt": frame((L2, 0, asm.ZS))}


@dataclass
class Item:
    name: str               # unique
    label: str              # what to buy
    group: str              # link it moves with
    m: np.ndarray           # its own +z points from the tip to the head
    kind: str
    size: str = ""
    length: float = 0
    into: str = ""          # part that the thread grips
    through: tuple = ()
    data: dict = field(default_factory=dict)

    def solid(self):
        s = shape(self)
        return cq.Workplane(obj=s.val().moved(location(self.m)))


def location(m):
    return cq.Location(cq.Plane(cq.Vector(*m[:3, 3]), cq.Vector(*m[:3, 0]), cq.Vector(*m[:3, 2])))


def shape(i):
    """Origin under the head (screws), at the flat bottom (everything else)."""
    if i.kind == "screw":
        d, h = HEAD[i.size]
        af = {"M3": 2.5, "M4": 3.0, "M5": 4.0}[i.size]
        s = cyl(d, 0, h).union(cyl(float(i.size[1]) - 0.35, -i.length, 0))      # drawn at thread mid-depth
        return s.cut(cq.Workplane("XY", origin=(0, 0, h - 1.5)).polygon(6, af / math.cos(math.pi / 6)).extrude(2))
    if i.kind == "countersunk":         # origin at the flat top of the head
        s = cq.Workplane("XY", origin=(0, 0, -1.65)).circle(1.5).workplane(offset=1.65).circle(3.0).loft()
        s = s.union(cyl(2.65, -i.length, -1.6))
        return s.cut(cq.Workplane("XY", origin=(0, 0, -1.2)).polygon(6, 2 / math.cos(math.pi / 6)).extrude(2))
    if i.kind == "setscrew":
        return cyl(2.65, -i.length, 0).cut(cq.Workplane("XY", origin=(0, 0, -1.5)).polygon(6, 1.5 / math.cos(math.pi / 6)).extrude(2))
    if i.kind == "washer":
        o, b, t = WASHER[i.size]
        return cyl(o, 0, t).cut(cyl(b, -1, t + 1))
    if i.kind == "insert":
        o, l = INSERT[i.size]
        return cyl(o, 0, l).cut(cyl(float(i.size[1]) - 0.35, -1, l + 1))
    if i.kind == "nut":
        return cq.Workplane("XY").polygon(6, 5.5 / math.cos(math.pi / 6)).extrude(2.4).cut(cyl(2.65, -1, 4))
    if i.kind == "pin":
        return cyl(5, 0, i.length).faces("<Z or >Z").edges().chamfer(0.4)
    if i.kind == "plug":
        return arm.plug(**i.data)
    if i.kind == "magnet":
        return cyl(6, 0, 3)
    if i.kind == "sensor":              # TO-92 hall sensor lying flat, marked face up, legs towards +x
        s = box((-1.6, 1.6), (-2.05, 2.05), (-1.55, 0))
        for y in (-1.27, 0, 1.27):
            leg = box((1.4, 2.8), (y - 0.2, y + 0.2), (-1.0, -0.6)).union(box((2.4, 2.8), (y - 0.2, y + 0.2), (-7, -0.6)))
            s = s.union(leg if i.data.get("bent") else box((1.4, 7.0), (y - 0.2, y + 0.2), (-1.0, -0.6)))
        return s
    return i.data["build"]()


def screws(name, label, group, f, pts, seat, down, size, length, into, through=(), washer=False, flush=False, **data):
    """Screws along the frame's z. down=True: the head is at the larger z. flush: countersunk, with its flat top at `seat`."""
    out = []
    s = 1 if down else -1
    for k, (x, y) in enumerate(pts, 1):
        z = seat + (s * WASHER[size][2] if washer else 0)
        m = f @ frame((x, y, z), (0, 0, s), (1, 0, 0))
        out.append(Item(f"{name}_{k}", label, group, m, "countersunk" if flush else "screw", size, length, into, tuple(through), data))
        if washer:
            out.append(Item(f"{name}_washer_{k}", f"{size} washer, {WASHER[size][0]:g} mm across", group,
                            f @ frame((x, y, seat), (0, 0, s), (1, 0, 0)), "washer", size))
    return out


def inserts(name, group, f, pts, top, size, into, up=True):
    s = 1 if up else -1
    l = INSERT[size][1]
    return [Item(f"{name}_{k}", f"{size} heat-set insert", group, f @ frame((x, y, top - s * l), (0, 0, s), (1, 0, 0)), "insert", size, l, into)
            for k, (x, y) in enumerate(pts, 1)]


def pan(size, n):
    return f"{size}x{n} cap screw"


def flat(size, n):
    return f"{size}x{n} countersunk screw"


CORNERS = [(x, y) for x in (-15.5, 15.5) for y in (-15.5, 15.5)]


def items():
    I = []
    # ---- the four gearboxes
    for tag, size, grp, l, cap in (("base", MEDIUM, "base", 30, "deck"), ("shoulder", LARGE, "turret", 12, "shoulder_cap"),
                                   ("elbow", MEDIUM, "fore", 30, "elbow_cap"), ("tilt", SMALL, "fore", 25, "tilt_cap")):
        f0 = face(size) - act.FLANGE_T
        I += screws(f"{tag}_motor_screw", pan("M3", 6), grp, G[tag], CORNERS, 2.8, True, "M3", 6, f"{tag}_motor", [f"{tag}_gearbox"])
        I += screws(f"{tag}_cap_screw", pan("M3", l), grp, G[tag], act.body_screws(size), act.seat(size), True, "M3", l, f"{tag}_gearbox", [cap])
    # ---- outputs
    out_z = {"base": act.end(MEDIUM), "shoulder": act.end(LARGE), "elbow": act.end(MEDIUM), "tilt": act.end(SMALL)}
    link = {"base": ("turret", upright(asm.BY)), "shoulder": ("upper", frame((0, 0, asm.ZL))),
            "elbow": ("upper", frame((L1, 0, asm.ZM))), "tilt": ("wrist", frame((0, 0, asm.ZS)))}
    big, small = ring(17, 6, act.OUT_START), ring(SMALL.bolt_r, 4, act.OUT_START)
    for tag in ("base", "shoulder", "elbow"):
        g, f = link[tag]
        I += inserts(f"{tag}_output_insert", g, f, big, out_z[tag], "M4", f"{tag}_carrier2")
        for k, (x, y) in enumerate(ring(17, 2, act.OUT_START + 30), 1):
            I.append(Item(f"{tag}_dowel_{k}", "Steel dowel pin 5x20", g, f @ frame((x, y, out_z[tag] - 10.8)), "pin", "5", 20))
    I += inserts("tilt_output_insert", *link["tilt"], small, out_z["tilt"], "M3", "tilt_carrier1")
    I += screws("base_output_screw", pan("M4", 16), "turret", upright(TT_Y), big, 8, True, "M4", 16, "base_output_insert", ["turntable"])
    for tag, x in (("shoulder", 0), ("elbow", L1)):
        I += screws(f"{tag}_output_screw", pan("M4", 20), "upper", frame((x, 0, 0)), big, arm.UZ[2], True, "M4", 20, f"{tag}_output_insert",
                    ["upper_link"], washer=True)
    I += [Item(f"wrist_screw_{k}", "M3x10 countersunk screw", "wrist", frame((x, y, -21.5)), "countersunk", "M3", 10, "tilt_output_insert", ("wrist_body",))
          for k, (x, y) in enumerate(small, 1)]
    # ---- base
    shell, floor = upright(SHELL_Y[0]), upright(TABLE_Y)
    f0 = face(MEDIUM) - act.FLANGE_T
    I += screws("deck_screw", flat("M3", 12), "base", G["base"], [polar(arm.R_PIL, a) for a in arm.PILLARS], face(MEDIUM), True, "M3", 12, "base_shell", ["deck"], flush=True)
    a, b, _ = arm.stops("base", 0, 1, arm.B_HALF)
    I += screws("base_stop_screw", pan("M3", 10), "base", G["base"], [polar(86.5, (a + b) / 2)], f0, False, "M3", 10, "base_stop", ["deck"])
    for k, a in enumerate(arm.TABS, 1):
        d = (*polar(1, a), 0)
        radial = lambda r, z: frame((*polar(r, a), z), d, (0, 0, 1))
        I.append(Item(f"shell_screw_{k}", flat("M3", 10), "base", shell @ radial(arm.R_B - 0.4, 9), "countersunk", "M3", 10, "floor_insert", ("base_shell",)))
        I.append(Item(f"floor_insert_{k}", "M3 heat-set insert", "base", floor @ radial(106 - INSERT["M3"][1], arm.FLOOR_T + 9), "insert", "M3", 5.7, "floor"))
    for k, y in enumerate(arm.PANEL_SCREWS, 1):
        I.append(Item(f"panel_screw_{k}", flat("M3", 8), "base", shell @ frame((arm.PANEL_X - 8, y, arm.PANEL_Z), (-1, 0, 0), (0, 0, 1)),
                      "countersunk", "M3", 8, "base_shell", ("rear_panel",)))
    I += screws("board_screw", pan("M3", 8), "base", floor, [(arm.BOARD_X, y) for y in (-36, 36)], arm.FLOOR_T + 6.7, True, "M3", 8, "floor", washer=True)
    I += screws("bench_screw", "M5 screw, for your bench", "base", floor, [polar(88, a) for a in (45, 135, 225, 315)], 2, True, "M5", 25, "", ["floor"])
    # ---- turret
    tt = upright(TT_Y)
    pts = [(x, -z) for x, z in arm.TURRET_BOLTS]
    I += screws("turntable_screw", pan("M4", 12), "turret", tt, pts, 3.4, False, "M4", 12, "turret_insert", ["turntable"])
    I += inserts("turret_insert", "turret", tt, pts, 8, "M4", "turret", up=False)
    I += screws("shoulder_front_screw", flat("M3", 12), "turret", G["shoulder"], [polar(r, a) for r, a in arm.T_CAP], face(LARGE), True, "M3", 12, "turret", ["shoulder_cap"], flush=True)
    I += screws("back_screw", pan("M3", 12), "turret", np.eye(4), arm.T_BACK_IN, arm.T_Z[0] - 4, False, "M3", 12, "turret", ["turret_back"])
    for tag, g, st in (("shoulder", "turret", arm.SH_STOP), ("elbow", "fore", arm.EL_STOP)):
        I += screws(f"{tag}_stop_screw", pan("M3", 16), g, frame((0, 0, CAPZ)), arm.stop_screws(st), 8, True, "M3", 16, f"{tag}_cap", [f"{tag}_stop"])
    # ---- upper arm and forearm
    I += screws("cover_screw", pan("M3", 10), "upper", np.eye(4), arm.U_COVER, arm.UZ[2] + 4, True, "M3", 10, "upper_link", ["upper_cover"])
    I += screws("elbow_front_screw", pan("M3", 16), "fore", G["elbow"], [polar(r, a) for r, a in arm.A_CAP], face(MEDIUM) - 2.8, True, "M3", 16, "fore_upper", ["elbow_cap"])
    I += screws("forearm_screw", pan("M3", 16), "fore", np.eye(4), arm.A_JOIN, arm.AZ[1] - 6, False, "M3", 16, "fore_upper", ["fore_lower"], washer=True)
    I += screws("tilt_front_screw", pan("M3", 12), "fore", G["tilt"], [(x - L2, y) for x, y in arm.A_LID], face(SMALL) - 3.2, True, "M3", 12, "fore_lower", ["tilt_cap"])
    I += screws("collar_screw", flat("M3", 8), "fore", frame((L2, 0, TILT_FACE)), arm.COLLAR_SCREWS, arm.TI_PLATE, True, "M3", 8, "tilt_cap", ["tilt_collar"], flush=True)
    for k, a in enumerate(arm.CUP_SCREWS, 1):
        x, y = polar(arm.A_R1 - 0.4, a)
        I.append(Item(f"cup_screw_{k}", flat("M3", 6), "fore", frame((L2 + x, y, arm.AZ[0] + 7), (*polar(1, a), 0), (0, 0, 1)), "countersunk", "M3", 6, "tilt_cup", ("fore_lower",)))
    # ---- wrist and gripper, along x
    X = frame((0, 0, 0), (1, 0, 0), (0, 1, 0))
    I += screws("roll_motor_screw", pan("M3", 6), "wrist", X, CORNERS, 22.8, True, "M3", 6, "roll_motor", ["motor_flange"])
    I += screws("nose_screw", pan("M3", 25), "wrist", X, arm.NOSE, 33, True, "M3", 25, "wrist_body", ["nose", "motor_flange"])
    I.append(Item("hub_setscrew", "M3x8 set screw", "grip", frame((32.6, 10.1, 0), (0, 1, 0), (1, 0, 0)), "setscrew", "M3", 8, "hub_nut"))
    I.append(Item("hub_nut", "M3 nut", "grip", frame((32.6, 5.1, 0), (0, 1, 0), (1, 0, 0)), "nut", "M3"))
    I += inserts("hub_insert", "grip", X, arm.HUB_BOLTS, arm.HUB_X[1], "M3", "roll_hub")
    gx = arm.GX0
    I += screws("gripper_screw", pan("M3", 8), "grip", X, arm.HUB_BOLTS, 46 + gx, True, "M3", 8, "hub_insert", ["grip_body"])
    I += screws("lid_screw", flat("M3", 10), "grip", X, arm.GRIP_SCREWS, 86 + gx, True, "M3", 10, "grip_body", ["grip_lid_a", "grip_lid_b"], flush=True)
    # ---- magnets and sensors
    mag = lambda n, g, m: I.append(Item(n, "Magnet 6x3 mm", g, m, "magnet"))
    d = arm.MAG_H
    mag("base_magnet", "turret", upright(TT_Y) @ frame((-arm.MAG_B, 0, -12 + d - 3.1)))
    for tag, x, st in (("shoulder", 0, arm.SH_STOP), ("elbow", L1, arm.EL_STOP)):
        px, py = polar(arm.MAG_R[tag], st["mu"])
        mag(f"{tag}_magnet", "upper", frame((x + px, py, arm.UZ[0] + 0.9 + d - 3.1)))
    mag("tilt_magnet", "wrist", frame((arm.TI_MAG_R, 0, -26 + d - 3.1)))
    y, z = polar(19.7, arm.RO_A0)
    mag("roll_magnet", "grip", frame((arm.HUB_X[0] + 0.1, y, z), (1, 0, 0), (0, 1, 0)))
    hall = lambda n, g, f, r, ang, zt: I.append(Item(n, "DRV5023BI hall sensor", g, f @ frame((*polar(r, ang), zt), (0, 0, 1), (*polar(1, ang), 0)), "sensor"))
    hall("base_sensor", "base", G["base"], arm.MAG_B, arm.stops("base", 0, 1, arm.B_HALF)[2] + 180, face(MEDIUM))
    hall("shoulder_sensor", "turret", G["shoulder"], arm.MAG_R["shoulder"], arm.stops(**arm.SH_STOP)[2], face(LARGE))
    hall("elbow_sensor", "fore", G["elbow"], arm.MAG_R["elbow"], arm.stops(**arm.EL_STOP)[2], face(MEDIUM))
    h = arm.stops("wrist", 0, -1, 5, 0)[2]
    x, y = polar(arm.TI_MAG_R, h)
    I.append(Item("tilt_sensor", "DRV5023BI hall sensor", "fore", frame((L2 + x, y, TILT_FACE + arm.TI_SENSOR), (0, 0, 1), (*polar(1, h + 90), 0)), "sensor", data={"bent": True}))
    y, z = polar(20, arm.R_SENS)
    I.append(Item("roll_sensor", "DRV5023BI hall sensor", "wrist", frame((26, y, z), (1, 0, 0), (0, *polar(1, arm.R_SENS))), "sensor"))
    # ---- everything else you buy
    def other(n, label, g, build):
        I.append(Item(n, label, g, np.eye(4), "other", data={"build": build}))
    other("servo", "MG90S servo", "grip", servo)
    other("nose_bearing", "Bearing 6806, 30x42x7", "wrist", lambda: xcyl(41.98, 35.42, 42.38).cut(xcyl(30, 35, 44)))
    U = lambda s, h: arm.up(s, h)
    t = TABLE_Y + arm.FLOOR_T
    other("controller", "Controller board, 80x100 mm", "base", lambda: U(box((-40, 40), (-50, 50), (5.05, 6.65)), t))
    other("fan", "40x40 mm 12 V fan, 10 or 11 mm thick", "base", lambda: U(box((-20, 20), (78.8, 89.9), (0.05, 40.05)).cut(
        cq.Workplane("XZ", origin=(0, 100, 20.05)).circle(18.5).extrude(30)), t))
    other("converter", "12 V to 5 V converter, 3 A", "base", lambda: U(box((-30, 30), (-86, -57), (0.05, 20)).intersect(cyl(2 * 105.5, 0, 30)), t))
    s0 = SHELL_Y[0]
    other("stop_button", "16 mm latching stop button", "base", lambda: U(xcyl(16, 80, 110).union(xcyl(26, 105.05, 122)).translate((0, 0, 21)), s0))
    other("stop_button_nut", "(comes with the stop button)", "base", lambda: U(xcyl(22, 98, 101.9).cut(xcyl(16.05, 90, 110)).translate((0, 0, 21)), s0))
    px = arm.PANEL_X - 5
    other("power_socket", "GX16-2 socket", "base", lambda: U(xcyl(16, px - 12, px + 14).union(xcyl(18, px - 5, px - 3.05)).translate((0, -32, 17)), s0))
    other("power_socket_nut", "(comes with the power socket)", "base", lambda: U(xcyl(20, px + 0.05, px + 3).cut(xcyl(16.05, px - 1, px + 4)).translate((0, -32, 17)), s0))
    other("power_switch", "ZF KCA2ANA1BBB rocker switch", "base", lambda: U(xcyl(19.8, px - 3.05, px + 23).union(
        xcyl(25, px - 5, px - 3.05)).translate((0, 0, 17)), s0))
    # ---- printed plugs over the screws
    def plug(n, g, m, **k):
        I.append(Item(n, "printed plug", g, m, "plug", data=k))
    for k, p in enumerate(arm.U_COVER, 1):
        plug(f"cover_plug_{k}", "upper", frame((*p, arm.UZ[3] - 5)))
    for k, p in enumerate(arm.T_BACK_IN, 1):
        if p[1] < arm.T_BOT + 10:
            plug(f"back_plug_{k}", "turret", frame((*p, -86 + 5), (0, 0, -1)))
        else:                       # its slanted top lies in the bevel
            out = np.array(p) / math.hypot(*p) if p[1] > -1 else np.array([math.copysign(1, p[0]), 0])
            plug(f"back_plug_{k}", "turret", frame((*p, -86 + arm.T_BACK_BEVEL - 4.8 + 6), (0, 0, -1), (*out, 0)), **arm.PLUG_BACK)
    for k, p in enumerate(small, 1):
        plug(f"wrist_plug_{k}", "wrist", frame((*p, 30)), l=3)
    for k, p in enumerate(arm.A_JOIN, 1):
        s = (arm.A_R0 - arm.A_R1) / L2
        c = math.sqrt(1 - s * s)
        out = np.array(p) / math.hypot(*p) if p[0] * c < abs(p[1]) * s else np.array([s, math.copysign(c, p[1])])
        plug(f"forearm_plug_{k}", "fore", frame((*p, arm.AZ[0] + 5), (0, 0, -1), (*out, 0)), **arm.PLUG_FORE)
    return I


def servo():
    g = arm.GX0
    a, b, w = arm.SERVO
    s = box((47 + g, 69 + g), (-b, a), (-w / 2, w / 2)).union(box((63.05 + g, 65.5 + g), (-22, 11.2), (-w / 2 + .1, w / 2 - .1)))
    return s.union(xcyl(11.6, 69 + g, 73 + g)).union(xcyl(4.6, 73 + g, 77 + g))


def shopping():
    from collections import Counter
    c = Counter(i.label for i in items())
    c["Bearing 6810, 50x65x7"] = 6
    c["Bearing 6806, 30x42x7"] += 2
    for s, tags in ((LARGE, 1), (MEDIUM, 2), (SMALL, 1)):
        for l in act.PIN_L[s.name]:
            c[f"Steel dowel pin 5x{l}"] += 3 * tags
        c["Needle bearing HK0509, 5x9x9"] += 3 * tags * sum(len(act.needles(s, i)) for i in range(len(s.stages)))
    return {k: v for k, v in sorted(c.items()) if not k.startswith(("printed", "("))}


if __name__ == "__main__":
    for k, v in shopping().items():
        print(f"{v:4d}  {k}")
