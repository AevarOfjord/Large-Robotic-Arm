"""Carry the whole arm into a 3D Builds design: real shapes, moving joints, gear trains and print settings.

python to_builds.py WORK      writes WORK/step/*.step and WORK/project/*.txt
Then run the 3D Builds command with --import WORK/step/*.step.

3D Builds has Z up, so a point (x, y, z) here becomes (x, -z, y) there.
"""
import json
import math
import multiprocessing as mp
import sys
from pathlib import Path
import numpy as np
import actuator as act
import arm
import assembly as asm
from actuator import LARGE, MEDIUM, SMALL
from arm import L1, L2
from export import LAYER, T
from render import colour

C = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1]], float)
H = -arm.TABLE_Y                      # shoulder axis above the table
ROOTS = {"base": "base_shell", "turret": "turret", "upper": "upper_link", "fore": "fore_upper", "wrist": "wrist_body", "grip": "roll_hub"}
SIZES = {"base": MEDIUM, "shoulder": LARGE, "elbow": MEDIUM, "tilt": SMALL}
SHORT = {"base": "medium", "shoulder": "shoulder", "elbow": "medium", "tilt": "wrist"}


def move(x=0, y=0, z=0):
    m = np.eye(4); m[:3, 3] = x, y, z
    return m


def rot(axis, deg):
    import trimesh
    return trimesh.transformations.rotation_matrix(math.radians(deg), axis)


UP = rot([1, 0, 0], -90)              # arm.up()
SHIFT = {"base": move(z=H)}


PINS = (15, 20, 25, 30)


def singles():
    """instance: (group, builder, print key, turn from print-file axes to group axes)"""
    I = np.eye(4)
    out = {}
    key = {"base_gearbox": "medium_gearbox_base", "elbow_gearbox": "medium_gearbox_elbow", "tilt_gearbox": "wrist_gearbox",
           "jaw_a": "jaw", "jaw_b": "jaw", "grip_lid_a": "grip_lid", "grip_lid_b": "grip_lid"}
    for n, (g, f) in asm.place_names().items():
        if n == "roll_motor":
            continue
        r = UP if n in ("floor", "base_shell", "rear_panel", "deck", "base_stop", "base_gearbox", "turntable") else I
        if n in ("jaw_b", "grip_lid_b"):
            r = rot([1, 0, 0], 180)
        if n == "grip_pinion":
            r = rot([1, 0, 0], asm.PIN_SPIN) @ rot([0, 1, 0], 90)
        out[n] = (g, f, key.get(n, n), r)
    return out


def bed_dir(turn):
    """The direction, in the print-file's own axes, that faces the bed."""
    if turn is None:
        return np.array([0, 0, -1.0])
    ax = {"x": [1, 0, 0], "y": [0, 1, 0]}[turn[0]]
    return rot(ax, turn[1])[:3, :3].T @ [0, 0, -1]


def apply(s, m):
    import cadquery as cq
    from cadquery import Matrix
    return cq.Workplane(obj=s.val().transformGeometry(Matrix(m[:3].tolist()))) if False else \
        cq.Workplane(obj=s.val().moved(loc(m)))


def loc(m):
    from cadquery import Location, Plane, Vector
    return Location(Plane(Vector(*m[:3, 3]), Vector(*m[:3, 0]), Vector(*m[:3, 2])))


def servo():
    from shapes import box, xcyl
    g = arm.GX0
    a, b, w = arm.SERVO
    s = box((63 - 16 + g, 69 + g), (-b, a), (-w / 2, w / 2)).union(box((63 + g, 65.5 + g), (-22, 11.2), (-w / 2 + .1, w / 2 - .1)))
    return s.union(xcyl(11.6, 69 + g, 73 + g)).union(xcyl(4.6, 73 + g, 77 + g))


# parts drawn once and used in several places, in the gearbox's own axis
def shared():
    e = lambda src: eval(src, dict(act=act, arm=arm, L=LARGE, M=MEDIUM, S=SMALL))
    P = {}
    for n in T:
        if T[n] and (n.split("_")[-1] in ("sun", "output", "planet") or "planet" in n or "carrier" in n or "spacer" in n or "sleeve" in n):
            P[n] = (lambda n=n: e(T[n][0]))
    P["motor"] = act.motor
    P["bearing_6810"] = lambda: act._bearing(act.B10, 0)
    P["bearing_6806"] = lambda: act._bearing(act.B06, 0)
    for n in PINS:
        P[f"pin_{n}"] = lambda n=n: act.cyl(5, 0, n)
    P["needle"] = act.needle
    P["servo"] = servo
    return P


# ---- electronics, supply box and cables
OPEN_POSE = {"base": 0, "shoulder": 20, "elbow": 80, "wrist": 45, "roll": 0}
ELECTRONICS = {     # name: (title, grams, colour). Grams are typical figures, not weighed
    "controller": ("Controller board", 90, "#2f6b4a"), "fan": ("40 mm fan", 20, "#6b4a35"), "converter": ("12 V to 5 V converter", 40, "#565b64"),
    "stop_button": ("Stop button", 25, "#c8453b"), "stop_button_nut": ("Stop button nut", 3, "#aeb4bc"), "power_socket": ("GX16 power socket", 15, "#aeb4bc"),
    "power_socket_nut": ("GX16 socket nut", 3, "#aeb4bc"), "power_switch": ("Power switch", 8, "#565b64")}
SUPPLY = {"supply": ("12 V 30 A power supply", 750, "#aeb4bc"), "inlet": ("Mains inlet with switch and fuse", 40, "#565b64"),
          "inlet_tabs": ("Mains inlet terminals and sleeves", 10, "#c9a23a"), "dc_socket": ("GX16 output socket", 15, "#aeb4bc"), "fuse": ("Blade fuse holder", 10, "#c8453b")}
PSU = ("psu_sleeve", "psu_end", "psu_lid")
PSU_AT = (-650, -150, 16)               # the box stands crosswise behind the base, out of the arm's reach
CABLE_COLOUR = {"shoulder_motor": "#e0852f", "elbow_motor": "#d9b22f", "tilt_motor": "#4aa564", "roll_motor": "#3f8fd2", "signals": "#8d63c7", "servo_lead": "#8d63c7",
                "base_motor": "#b5651d", "base_sensor": "#8d63c7", "mains_live": "#7a4a2b", "mains_neutral": "#3f8fd2", "mains_earth": "#8fb93a", "minus_12v": "#565b64"}
OUTSIDE = {         # in 3D Builds axes, on the table
    "supply_lead": (6, "#565b64", [(-678, 208.5, 44), (-678, 236, 40), (-660, 268, 32), (-625, 282, 24), (-580, 270, 10), (-520, 240, 4), (-380, 110, 4), (-270, 10, 4), (-200, -28, 6), (-165, -32, 16), (-144.5, -32, 21)]),
    "mains_lead": (7, "#565b64", [(-609, 182.5, 44), (-609, 205, 38), (-612, 235, 26), (-640, 262, 5), (-700, 300, 4), (-740, 380, 4)])}
PLUGS = {"plug_supply_end": ((-678, 162.5, 44), (0, 1, 0), 18, 45.5), "plug_arm_end": ((-109, -32, 21), (-1, 0, 0), 18, 35), "mains_plug": ((-609, 154, 44), (0, 1, 0), 24, 28)}


def psu_place():
    return move(*PSU_AT) @ rot([0, 0, 1], 90)


def leads():
    """Sensor wires that lie in grooves: link, points."""
    from route import ring as at_
    import hardware as hw
    f = hw.frame((0, 0, arm.CAPZ))
    t = hw.frame((L2, 0, arm.TILT_FACE))
    arc = lambda m, r, a, b, h: [at_(m, r, a + (b - a) * i / 8, h) for i in range(9)]
    return {"shoulder_sensor_lead": ("turret", arc(f, 46, 27, -73, -0.85)), "elbow_sensor_lead": ("fore", arc(f, 40, 234, 341, -0.85)),
            "tilt_sensor_lead": ("fore", arc(t, 31.1, 100, 170, -1.0))}


def cable_file(title, colour_, d, P):
    pts = ", ".join(vec(p) for p in P)
    return "\n".join(["partdown 2", f'part "{title}" {{', '  material "Silicone rubber" (density: 2500 kg/m3)', "  bought", '  designation ""', f'  color "{colour_}"',
                      "  // rough: the wires twisted into one round bundle. The way was found by cad/route.py in the project repository.",
                      f"  body = tube(along: spline([{pts}]), d: {num(d)})", "  frame o = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])", "}", ""])


def plain_file(n, title, grams, colour_):
    return "\n".join(["partdown 2", f'part "{title}" {{', '  material "ABS"', "  bought", f"  mass {num(grams)} g", f'  color "{colour_}"',
                      "  // rough: only the outside size. The weight is typical, not measured.", f'  body = import("{n}.step")',
                      "  frame o = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])", "}", ""])


def fold_jobs():
    """name: (joint, which piece). All the wires that cross a joint are one part, since they are tied into one ribbon."""
    import cables
    return {f"{j}_loop_{w}": (j, k) for j in cables.FOLDS for k, w in enumerate(("fixed", "fold", "moving"))}


def fold_solid(j, k):
    import cables
    f = cables.FOLDS[j]
    q = OPEN_POSE[j]
    v = [x.val() for x in (cables.pieces(f, t, 0 if k == 1 else q)[k] for t in cables.strips(j)) if x is not None]
    if not v:
        return None
    import cadquery as cq
    s = cq.Workplane(obj=cq.Compound.makeCompound([y for x in v for y in x.Solids()]))
    return s.rotate((0, 0, 0), (0, 0, 1), -(f.phi(q) - f.phi(0))) if k == 2 else s


def trim_jobs():
    """name: (link, kind). The screws that stay in sight and the plugs that hide the others, one part for each link."""
    import hardware as hw
    return {f"{g}_{w}": (g, k) for w, k in (("screws", "countersunk"), ("plugs", "plug"))
            for g in ("base", "turret", "upper", "fore", "wrist", "grip") if any(i.group == g and i.kind == k for i in hw.items())} | {"psu_screws": ("psu", "countersunk")}


def trim_solid(g, k):
    import cadquery as cq
    import hardware as hw
    v = []
    if g == "psu":
        import power
        one = hw.shape(hw.Item("s", "", "", np.eye(4), "countersunk", "M3", 8)).intersect(act.cyl(6.2, -1.6, 1).union(act.cyl(2.3, -8, 0)))
        at = [move(x, y, power.Z1 + 2 * power.W) for x, y in power.LID_SCREWS]
        at += [move(x, 0, z) @ rot([1, 0, 0], a) @ move(0, 0, power.YO) for x, z in power.SIDE_SCREWS for a in (90, -90)]
        v = [x.moved(loc(m)) for m in at for x in one.solids().vals()]
    for i in hw.items():
        if i.group == g and i.kind == k:
            s = hw.shape(i)
            if k == "countersunk":          # drawn at the thread's core, so that it does not cut into the hole's wall
                s = s.intersect(act.cyl(6.2, -1.6, 1).union(act.cyl(2.3, -i.length, 0)))
            v += [x.moved(loc(SHIFT.get(g, np.eye(4)) @ C @ i.m)) for x in s.solids().vals()]
    return cq.Workplane(obj=cq.Compound.makeCompound(v))


def write_step(job):
    import cadquery as cq
    kind, n, out = job
    if kind == "fold":
        s = fold_solid(*fold_jobs()[n])
        if s is None:
            return n, None
    elif kind == "psu":
        import power
        s = power.PARTS[n][0]() if n in power.PARTS else power.bought()[n]
    elif kind == "item":
        import hardware as hw
        i = {i.name: i for i in hw.items()}[n]
        s = apply(i.solid(), SHIFT.get(i.group, np.eye(4)) @ C)
    elif kind == "trim":
        s = trim_solid(*trim_jobs()[n])
    elif kind == "small":
        import hardware as hw
        s = hw.shape(next(i for i in hw.items() if i.kind == n.split("_")[0] and bool(i.data.get("bent")) == n.endswith("_bent")))
    elif kind == "shared":
        s = shared()[n]()
    else:
        g, f, _, _ = singles()[n]
        s = apply(f(), SHIFT.get(g, np.eye(4)) @ C)
    if s.solids().size() != 1 and kind not in ("small", "fold", "trim"):
        raise SystemExit(f"{n} is {s.solids().size()} solids")
    s = cq.Workplane(obj=s.solids().val() if kind not in ("small", "fold", "trim") else s.val())
    cq.exporters.export(s, str(Path(out) / f"{n}.step"))
    b = s.val().BoundingBox()
    return n, ([b.xmin, b.ymin, b.zmin], [b.xmax, b.ymax, b.zmax])


def num(v):
    v = round(float(v), 5)
    return str(int(v)) if v == int(v) else f"{v:.5f}".rstrip("0")


def vec(v):
    return "[" + ", ".join(num(x) for x in v) + "]"


def at(m):
    return f"place(origin: {vec(m[:3, 3])}, z: {vec(m[:3, 2])}, x: {vec(m[:3, 0])})"


TITLES = {"6810": "Bearing 6810", "6806": "Bearing 6806"}
BOUGHT = {"motor": ("NEMA 17 motor 17HS4401", "280 g"), "bearing_6810": ("Bearing 6810", "52 g"), "bearing_6806": ("Bearing 6806", "24 g"),
          "pin_15": ("Steel pin 5x15", None), "pin_20": ("Steel pin 5x20", None), "pin_25": ("Steel pin 5x25", None), "pin_30": ("Steel pin 5x30", None), "servo": ("MG90S servo", "14 g"),
          "needle": ("Needle bearing HK0509", "2 g")}


def part_file(n, key, down, box):
    lines = ["partdown 2"]
    title = BOUGHT[n][0] if n in BOUGHT else n.replace("_", " ").capitalize()
    lines.append(f'part "{title}" {{')
    if n in BOUGHT:
        steel = 'material "Bearing steel" (density: 7850 kg/m3, modulus: 210 GPa, yield: 1000 MPa)'
        lines += [f"  {steel}", "  bought"]
        if BOUGHT[n][1]:
            lines.append(f"  mass {BOUGHT[n][1]}")
        lines.append(f'  color "{ {"motor": "#565b64", "servo": "#4878c8"}.get(n, "#aeb4bc") }"')
    else:
        _, _, _, _, walls, infill, sup = T[key]
        col = colour(n)
        lines += ['  material "PETG"', f"  made by print(walls: {walls}, infill: {infill}" + (f", layer: {LAYER[key]}" if key in LAYER else "") + ")", '  or made by print(process: "SLS"), material "PA12"',
                  f'  color "{"#565b64" if col == "#30343b" else col}"']
    lines += ["  // The shape comes from the parametric model in the project repository.", f'  body = import("{n}.step")',
              "  frame o = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])"]
    if n not in BOUGHT:
        lo, hi = map(np.array, box)
        o = (lo + hi) / 2 + down * (hi - lo) / 2
        side = np.eye(3)[np.argmin(abs(down))]
        lines += ["  // The side that lies on the printer's bed.", f"  frame print_bed = place(origin: {vec(o)}, z: {vec(down)}, x: {vec(side)})"]
    return "\n".join(lines + ["}", ""])


def extras(proj, boxes, use, fix, turn, follow, U, J):
    """Electronics, the supply box and every cable."""
    import cables
    import hardware as hw
    import power
    put = lambda n, t: (proj / f"{n}.part.txt").write_text(t)
    I = {i.name: i for i in hw.items()}
    J.append("  // Electronics in the base.")
    for n, (t, g, c) in ELECTRONICS.items():
        put(n, plain_file(n, t, g, c)); use(n, n); fix(ROOTS[I[n].group], n)
    put("sensor", plain_file("sensor", "Hall sensor DRV5023", 0.2, "#565b64")); put("magnet", plain_file("magnet", "Magnet 6x3 mm", 0.6, "#aeb4bc"))
    put("sensor_bent", plain_file("sensor_bent", "Hall sensor DRV5023, legs bent", 0.2, "#565b64"))
    for n, i in I.items():
        if i.kind in ("sensor", "magnet"):
            use(n, i.kind + ("_bent" if i.data.get("bent") else "")); fix(ROOTS[i.group], n, SHIFT.get(i.group, np.eye(4)) @ C @ i.m)
    J.append("  // The countersunk screws that stay in sight, and the plugs that hide the others.")
    where = {"base": "base", "turret": "shoulder housing", "upper": "upper arm", "fore": "forearm", "wrist": "wrist", "grip": "gripper", "psu": "supply box"}
    for n, (g, k) in trim_jobs().items():
        c = 8 if g == "psu" else sum(i.group == g and i.kind == k for i in I.values())
        if k == "plug":
            put(n, plain_file(n, f"Printed plugs, {where[g]}", 0.3 * c, {"turret": "#565b64", "upper": colour("upper_cover")}.get(g, colour("turret"))).replace('"ABS"', '"PETG"').replace("only the outside size. The weight is typical, not measured.", "drawn together, printed one by one. The weight is estimated."))
        else:
            put(n, plain_file(n, f"Countersunk M3 screws, {where[g]}", 0.6 * c, "#34373d").replace('"ABS"', '"Steel"').replace("only the outside size.", "drawn without threads."))
        use(n, n); fix("base_shell" if g == "psu" else ROOTS[g], n, psu_place() if g == "psu" else None)
    J.append("  // The supply in its box. It stands behind the arm, further away than the arm can reach.")
    m = psu_place()
    for n in PSU:
        _, tn, walls, infill = power.PARTS[n]
        down = np.round(bed_dir(tn), 9) + 0.0
        lo, hi = map(np.array, boxes[n])
        o = (lo + hi) / 2 + down * (hi - lo) / 2
        side = np.eye(3)[np.argmin(abs(down))]
        put(n, "\n".join(["partdown 2", f'part "{n.replace("psu", "supply").replace("_", " ").capitalize()}" {{', '  material "PETG"', f"  made by print(walls: {walls}, infill: {infill})",
            '  or made by print(process: "SLS"), material "PA12"', f'  color "{"#e8e6e1" if n == "psu_sleeve" else "#565b64"}"',
            "  // rough: sized for the usual case of this supply, 215 x 115 x 50 mm, which nobody has measured yet.", f'  body = import("{n}.step")',
            "  frame o = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])", f"  frame print_bed = place(origin: {vec(o)}, z: {vec(down)}, x: {vec(side)})", "}", ""]))
        use(n, n); fix("base_shell", n, m)
    for n, (t, g, c) in SUPPLY.items():
        put(n, plain_file(n, t, g, c)); use(n, n); fix("base_shell", n, m)
    J.append("  // Cables that stay still inside each link.")
    links = {"base": "base", "turret": "shoulder housing", "upper": "upper arm", "fore": "forearm", "wrist": "wrist", "grip": "gripper", "power": "supply box"}
    for g, R in json.loads(cables.ROUTES.read_text()).items():
        T = np.eye(4) if g == "power" else SHIFT.get(g, np.eye(4)) @ C
        for n, x in R.items():
            P = cables.resample(x["points"], x["d"])
            f = f"{g}_{n}_cable"
            t = n.replace("_", " ").capitalize() + (", " if n != "signals" else " and 5 V, ") + links[g]
            put(f, cable_file(t, CABLE_COLOUR.get(n, "#c8453b"), x["d"], [(T @ [*p, 1])[:3] for p in P]))
            use(f, f); fix("base_shell" if g == "power" else ROOTS[g], f, m if g == "power" else None)
    for n, (g, P) in leads().items():
        put(n, cable_file(n.replace("_", " ").capitalize(), "#8d63c7", 1.4, [(SHIFT.get(g, np.eye(4)) @ C @ [*p, 1])[:3] for p in P]))
        use(n, n); fix(ROOTS[g], n)
    for n, (d, c, P) in OUTSIDE.items():
        put(n, cable_file({"supply_lead": "12 V lead", "mains_lead": "Mains lead"}[n], c, d, np.array(P, float))); use(n, n); fix("base_shell", n)
    for n, (o, z, d, l) in PLUGS.items():
        x = (0, 0, 1)
        put(n, "\n".join(["partdown 2", f'part "{n.replace("_", " ").capitalize()}" {{', '  material "ABS"', "  bought", '  color "#565b64"', "  // rough: a plain shape for the plug.",
            f"  sketch s on xy {{ r = circle(d: {num(d)}) }}", f"  body = extrude(s, {num(l)})", "  frame o = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])", "}", ""]))
        a = np.eye(4); a[:3, 3] = o; a[:3, 2] = z; a[:3, 0] = x; a[:3, 1] = np.cross(z, x)
        use(n, n); fix("base_shell", n, a)
    J.append("  // The loops inside the joints. Each fold rolls at half the joint's speed. The two runs are drawn for the opening pose:")
    J.append("  // real wires get longer on one face and shorter on the other as the fold passes, which stiff parts cannot show. The Cables tab does.")
    F0 = asm.frames()
    cables_tab(proj, [n for n in fold_jobs() if boxes[n] is not None])
    for n, (j, k) in fold_jobs().items():
        if boxes[n] is None:
            continue
        f = cables.FOLDS[j]
        own = SHIFT.get(f.own, np.eye(4)) @ C @ f.m
        lk = SHIFT.get(f.link, np.eye(4)) @ C @ np.linalg.inv(F0[f.link]) @ F0[f.own] @ f.m
        put(n, "\n".join(["partdown 2", f'part "{j.capitalize()} cable loop, {("fixed run", "fold", "moving run")[k]}" {{',
            '  material "Silicone rubber" (density: 2500 kg/m3)', "  bought", '  designation ""', '  color "#d9b22f"',
            f'  body = import("{n}.step")', "  frame o = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])", "}", ""]))
        use(n, n)
        if k == 1:
            sg = f.phi(1) - f.phi(0)
            turn(f"r_{n}", ROOTS[f.own], n, own, None, follow(j, sg / 2))
        else:
            fix(ROOTS[f.own if k == 0 else f.link], n, own if k == 0 else lk)


COVERS = ("base_shell", "deck", "turntable", "turret", "turret_back", "shoulder_cap", "upper_link", "upper_cover", "fore_upper", "fore_lower", "elbow_cap",
          "tilt_cap", "tilt_cup", "tilt_collar", "wrist_body", "motor_flange", "nose", "roll_hub", "grip_body", "grip_lid_a", "grip_lid_b", "psu_sleeve", "psu_end", "psu_lid")


def cables_tab(proj, loops):
    """A tab that draws the loops as they really roll: each fold turns half as far as its joint."""
    import cables
    F = asm.frames(**OPEN_POSE)
    flows, rows = [], []
    for j, f in cables.FOLDS.items():
        S = cables.strips(j)
        m = move(0, 0, H) @ C @ F[f.own] @ f.m
        c0, k = f.phi(0), f.phi(1) - f.phi(0)
        big = 2 * (cables.fold_at(f, 0)[1]) - c0            # fold angle = (moving slot + this) / 2
        for row in sorted({s.row for s in S}):          # one drawing for each row, since a tab can hold only twelve
            same = [s for s in S if s.row == row]
            s = same[0]
            n_, end = sum(t.n for t in same), max(t.r + (t.n - 0.5) * t.od for t in same)
            mid, R = cables.level(f, s)
            a0 = f.slot + s.off[0]
            e = f"({num(f.slot + sum(s.off) / 2 + (c0 + big) / 2)}{k / 2:+g} * {j})"
            a1 = f"({num(f.slot + c0 + s.off[1])}{k:+g} * {j})"
            th = f"if(t < 0.45, {num(a0)} + ({e} - {num(a0)}) * t / 0.45, if(t < 0.55, {e}, {e} + ({a1} - {e}) * (t - 0.55) / 0.45))"
            b = "(180 * min(max((t - 0.45) / 0.1, 0), 1))"
            across = f"({num(s.r + s.od / 2)} + u * {num(end - s.r - s.od / 2)})"
            rad, z = (across, f"({num(mid)} - {num(R)} * cos({b}))") if f.side == "face" else (f"({num(mid)} + {num(R)} * cos({b}))", across)
            X, Y = (f"({rad} * cos({th}) - {num(R)} * sin({b}) * sin({th}))", f"({rad} * sin({th}) + {num(R)} * sin({b}) * cos({th}))")
            path = [f"{num(m[i, 3])}" + "".join(f" + {num(m[i, n])} * {v}" for n, v in enumerate((X, Y, z)) if abs(m[i, n]) > 1e-6) for i in range(3)]
            assert max(map(len, path)) < 1000, max(map(len, path))
            flows.append({"path": path, "speed": "20 mm/s", "lines": n_, "on": ROOTS[f.own], "color": CABLE_COLOUR[s.cable]})
        lim = {"base": 165, "shoulder": 110, "elbow": 135, "wrist": 100, "roll": 150}[j]
        rows.append({"name": j.capitalize(), "slider": j, "range": [-lim, lim], "start": OPEN_POSE[j], "value": f"{sum(s.n for s in S)} wires, {{{j}:0}}°", "warn": f"abs({j}) - {lim + 1}"})
    rows[1]["play"] = True
    rows[1]["start"] = -110
    (proj / "cables.tab.txt").write_text(json.dumps({"title": "Cables", "about": "How the wires turn with every joint", "show": "model", "format": "3.156",
        "headline": "Folds roll at half speed",
        "note": "Drawn by formula from the wire sizes and slots. Real wires are springy and wear, so check them by hand.",
        "look": [1, -1.2, 0.7], "faint": list(COVERS), "hide": loops, "rows": rows, "flows": flows}, indent=1))


def main(work):
    step, proj = Path(work) / "step", Path(work) / "project"
    step.mkdir(parents=True, exist_ok=True); proj.mkdir(parents=True, exist_ok=True)
    S = singles()
    S.pop("jaw_b")
    jobs = [("single", n, str(step)) for n in S] + [("shared", n, str(step)) for n in shared()]
    FJ = fold_jobs()
    jobs += [("fold", n, str(step)) for n in FJ] + [("psu", n, str(step)) for n in (*PSU, *SUPPLY)] + [("item", n, str(step)) for n in ELECTRONICS]
    jobs += [("small", n, str(step)) for n in ("sensor", "sensor_bent", "magnet")] + [("trim", n, str(step)) for n in trim_jobs()]
    with mp.get_context("spawn").Pool(4, maxtasksperchild=8) as p:
        boxes = dict(p.imap_unordered(write_step, jobs))
    for n, (g, f, key, r) in S.items():
        down = np.round((C @ r)[:3, :3] @ bed_dir(T[key][1]), 9) + 0.0
        (proj / f"{n}.part.txt").write_text(part_file(n, key, down, boxes[n]))
    for n in shared():
        down = None if n in BOUGHT else bed_dir(T[n][1])
        (proj / f"{n}.part.txt").write_text(part_file(n, n, down, boxes[n]))

    U, J = [], []
    use = lambda inst, file: U.append(f'  use {inst} = part("{file}.part")')
    same = "same_way: true"
    fix = lambda p, i, m=None, extra="": J.append(f"  joint j_{i} = fixed({p}.o, {i}.o, {same}" + (f", offset_a: {at(m)}" if m is not None else "") + ")")
    turn = lambda j, p, i, ma, mb, opt: J.append(
        f"  joint {j} = revolute({p}.o, {i}.o, {same}, {opt}, offset_a: {at(ma)}" + (f", offset_b: {at(mb)}" if mb is not None else "") + ")")

    def axes(origin, z, x):
        m = np.eye(4); m[:3, 3] = origin; m[:3, 2] = z; m[:3, 0] = x; m[:3, 1] = np.cross(z, x)
        return m
    use("base_shell", "base_shell")
    for g in ("turret", "upper", "fore", "wrist", "grip"):
        use(ROOTS[g], ROOTS[g])
    J.append("  // The five joints. Positive turns left at the base, and leans or bends forward and down.")
    Y, X, Z = [0, 1, 0], [1, 0, 0], [0, 0, 1]
    AT = OPEN_POSE
    follow = lambda j, r: f"follows: {j}, ratio: {num(r)}, at: {num((AT[j] * r) % 360)} deg"
    lim = lambda j: "limit: {}..{} deg".format(*arm.LIMITS[j])
    turn("base", "base_shell", "turret", axes([0, 0, H], Z, X), None, lim("base") + f", at: {AT['base']} deg")
    turn("shoulder", "turret", "upper_link", axes([0, 0, 0], Y, Z), axes([0, 0, 0], Y, X), lim("shoulder") + f", at: {AT['shoulder']} deg")
    turn("elbow", "upper_link", "fore_upper", axes([L1, 0, 0], Y, X), axes([0, 0, 0], Y, X), lim("elbow") + f", at: {AT['elbow']} deg")
    turn("wrist", "fore_upper", "wrist_body", axes([L2, 0, 0], Y, X), axes([0, 0, 0], Y, X), lim("wrist") + f", at: {AT['wrist']} deg")
    turn("roll", "wrist_body", "roll_hub", axes([0, 0, 0], X, Y), axes([0, 0, 0], X, Y), lim("roll") + f", at: {AT['roll']} deg")
    J.append("  // Each printed part screwed to its link.")
    for n, (g, f, key, r) in S.items():
        if n in ROOTS.values() or n in ("jaw_a", "grip_pinion"):
            continue
        use(n, n)
        fix(ROOTS[g], n)
    J.append("  // The gripper: the servo's pinion moves both jaws.")
    use("jaw_a", "jaw_a"); use("jaw_b", "jaw_a"); use("grip_pinion", "grip_pinion"); use("servo", "servo"); use("roll_motor", "motor"); use("nose_bearing", "bearing_6806")
    G = C[:3, :3]
    na = G @ [0, -1, 0]; nb = G @ [0, 1, 0]
    J.append(f"  joint grip = prismatic(roll_hub.o, jaw_a.o, {same}, limit: 0..20, at: 6, offset_a: {at(axes([0,0,0], na, X))}, offset_b: {at(axes([0,0,0], na, X))})")
    half = C @ rot([1, 0, 0], 180) @ np.linalg.inv(C)
    b0 = np.linalg.inv(half) @ axes([0, 0, 0], nb, X)
    J.append(f"  joint grip_other = prismatic(roll_hub.o, jaw_b.o, {same}, follows: grip, ratio: 1, at: 6, offset_a: {at(axes([0,0,0], nb, X))}, offset_b: {at(b0)})")
    J.append(f"  joint grip_drive = revolute(roll_hub.o, grip_pinion.o, {same}, follows: grip, per_turn: {num(math.pi * arm.GM * arm.GT)}, at: {num(6 * 360 / (math.pi * arm.GM * arm.GT))} deg, offset_a: {at(axes([0,0,0], X, Y))}, offset_b: {at(axes([0,0,0], X, Y))})")
    fix("roll_hub", "servo", C)
    mot = C @ move(20) @ rot([1, 0, 0], asm.ROLL_PLUG) @ rot([0, 1, 0], 90) @ rot([0, 0, 1], 90)
    fix("wrist_body", "roll_motor", mot)
    fix("wrist_body", "nose_bearing", C @ move(35.4) @ rot([0, 1, 0], 90))

    J.append("  // The gearboxes. Inner parts turn at their real speeds.")
    for tag, own, link, joint, sgn, f, back in (
            ("base", "base", "turret", "base", 1, move(z=H) @ C @ move(y=asm.BY) @ UP, C @ move(y=asm.BY) @ UP),
            ("shoulder", "turret", "upper", "shoulder", -1, C @ move(z=asm.ZL), None),
            ("elbow", "fore", "upper", "elbow", 1, C @ move(z=asm.ZM), C @ move(L1, 0, asm.ZM)),
            ("tilt", "fore", "wrist", "wrist", -1, C @ move(L2, 0, asm.ZS), C @ move(0, 0, asm.ZS))):
        size, short = SIZES[tag], SHORT[tag]
        back = f if back is None else back
        zs, b1, b2, fc, e = size.z()
        big = size.bearing[0] == 50
        o, l = ROOTS[own], ROOTS[link]
        use(f"{tag}_motor", "motor"); fix(o, f"{tag}_motor", f @ rot([0, 0, 1], asm.PLUG[tag]))
        use(f"{tag}_bearing_a", "bearing_6810" if big else "bearing_6806"); fix(o, f"{tag}_bearing_a", f @ move(z=b1))
        use(f"{tag}_bearing_b", "bearing_6810" if big else "bearing_6806"); fix(o, f"{tag}_bearing_b", f @ move(z=b2))
        sp = {"shoulder": "bearing_spacer_6810_shoulder", "tilt": "bearing_spacer_6806"}.get(tag, "bearing_spacer_6810")
        use(f"{tag}_spacer", sp); fix(o, f"{tag}_spacer", f @ move(z=b1 + size.bearing[2]))
        use(f"{tag}_sleeve", "journal_sleeve_6810" if big else "journal_sleeve_6806"); fix(l, f"{tag}_sleeve", back @ move(z=b2 + size.bearing[2]))
        rate = size.ratio
        use(f"{tag}_sun", f"{short}_sun")
        turn(f"r_{tag}_sun", o, f"{tag}_sun", f, None, follow(joint, sgn * rate))
        for i, (m, sn, pl, rg) in enumerate(size.stages):
            rate /= 1 + rg / sn
            last = i == len(size.stages) - 1
            c = f"{tag}_output" if last else f"{tag}_carrier"
            use(c, f"{short}_output" if last else f"{short}_carrier_1")
            if last:
                fix(l, c, back)
            else:
                turn(f"r_{c}", o, c, f, None, follow(joint, sgn * rate))
            for k in range(3):
                a = 120 * k
                x, y = act.polar(act.dist(size.stages[i]), a)
                p, q = f"{tag}_planet_{i+1}_{k}", f"{tag}_pin_{i+1}_{k}"
                use(p, f"{short}_planet" if short == "wrist" else f"{short}_planet_{i+1}")
                turn(f"r_{p}", c, p, move(x, y) @ rot([0, 0, 1], 180 / pl + a - a * rg / pl), None,
                     follow(joint, -sgn * rate * rg / pl))
                for w, h in enumerate(act.needles(size, i)):
                    use(f"{tag}_needle_{i+1}_{k}_{w}", "needle"); fix(p, f"{tag}_needle_{i+1}_{k}_{w}", move(z=h))
                n = {"shoulder": "pin_30", "tilt": "pin_20"}.get(tag, "pin_25") if last else "pin_15"
                use(q, n); fix(c, q, move(x, y, zs[i][3] - 0.1 - int(n[4:])))
    extras(proj, boxes, use, fix, turn, follow, U, J)
    J.append("  // The hub grips the flat of the motor's shaft, which the model leaves standing still.")
    J.append("  fit shaft_grip = pressed(roll_motor, roll_hub, by: 0.5)")
    for t in SIZES:
        J.append(f"  fit {t}_shaft_grip = pressed({t}_motor, {t}_sun, by: 0.5)")
    poses = ["  pose straight_out = [shoulder: 90 deg, elbow: 0 deg, wrist: 0 deg]",
             "  pose parked = [base: 0 deg, shoulder: -110 deg, elbow: 135 deg, wrist: -100 deg]"]
    (proj / "main.asm.txt").write_text("\n".join(["partdown 2", 'assembly "Large robotic arm" {', *U, *J, *poses, "}", ""]))
    (proj / "design.json").write_text(json.dumps({"v": 1, "createdOnFiles": {"v": 1, "at": "2026-12-23T04:50:00Z"}, "title": "Large robotic arm",
        "units": "engineering", "up": "z", "couldInjure": True, "suggest": [
            {"title": "Build it", "about": "Print, buy and assemble the arm"}]}, indent=1))
    print(len(U), "parts placed,", len(jobs), "shapes")


if __name__ == "__main__":
    main(sys.argv[1])
