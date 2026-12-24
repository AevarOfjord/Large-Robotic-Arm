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


def write_step(job):
    import cadquery as cq
    kind, n, out = job
    if kind == "shared":
        s = shared()[n]()
    else:
        g, f, _, _ = singles()[n]
        s = apply(f(), SHIFT.get(g, np.eye(4)) @ C)
    if s.solids().size() != 1:
        raise SystemExit(f"{n} is {s.solids().size()} solids")
    s = cq.Workplane(obj=s.solids().val())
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


def main(work):
    step, proj = Path(work) / "step", Path(work) / "project"
    step.mkdir(parents=True, exist_ok=True); proj.mkdir(parents=True, exist_ok=True)
    S = singles()
    S.pop("jaw_b")
    jobs = [("single", n, str(step)) for n in S] + [("shared", n, str(step)) for n in shared()]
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
    AT = {"base": 0, "shoulder": 20, "elbow": 80, "wrist": 45, "roll": 0}      # opening pose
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
        use(f"{tag}_motor", "motor"); fix(o, f"{tag}_motor", f)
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
