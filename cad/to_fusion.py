"""Hand the arm to Fusion: one STEP file per different part, and a list of where each one goes and how it moves.

python to_fusion.py OUT       writes OUT/*.step and OUT/arm.json
fusion_build.py then builds the assembly inside Fusion from that folder. Z is up and the table is at z = 0.
"""
import json
import math
import multiprocessing as mp
import re
import sys
from pathlib import Path
import numpy as np
import actuator as act
import arm
import assembly as asm
import hardware as hw
from actuator import LARGE, MEDIUM, SMALL
from arm import L1, L2
from render import colour
from to_builds import C, UP, move, rot, shared, singles

W = move(z=-arm.TABLE_Y) @ C                 # CAD world to Fusion world
F = asm.frames()
TITLE = {"base": "Base", "turret": "Turret", "upper": "Upper arm", "fore": "Forearm", "wrist": "Wrist", "grip": "Gripper"}
SIZES = {"base": MEDIUM, "shoulder": LARGE, "elbow": MEDIUM, "tilt": SMALL}
SHORT = {"base": "medium", "shoulder": "shoulder", "elbow": "medium", "tilt": "wrist"}
METAL, BRASS, BLACK = "#b8bec6", "#c9a24a", "#30343b"
STATIC_BOUGHT = {"motor": "NEMA 17 motor 17HS4401", "motor_b": "NEMA 17 motor 17HS4401 (shaft turned)", "motor_c": "NEMA 17 motor 17HS4401 (shaft turned 90)", "motor_d": "NEMA 17 motor 17HS4401 (shaft turned 180)", "bearing_6810": "Bearing 6810, 50x65x7", "bearing_6806": "Bearing 6806, 30x42x7",
                 "pin_15": "Steel dowel pin 5x15", "pin_20": "Steel dowel pin 5x20", "pin_25": "Steel dowel pin 5x25", "pin_30": "Steel dowel pin 5x30",
                 "needle": "Needle bearing HK0509, 5x9x9"}


SHAFT = {0: "motor", 270: "motor_b", 90: "motor_c", 180: "motor_d"}       # degrees the shaft is turned against the connector


def shelf(file, title):
    """The Fusion folder that a part's own file goes in."""
    if "motor" in file and "NEMA" in title:
        return "Motors"
    if "bearing" in title.lower() and "Bearing" in title or title.startswith("Needle bearing"):
        return "Bearings"
    if any(w in title for w in ("sensor", "servo", "Controller", "fan", "converter", "stop button", "Stop button", "socket", "switch")):
        return "Electronics"
    if title[0] == "M" or title.startswith(("Steel", "Magnet")):
        return "Hardware"
    return "3D print"


def item_file(i):
    if i.kind == "pin":
        return f"pin_{i.length:g}"
    if i.data.get("bent"):
        return "hall_sensor_legs_bent"
    return re.sub(r"[^a-z0-9]+", "_", i.label.lower()).strip("_") if i.kind != "plug" else "plug_" + (i.name.startswith("wrist") and "wrist" or i.name.startswith("forearm") and "small" or i.data and "back" or i.name.startswith("back") and "large_dark" or "large")


def item_colour(i):
    n = i.name
    if i.kind == "plug":
        return {"plug_back": BLACK, "plug_large_dark": BLACK, "plug_large": colour("jaw_a")}.get(item_file(i), "#e8eaed")
    if i.kind == "countersunk":
        return "#26282c"
    if i.kind == "insert":
        return BRASS
    return {"sensor": BLACK, "other": {"servo": "#4878c8", "controller": "#1f7a4d", "stop_button": "#c8202c", "nose_bearing": METAL}.get(n, BLACK)}.get(i.kind, METAL)


def build_list():
    """parts: file -> title, colour; places: file, group or None for a part with its own joint, matrix in CAD world."""
    parts, places = {}, []

    def put(file, title, col, group, m, inst=None, folder=None):
        parts.setdefault(file, dict(title=title, colour=col, shelf=shelf(file, title)))
        places.append(dict(file=file, group=group, inst=inst or file, m=(W @ m).tolist(), folder=folder))
    moving = {"jaw_a", "jaw_b", "grip_pinion"}
    for n, (g, f, key, r) in singles().items():
        if n == "jaw_b":
            put("jaw", "jaw", colour("jaw_a"), None, F[g] @ rot([1, 0, 0], 180), "jaw_b")
        elif n == "jaw_a":
            put("jaw", "jaw", colour(n), None, F[g], n)
        elif n == "grip_lid_b":
            put("grip_lid", "grip_lid", colour("grip_lid_a"), g, F[g] @ rot([1, 0, 0], 180), n, "Printed")
        elif n == "grip_lid_a":
            put("grip_lid", "grip_lid", colour(n), g, F[g], n, "Printed")
        else:
            put(key, key, colour(n), None if n in moving else g, F[g], n, "Printed")
    seen = {}
    for i in hw.items():
        if i.name == "nose_bearing":        # the same bearing as in the wrist gearbox
            put("bearing_6806", STATIC_BOUGHT["bearing_6806"], METAL, "wrist", F["wrist"] @ move(35.4) @ rot([0, 1, 0], 90), i.name, "Hardware")
            continue
        seen.setdefault(item_file(i), i)
        title = i.label + (", legs bent" if i.data.get("bent") else "") if i.kind != "plug" else item_file(i)
        if title.startswith("("):
            title = {"stop_button_nut": "Stop button nut", "power_socket_nut": "Power socket nut"}[i.name]
        file = item_file(i) if not i.label.startswith("(") else i.name
        if file == i.name:
            seen[file] = i
        put(file, title, item_colour(i), i.group, F[i.group] @ i.m, i.name,
            "Printed" if i.kind == "plug" else "Electronics" if i.kind in ("sensor", "other") and "bearing" not in i.name else "Hardware")
    for file in [k for k in seen if k.startswith("comes_with")]:
        seen.pop(file)
    pr = {"sun": "sun", "sleeve": "sleeve"}
    joints = []
    for tag, own, link, joint, sgn, f in (("base", "base", "turret", "base", 1, move(y=asm.BY) @ UP), ("shoulder", "turret", "upper", "shoulder", -1, move(z=asm.ZL)),
                                          ("elbow", "fore", "upper", "elbow", 1, move(z=asm.ZM)), ("tilt", "fore", "wrist", "wrist", -1, move(L2, 0, asm.ZS))):
        size, short = SIZES[tag], SHORT[tag]
        zs, b1, b2, fc, e = size.z()
        big = size.bearing[0] == 50
        o = F[own] @ f
        bg = np.linalg.inv(F[own]) @ F[link]
        phi = 90 if tag == "shoulder" else 0                      # the output's own turn in the zero pose
        th = [phi]
        for m, sn, pl, rg in size.stages[:0:-1]:
            th.insert(0, th[0] * (1 + rg / sn))
        sun_turn = th[0] * (1 + size.stages[0][3] / size.stages[0][1])
        plug = asm.PLUG[tag]                                       # which way its connector faces
        mfile = SHAFT[round(sun_turn - plug) % 360]                # the same motor with its shaft turned to suit
        hardware = lambda *a, inst: put(*a, inst, "Gearbox")
        put(mfile, STATIC_BOUGHT[mfile], "#30343b", own, o @ rot([0, 0, 1], plug), f"{tag}_motor", "Gearbox")
        bf = "bearing_6810" if big else "bearing_6806"
        put(bf, STATIC_BOUGHT[bf], METAL, own, o @ move(z=b1), f"{tag}_bearing_a", "Gearbox")
        put(bf, STATIC_BOUGHT[bf], METAL, own, o @ move(z=b2), f"{tag}_bearing_b", "Gearbox")
        sp = {"shoulder": "bearing_spacer_6810_shoulder", "tilt": "bearing_spacer_6806"}.get(tag, "bearing_spacer_6810")
        put(sp, sp, "#8d949e", own, o @ move(z=b1 + size.bearing[2]), f"{tag}_spacer", "Gearbox")
        sl = "journal_sleeve_6810" if big else "journal_sleeve_6806"
        put(sl, sl, "#8d949e", link, o @ move(z=b2 + size.bearing[2]), f"{tag}_sleeve", "Gearbox")
        put(f"{short}_sun", f"{short}_sun", "#e07b39", None, o @ rot([0, 0, 1], sun_turn), f"{tag}_sun")
        rate = size.ratio
        joints.append(dict(name=f"{tag} sun", a=own, b=f"{tag}_sun", at=(W @ o).tolist(), follows=joint, ratio=sgn * rate))
        for i, (m, sn, pl, rg) in enumerate(size.stages):
            rate /= 1 + rg / sn
            last = i == len(size.stages) - 1
            cf = f"{short}_output" if last else f"{short}_carrier_1"
            ci = f"{tag}_output" if last else f"{tag}_carrier"
            holder = link if last else ci
            if last:       # bolted to the next link in that link's own zero, not turned with it
                back = {"base": move(y=asm.BY) @ UP, "shoulder": move(z=asm.ZL), "elbow": move(L1, 0, asm.ZM), "tilt": move(0, 0, asm.ZS)}[tag]
                put(cf, cf, "#5f7fa8", link, F[link] @ back, ci, "Gearbox")
            else:
                put(cf, cf, "#5f7fa8", None, o @ rot([0, 0, 1], th[i]), ci)
                joints.append(dict(name=f"{tag} carrier", a=own, b=ci, at=(W @ o).tolist(), follows=joint, ratio=sgn * rate))
            for k in range(3):
                a = 120 * k + th[i]
                x, y = act.polar(act.dist(size.stages[i]), a)
                p = f"{tag}_planet_{i + 1}_{k + 1}"
                pf = f"{short}_planet" if short == "wrist" else f"{short}_planet_{i + 1}"
                put(pf, pf, "#d9dde2", None, o @ move(x, y) @ rot([0, 0, 1], 180 / pl + a - a * rg / pl), p)
                joints.append(dict(name=f"{tag} planet {i + 1}.{k + 1}", a=holder, b=p, at=(W @ o @ move(x, y)).tolist(), follows=joint, ratio=-sgn * rate * rg / pl))
                for w, h in enumerate(act.needles(size, i), 1):         # they turn with their planet
                    put("needle", STATIC_BOUGHT["needle"], METAL, f"with:{p}", o @ move(x, y, h), f"{tag}_needle_{i + 1}_{k + 1}_{w}", "Gearbox")
                n = {"shoulder": "pin_30", "tilt": "pin_20"}.get(tag, "pin_25") if last else "pin_15"
                # pins of a floating carrier travel with it
                put(n, STATIC_BOUGHT[n], METAL, holder if last else f"with:{ci}", o @ move(x, y, zs[i][3] - 0.1 - int(n[4:])), f"{tag}_pin_{i + 1}_{k + 1}", "Gearbox")
    m = F["wrist"] @ move(20) @ rot([1, 0, 0], asm.ROLL_PLUG) @ rot([0, 1, 0], 90) @ rot([0, 0, 1], 90)
    put("motor_b", STATIC_BOUGHT["motor_b"], "#30343b", "wrist", m, "roll_motor", "Hardware")
    ax = lambda g, m: (W @ F[g] @ m).tolist()
    main = [dict(name="base", a="base", b="turret", at=ax("base", UP), limit=arm.LIMITS["base"], sense=1),
            dict(name="shoulder", a="turret", b="upper", at=ax("turret", np.eye(4)), limit=arm.LIMITS["shoulder"], sense=-1),
            dict(name="elbow", a="upper", b="fore", at=ax("upper", move(L1)), limit=arm.LIMITS["elbow"], sense=-1),
            dict(name="wrist", a="fore", b="wrist", at=ax("fore", move(L2)), limit=arm.LIMITS["wrist"], sense=-1),
            dict(name="roll", a="wrist", b="grip", at=ax("wrist", rot([0, 1, 0], 90)), limit=arm.LIMITS["roll"], sense=1)]
    slide = [dict(name="jaw a", b="jaw_a", at=ax("grip", rot([1, 0, 0], 90)), limit=[0, arm.STROKE]),
             dict(name="jaw b", b="jaw_b", at=ax("grip", rot([1, 0, 0], -90)), limit=[0, arm.STROKE]),]
    pin = dict(name="pinion", b="grip_pinion", at=ax("grip", rot([0, 1, 0], 90)), per_mm=360 / (math.pi * arm.GM * arm.GT))
    return parts, places, seen, dict(titles=TITLE, main=main, gears=joints, slide=slide, pinion=pin)


def write(job):
    import cadquery as cq
    name, out = job
    _, _, seen, _ = build_list()
    if name in seen:
        s = hw.shape(seen[name])
    elif name in SHAFT.values():
        s = act.motor(next(k for k, v in SHAFT.items() if v == name))
    elif name.startswith("pin_"):
        s = act.cyl(5, 0, int(name[4:])).faces("<Z or >Z").edges().chamfer(0.4)
    elif name in shared():
        s = shared()[name]()
    else:
        key = {v[2]: k for k, v in singles().items() if k not in ("jaw_b", "grip_lid_b")}
        s = singles()[key[name]][1]()
    cq.exporters.export(cq.Workplane(obj=s.val() if s.solids().size() > 1 else s.solids().val()), str(Path(out) / f"{name}.step"))
    return name, s.solids().size()


if __name__ == "__main__":
    out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
    parts, places, seen, joints = build_list()
    with mp.get_context("spawn").Pool(4, maxtasksperchild=12) as p:
        for n, k in p.imap_unordered(write, [(n, str(out)) for n in parts]):
            if k != 1:
                print("NOTE", n, "is", k, "solids")
    (out / "arm.json").write_text(json.dumps(dict(parts=parts, places=places, joints=joints)))
    print(len(parts), "different parts,", len(places), "placed,", sum(f.stat().st_size for f in out.glob("*.step")) // 1000, "kB")
