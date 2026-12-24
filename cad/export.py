"""Write print-ready STLs (already the right way up), a STEP of every part, and the print list."""
import csv
import math
import multiprocessing as mp
import sys
from pathlib import Path
import numpy as np

ROOT = Path(__file__).parent.parent
FLIP, STAND, NOSE_DOWN, KEEP = ("x", 180), ("y", -90), ("y", 90), None
# file: (how to build, turn, quantity, folder, walls, infill %, supports)
T = {
    "fit_coupon": ("arm.fit_coupon()", KEEP, 1, "0-test-first", 4, 30, ""),
    "gear_test": ("act.gear_test()", KEEP, 1, "0-test-first", 6, 40, ""),
    # gearboxes
    "shoulder_gearbox": ("arm.shoulder_body()", KEEP, 1, "1-gearboxes", 5, 40, ""),
    "shoulder_sun": ("act.sun(L)", KEEP, 1, "1-gearboxes", 6, 100, ""),
    "shoulder_planet_1": ("act.planet(L, 0)", KEEP, 3, "1-gearboxes", 5, 60, ""),
    "shoulder_carrier_1": ("act.carrier(L, 0)", KEEP, 1, "1-gearboxes", 6, 100, ""),
    "shoulder_planet_2": ("act.planet(L, 1)", FLIP, 3, "1-gearboxes", 6, 100, ""),
    "shoulder_output": ("act.carrier(L, 1)", KEEP, 1, "1-gearboxes", 6, 100, ""),
    "medium_gearbox_base": ("act.body(M)", KEEP, 1, "1-gearboxes", 5, 40, ""),
    "medium_gearbox_elbow": ("arm.elbow_body()", KEEP, 1, "1-gearboxes", 5, 25, ""),
    "medium_sun": ("act.sun(M)", KEEP, 2, "1-gearboxes", 6, 100, ""),
    "medium_planet_1": ("act.planet(M, 0)", KEEP, 6, "1-gearboxes", 5, 60, ""),
    "medium_carrier_1": ("act.carrier(M, 0)", KEEP, 2, "1-gearboxes", 6, 100, ""),
    "medium_planet_2": ("act.planet(M, 1)", FLIP, 6, "1-gearboxes", 6, 100, ""),
    "medium_output": ("act.carrier(M, 1)", KEEP, 2, "1-gearboxes", 6, 100, ""),
    "wrist_gearbox": ("act.body(S)", KEEP, 1, "1-gearboxes", 5, 25, ""),
    "wrist_sun": ("act.sun(S)", KEEP, 1, "1-gearboxes", 6, 100, ""),
    "wrist_planet": ("act.planet(S, 0)", KEEP, 3, "1-gearboxes", 5, 60, ""),
    "wrist_output": ("act.carrier(S, 0)", KEEP, 1, "1-gearboxes", 6, 60, ""),
    "bearing_spacer_6810": None, "journal_sleeve_6810": None, "bearing_spacer_6806": None, "journal_sleeve_6806": None,
    # base
    "floor": ("arm.floor()", KEEP, 1, "2-base", 4, 25, ""),
    "base_shell": ("arm.base_shell()", FLIP, 1, "2-base", 4, 15, ""),
    "rear_panel": ("arm.rear_panel()", STAND, 1, "2-base", 4, 30, ""),
    "deck": ("arm.deck()", FLIP, 1, "2-base", 6, 80, ""),
    "base_stop": ("arm.base_stop()", KEEP, 1, "2-base", 6, 100, ""),
    # turret
    "turntable": ("arm.turntable()", FLIP, 1, "3-shoulder", 6, 100, ""),
    "turret": ("arm.turret()", FLIP, 1, "3-shoulder", 5, 35, ""),
    "turret_back": ("arm.turret_back()", KEEP, 1, "3-shoulder", 4, 15, ""),
    "shoulder_cap": ("arm.shoulder_cap()", FLIP, 1, "3-shoulder", 5, 40, ""),
    "shoulder_stop": ("arm.shoulder_stop()", KEEP, 1, "3-shoulder", 6, 100, ""),
    # upper arm
    "upper_link": ("arm.upper_link()", FLIP, 1, "4-upper-arm", 9, 25, ""),
    "upper_cover": ("arm.upper_cover()", FLIP, 1, "4-upper-arm", 3, 15, ""),
    # forearm
    "fore_upper": ("arm.fore_upper()", FLIP, 1, "5-forearm", 5, 40, ""),
    "fore_lower": ("arm.fore_lower()", KEEP, 1, "5-forearm", 5, 40, ""),
    "elbow_cap": ("arm.elbow_cap()", FLIP, 1, "5-forearm", 5, 25, ""),
    "elbow_stop": ("arm.elbow_stop()", KEEP, 1, "5-forearm", 6, 100, ""),
    "tilt_cup": ("arm.tilt_cup()", KEEP, 1, "5-forearm", 3, 15, ""),
    "tilt_cap": ("arm.tilt_cap()", FLIP, 1, "5-forearm", 4, 25, ""),
    "tilt_collar": ("arm.tilt_collar()", KEEP, 1, "5-forearm", 4, 60, ""),
    # wrist and gripper
    "wrist_body": ("arm.wrist_body()", STAND, 1, "6-wrist-gripper", 4, 25, "yes"),
    "motor_flange": ("arm.motor_flange()", STAND, 1, "6-wrist-gripper", 5, 60, ""),
    "nose": ("arm.nose()", NOSE_DOWN, 1, "6-wrist-gripper", 4, 30, ""),
    "roll_hub": ("arm.roll_hub()", STAND, 1, "6-wrist-gripper", 6, 60, ""),
    "grip_body": ("arm.grip_body()", STAND, 1, "6-wrist-gripper", 4, 25, "yes"),
    "grip_lid": ("arm.grip_lid()", NOSE_DOWN, 2, "6-wrist-gripper", 5, 60, ""),
    "grip_pinion": ("arm.grip_pinion()", KEEP, 1, "6-wrist-gripper", 6, 100, ""),
    "jaw": ("arm.jaw().mirror('XZ')", KEEP, 2, "6-wrist-gripper", 5, 80, "yes"),
    "plug_large": ("arm.plug()", KEEP, 10, "6-wrist-gripper", 3, 20, ""),
    "plug_wrist": ("arm.plug(l=3)", KEEP, 4, "6-wrist-gripper", 3, 20, ""),
    "plug_back": ("arm.plug(**arm.PLUG_BACK)", KEEP, 7, "6-wrist-gripper", 3, 20, ""),
    "plug_small": ("arm.plug(**arm.PLUG_FORE)", KEEP, 7, "6-wrist-gripper", 3, 20, ""),
}
for n, f, z, q in (("bearing_spacer_6810", "bearing_spacer(M)", 0, 2), ("bearing_spacer_6810_shoulder", "bearing_spacer(L)", 0, 1),
                   ("journal_sleeve_6810", "journal_sleeve(M)", 0, 3), ("bearing_spacer_6806", "bearing_spacer(S)", 0, 1),
                   ("journal_sleeve_6806", "journal_sleeve(S)", 0, 1)):
    T[n] = (f"act.{f}", KEEP, q, "1-gearboxes", 5, 100, "")
# the planets again in the fits that the model does not use; print these instead if gear_test says so
import shapes
SPARE = {f"{n}_fit{f}": (T[n][0][:-1] + f", {f})", *T[n][1:3], f"1-gearboxes-other-fits/fit-{f}", *T[n][4:])
         for f in shapes.FITS if f != shapes.FIT for n in T if "planet" in n}
LAYER = {"shoulder_carrier_1": 0.12, "medium_carrier_1": 0.12, "shoulder_output": 0.12, "medium_output": 0.12}     # mm; every other part is 0.2
RHO = 1.27e-3            # g/mm3, PETG


def flat(t):
    """Drop to the bed and turn about the vertical axis to the smallest square footprint."""
    best = None
    for a in range(0, 90, 3):
        r = np.radians(a)
        x = t.vertices[:, 0] * np.cos(r) - t.vertices[:, 1] * np.sin(r)
        y = t.vertices[:, 0] * np.sin(r) + t.vertices[:, 1] * np.cos(r)
        m = max(np.ptp(x), np.ptp(y))
        if best is None or m < best[0] - 0.5:
            best = (m, a)
    import trimesh
    t.apply_transform(trimesh.transformations.rotation_matrix(np.radians(best[1]), [0, 0, 1]))
    lo, hi = t.bounds
    t.apply_translation([-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]])
    return t


def mass(t, walls, infill):
    """walls x 0.42 mm on upright faces, five 0.2 mm layers on flat ones, infill in between."""
    solid = abs(t.volume)
    level = np.abs(t.face_normals[:, 2]) > 0.7
    skin = min(solid, t.area_faces[~level].sum() * walls * 0.42 * 0.92 + t.area_faces[level].sum() * 0.95)
    return RHO * (skin + (solid - skin) * infill / 100)


def job(n):
    import trimesh
    import actuator as act
    import arm
    import cadquery as cq
    from meshes import to_trimesh
    src, turn, q, folder, walls, infill, sup = (T | SPARE)[n]
    s = eval(src, dict(act=act, arm=arm, L=act.LARGE, M=act.MEDIUM, S=act.SMALL))
    d = ROOT / "step"
    d.mkdir(exist_ok=True)
    cq.exporters.export(s, str(d / f"{n}.step"))
    t = to_trimesh(s, 0.02, 0.12)
    if turn:
        ax = {"x": [1, 0, 0], "y": [0, 1, 0]}[turn[0]]
        t.apply_transform(trimesh.transformations.rotation_matrix(np.radians(turn[1]), ax))
    t = flat(t)
    out = ROOT / "stl" / folder
    out.mkdir(parents=True, exist_ok=True)
    name = f"{n}_x{q}" if q > 1 else n
    t.export(out / f"{name}.stl")
    lo, hi = t.bounds
    # area touching the bed shows a part lying the wrong way up
    fz = t.triangles[:, :, 2].max(axis=1) < 0.01
    foot = t.area_faces[fz].sum()
    return dict(file=f"{folder}/{name}.stl", qty=q, size="x".join(f"{v:.0f}" for v in hi - lo), walls=walls, infill=infill,
                supports=sup, layer=LAYER.get(n, 0.2), grams_each=round(mass(t, walls, infill), 1), watertight=t.is_watertight,
                fits=bool(max(hi[:2] - lo[:2]) <= 252 and hi[2] <= 250), bed_cm2=round(foot / 100, 1),
                bodies=len(t.split(only_watertight=False)))


if __name__ == "__main__":
    with mp.get_context("spawn").Pool(3, maxtasksperchild=6) as p:
        rows = sorted(p.map(job, [*T, *SPARE], chunksize=1), key=lambda r: r["file"])
    bad = [r for r in rows if not (r["watertight"] and r["fits"] and r["bodies"] == (15 if "gear_test" in r["file"] else 1))]
    keep = ["file", "qty", "size", "layer", "walls", "infill", "supports", "grams_each"]
    with open(ROOT / "docs" / "print-list.csv", "w", newline="") as f:
        w = csv.DictWriter(f, keep, extrasaction="ignore"); w.writeheader(); w.writerows(rows)
    for r in rows:
        print(r["file"], r["qty"], r["size"], r["grams_each"], "bed", r["bed_cm2"])
    rows = [r for r in rows if "other-fits" not in r["file"]]
    print(f"{len(rows)} files, {sum(r['qty'] for r in rows)} pieces, {sum(r['qty']*r['grams_each'] for r in rows)/1000:.2f} kg")
    print("PROBLEMS:", bad or "none")
    sys.exit(bool(bad))
