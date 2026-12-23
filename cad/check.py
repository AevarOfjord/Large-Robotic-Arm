"""Checks the shoulder: gear mesh through a full tooth cycle, part collisions, bed fit."""
import sys
from pathlib import Path
import numpy as np
import trimesh
import shoulder as s
from gears import gear, place

bad = 0


def report(ok, msg):
    global bad
    bad += not ok
    print(("ok   " if ok else "FAIL ") + msg)


def mesh(z_a, m, z_b, deg_a, deg_b, c, direction, name):
    """Turn the pair together; b must never overlap a, and must have small play."""
    a, b = gear(z_a, m, s.SHIFT, s.THIN), gear(z_b, m, -s.SHIFT, s.THIN)
    x, y = c * np.cos(np.radians(direction)), c * np.sin(np.radians(direction))
    worst, plays = 0, []
    for f in np.linspace(0, 1, 25):
        da = deg_a + f * 360 / z_a
        db = deg_b - f * 360 / z_b
        A = place(a, da)
        worst = max(worst, A.intersection(place(b, db, x, y)).area)
        hit = []
        for sg in (1, -1):
            lo, hi = 0, 2.0
            for _ in range(16):
                mid = (lo + hi) / 2
                if A.intersection(place(b, db + sg * mid, x, y)).area > 1e-4:
                    hi = mid
                else:
                    lo = mid
            hit.append(lo)
        plays.append(sum(hit))
    report(worst < 1e-3, f"{name}: worst tooth overlap {worst:.5f} mm2 over one tooth cycle")
    report(0.01 < min(plays) and max(plays) < 0.6,
           f"{name}: free play {min(plays):.3f} to {max(plays):.3f} deg at the larger gear")
    return max(plays)


p2 = mesh(s.Z3, s.M2, s.Z4, s.MID_DEG, s.OUT_DEG, s.C2, 90, "stage 2")
p1 = mesh(s.Z1, s.M1, s.Z2, s.PIN_DEG, s.MID_DEG, s.C1, 180, "stage 1")
total = p2 + p1 * s.Z3 / s.Z4
print(f"     designed backlash at the joint {total:.2f} deg = {total*60:.0f} arcmin")

parts = s.parts()
b608 = lambda z, at: s.cyl(21.98, z, z + 7, at).cut(s.cyl(8, z, z + 7, at))
hw = {"bearing_mid_a": b608(-7, s.MID), "bearing_mid_b": b608(s.GAP, s.MID),
      "bearing_out_a": b608(s.G2[0], (0, 0)), "bearing_out_b": b608(s.LINK[1] - 7, (0, 0)),
      "bolt_out": s.cyl(8, -12, s.GAP + 12), "bolt_mid": s.cyl(8, -9, s.GAP + 9, s.MID),
      "washer_mid": s.cyl(16, 0, 1.6, s.MID).cut(s.cyl(8.4, 0, 1.6, s.MID)),
      "motor_body": s.cq.Workplane("XY", origin=(*s.MOTOR, -46)).rect(42.3, 42.3).extrude(40)
      .union(s.cyl(22, -6, -4, s.MOTOR))}
fixed = {**parts, **hw}
moving = {"output_gear", "test_lever"}


def vol(a, b):
    try:
        r = a.intersect(b)
        return sum(x.Volume() for x in r.solids().vals())
    except Exception as e:
        return float("nan")


names = list(fixed)
for i, (dx, dy) in enumerate([(-15.5, -15.5), (-15.5, 15.5), (15.5, -15.5), (15.5, 15.5)]):
    at = (s.MOTOR[0] + dx, s.MOTOR[1] + dy)
    fixed[f"motor_screw_{i}"] = s.cyl(5.5, -3.3, -0.3, at)
names = list(fixed)
hits = []
for i, a in enumerate(names):
    ba = fixed[a].val().BoundingBox()
    for b in names[i + 1:]:
        bb = fixed[b].val().BoundingBox()
        if (ba.xmin > bb.xmax or bb.xmin > ba.xmax or ba.ymin > bb.ymax or
                bb.ymin > ba.ymax or ba.zmin > bb.zmax or bb.zmin > ba.zmax):
            continue
        v = vol(fixed[a], fixed[b])
        if not v < 0.5:
            hits.append((a, b, round(v, 2)))
report(not hits, f"static collisions between {len(names)} parts: {hits or 'none'}")

free = []
others = {k: v for k, v in fixed.items() if k not in moving and not k.startswith(("spacer", "bearing_out", "bolt_out"))}
for d in range(-180, 180, 5):
    L = parts["test_lever"].rotate((0, 0, 0), (0, 0, 1), d)
    if all(vol(L, o) < 0.5 for o in others.values()):
        free.append(d)
# contiguous range around straight up (+90)
lo = hi = 90
while lo - 5 in free:
    lo -= 5
while (hi + 5 if hi + 5 < 180 else hi + 5 - 360) in free and hi < 270:
    hi += 5
report(hi - lo >= 180, f"lever sweeps freely from {lo} to {hi} deg (0 = level, 90 = up)")

g = 0
for f in sorted((Path(__file__).parent.parent / "stl").glob("*.stl")):
    t = trimesh.load(f)
    e = t.extents
    mass = t.volume / 1000 * 1.27
    n = 2 if "x2" in f.name else 1
    g += mass * n
    n_bodies = len(t.split(only_watertight=False))
    report(t.is_watertight and n_bodies == 1 and max(e[0], e[1]) <= 240 and e[2] <= 250,
           f"{f.name}: {e[0]:.0f}x{e[1]:.0f}x{e[2]:.0f} mm, closed mesh, {mass:.0f} g if solid")
print(f"     total {g:.0f} g if 100% solid")
sys.exit(bool(bad))
