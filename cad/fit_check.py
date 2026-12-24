"""Does the arm go together? Four checks on the real shapes, with every bought part in place.

python fit_check.py screws    each screw: seat under the head, grip in its thread, tip free, nothing hit
python fit_check.py access    the screw and a straight driver can reach it at the moment it is fitted
python fit_check.py motion    no screw head, plug or sensor touches anything as the joints move, and magnets meet sensors
python fit_check.py order     every part can slide into place past the parts already there, step by step
"""
import math
import multiprocessing as mp
import sys
import numpy as np
import trimesh
import actuator as act
import arm
import hardware as hw
from assembly import frames
from meshes import to_manifold
from sequence import STEPS
from shapes import cyl

F = frames()


def world(m, g, extra=None):
    t = F[g] if extra is None else F[g] @ extra
    return m.transform(t[:3])


def parts():
    from check import load
    return {n: (g, m.transform(F[g][:3])) for n, (g, m) in load().items()}


def _solid(i):
    m = to_manifold(i.solid(), 0.03)
    return i.name, (np.asarray(m.to_mesh64().vert_properties[:, :3]), np.asarray(m.to_mesh64().tri_verts))


def bought():
    I = hw.items()
    out = {}
    for i in I:
        out[i.name] = world(to_manifold(i.solid(), 0.03), i.group)
    return {i.name: i for i in I}, out


def ring(o, b, z0, z1):
    s = cyl(o, z0, z1)
    return to_manifold(s.cut(cyl(b, z0 - 1, z1 + 1)) if b else s, 0.01)


def near(P, m):
    a = np.array(m.bounding_box())
    for n, x in P.items():
        b = np.array(x.bounding_box())
        if (a[:3] < b[3:]).all() and (b[:3] < a[3:]).all():
            yield n, x


def vol(a, b):
    return (a ^ b).volume()


THREAD = {"M3": (2.76, 3.0), "M4": (3.7, 4.0), "M5": (4.6, 5.0)}


def expected(i):
    """Parts that a screw may cut into or touch."""
    return i.into


def screw_report():
    I, S = bought()
    P = {n: m for n, (g, m) in parts().items()}
    allm = {**P, **S}
    bad = 0
    for i in I.values():
        if i.kind not in ("screw", "countersunk", "setscrew"):
            continue
        notes = []
        r0, r1 = THREAD[i.size]
        others = {n: m for n, m in allm.items() if n != i.name}
        # grip: how much of the thread's outer skin lies in solid material
        skin = world(ring(r1, r0, -i.length, 0), i.group, i.m)
        area = math.pi * (r1 ** 2 - r0 ** 2) / 4
        grip = {n: vol(skin, m) / area for n, m in near(others, skin)}
        grip = {n: round(v, 1) for n, v in grip.items() if v > 0.25}
        want = 0 if not i.into else None
        ok_grip = sum(v for n, v in grip.items() if n.startswith(i.into)) if i.into else 0
        stray = {n: v for n, v in grip.items() if not (i.into and n.startswith(i.into)) and n not in ("bench",)}
        if i.into and i.kind != "setscrew":
            need = {"M3": 2.2 if "cup" in i.name else 2.5 if "motor" in i.name else 3.9 if "gripper" in i.name else 4.2 if "collar" in i.name else 4.5, "M4": 6.0}[i.size]
            if ok_grip < need:
                notes.append(f"grips only {ok_grip} mm of {i.into}")
        if stray:
            notes.append(f"thread cuts {stray}")
        core = world(ring(r0 - 0.15, 0, -i.length - (0 if i.kind == "setscrew" else 0.3), -0.01), i.group, i.m)
        hit = {n: round(vol(core, m), 1) for n, m in near(others, core) if vol(core, m) > 0.3}
        if hit:
            notes.append(f"core hits {hit}")
        if i.kind == "screw":
            d, h = hw.HEAD[i.size]
            head = world(ring(d - 0.05, 0, 0.03, h), i.group, i.m)
            hit = {n: round(vol(head, m), 1) for n, m in near(others, head) if vol(head, m) > 0.3}
            if hit:
                notes.append(f"head hits {hit}")
            seat = world(ring(d - 0.05, {"M3": 3.5, "M4": 4.5, "M5": 5.6}[i.size], -0.2, -0.02), i.group, i.m)
            full = seat.volume()
            under = sum(vol(seat, m) for n, m in near(others, seat)) / full
            if under < 0.7:
                notes.append(f"only {under:.0%} of the head is supported")
        if notes:
            bad += 1
            print("FAIL", i.name, i.label, "|", "; ".join(notes))
    print(f"screws: {sum(i.kind in ('screw', 'countersunk', 'setscrew') for i in I.values())} checked, {bad} with a problem")
    # everything else that is bought must not cut into anything it is not pressed or melted into
    b2 = 0
    names = [n for n, i in I.items() if i.kind not in ("screw", "countersunk", "setscrew", "insert")]
    for k, n in enumerate(names):
        rest = {a: m for a, m in allm.items() if a != n and (a not in names or names.index(a) > k) and I.get(a, i).kind not in ("screw", "countersunk", "setscrew")}
        hit = {a: round(vol(S[n], m), 1) for a, m in near(rest, S[n]) if vol(S[n], m) > (5 if I[n].kind == "pin" else 0.5)}
        if hit:
            b2 += 1
            print("FAIL", n, "|", "overlaps", hit)
    for n, i in I.items():          # an insert may only melt into its own part, with plastic all round it
        if i.kind != "insert":
            continue
        hit = {a: round(vol(S[n], m), 1) for a, m in near(allm, S[n]) if a not in (n, i.into) and I.get(a, i).kind not in ("screw", "countersunk") and vol(S[n], m) > 0.3}
        o, l = hw.INSERT[i.size]
        wall = world(ring(o + 2.4, o + 0.3, 0.3, l - 0.3), i.group, i.m)
        around = vol(wall, P[i.into]) / wall.volume()
        if hit or around < 0.97:
            b2 += 1
            print("FAIL", n, "|", f"overlaps {hit};" if hit else "", f"{around:.0%} of the 1 mm round it is plastic")
    print(f"other bought parts: {len(names)} checked, {b2} with a problem")
    return bad + b2


def resolve(pat, names):
    """'x*' matches a prefix."""
    out = [n for p in pat for n in names if (n.startswith(p[:-1]) if p.endswith("*") else n == p)]
    if any(not any((n.startswith(p[:-1]) if p.endswith("*") else n == p) for n in names) for p in pat):
        raise SystemExit(f"nothing matches in {pat}")
    return list(dict.fromkeys(out))


PRESS = ("insert", "magnet", "dowel", "sensor")


def walk(access):
    I, S = bought()
    G = {n: g for n, (g, m) in parts().items()}
    P = {n: m for n, (g, m) in parts().items()}
    A = {**P, **S}
    G.update({n: i.group for n, i in I.items()})
    placed, bad, seen = {}, 0, set()
    for st in STEPS:
        bench = placed.setdefault(st["on"], set())
        if "bring" in st:
            mov = sorted(placed.pop(st["bring"]))
        else:
            mov = resolve(st["add"], A)
        again = seen & set(mov) if "bring" not in st else set()
        if again:
            print("FAIL listed twice:", again); bad += 1
        seen |= set(mov)
        screws_ = [n for n in mov if "add" in st and not st.get("carry") and n in I and I[n].kind in ("screw", "countersunk", "setscrew")]
        solid = [n for n in mov if n not in screws_]
        here = {n: A[n] for n in bench}
        if solid and not access:
            d = F[st["frame"]][:3, :3] @ np.array(st["from"], float)
            d /= np.linalg.norm(d)
            hits = {}
            total = st.get("travel", 90)
            pre = [np.eye(4)]
            if "swing" in st:       # turned in place first, then pulled out in the turned state
                p, ax, deg = st["swing"]
                o = F[st["frame"]]
                p, ax = o[:3, :3] @ np.array(p, float) + o[:3, 3], o[:3, :3] @ np.array(ax, float)
                pre = [trimesh.transformations.rotation_matrix(math.radians(deg * i / 8), ax, p) for i in range(1, 9)]
            for T, k in [(t, 0) for t in pre if "swing" in st] + [(pre[-1], k) for k in [ 1.5, 3, 5, 8, 12, 16, 20, 25, 30, 36, 42, 50, 60, 75, 90, 110, 130, 150, 180, 220]]:
                if k > total:
                    break
                for n in solid:
                    m = A[n].transform(T[:3]).translate(tuple(d * k))
                    for a, x in near(here, m):
                        v = vol(m, x)
                        tol = 0.5 + (40 if any(w in n or w in a for w in PRESS) else 0) + (12 if "pin" in n and "carrier" in a or "pin" in a and "carrier" in n else 0)
                        if "roll_hub" in (n, a) and "roll_motor" in (n, a) or "sun" in n + a and "motor" in n + a or "grip_pinion" in (n, a):
                            tol = 6
                        if v > tol and v > hits.get((n, a), (0, 0))[1]:
                            hits[n, a] = (k, round(v, 1))
            for (n, a), (k, v) in hits.items():
                if (a, n) in st.get("ok", []) or (n, a) in st.get("ok", []):
                    continue
                bad += 1
                print(f"FAIL {st['name']}: {n} runs into {a} ({v} mm3, {k} mm before its place)")
        bench |= set(solid)
        if access:
            sh = {a: F[G[a]][:3, :3] @ np.array(v, float) for a, v in st.get("shift", {}).items()}
            here = {n: A[n].translate(tuple(sh[n])) if n in sh else A[n] for n in bench}
            for n in screws_:
                i = I[n]
                d, h = hw.HEAD[i.size]
                if i.kind == "setscrew":
                    d, h = 3.0, 0
                tool = {"M3": 3.2, "M4": 3.8, "M5": 5}[i.size]
                # head and shank travel in, then a straight 60 mm driver
                way = world(ring(d + 0.1, 0, 0.05 if i.kind != "countersunk" else 0.05, 60), i.group, i.m)
                drv = world(ring(tool, 0, h + 0.05, 75), i.group, i.m)
                hit = {a: round(vol(way, x), 1) for a, x in near(here, way) if vol(way, x) > 0.8}
                hit2 = {a: round(vol(drv, x), 1) for a, x in near(here, drv) if vol(drv, x) > 0.8}
                if (hit or hit2) and n.rsplit("_", 1)[0] not in st.get("by_hand", []):
                    bad += 1
                    print(f"FAIL {st['name']}: {n}", f"cannot get in past {hit};" if hit else "", f"driver blocked by {hit2}" if hit2 else "")
        bench |= set(screws_)
    left = set(A) - seen
    if left:
        print("not in the sequence:", sorted(left)); bad += 1
    if len(placed) != 1:
        print("loose sub-assemblies:", {k: len(v) for k, v in placed.items()}); bad += 1
    print(("access" if access else "order") + f": {len(STEPS)} steps, {bad} problems")
    return bad


def motion():
    """Screws, plugs, sensors and electronics of one link against everything on the links beyond the joint."""
    from arm import HOME, LIMITS, SENSOR_PAST, travel
    from check import load
    I = hw.items()
    B = {i.name: (i.group, to_manifold(i.solid(), 0.05)) for i in I}
    P = {n: v for n, v in load().items() if not any(k in n for k in ("planet", "pin1", "pin2", "sun", "spacer", "carrier1")) or n in ("grip_pinion", "tilt_carrier1")}
    bad = 0
    for j, (a, b) in {**LIMITS, "parked": (0, 0)}.items():
        seen = {}
        for q in (np.linspace(a, b, 23) if j != "parked" else [0]):
            T = frames(**{j: q}) if j != "parked" else frames(shoulder=-110, elbow=135, wrist=-100, roll=-150)
            W = {n: (g, m.transform(T[g][:3])) for n, (g, m) in {**P, **B}.items()}
            BB = {n: np.array(m.bounding_box()) for n, (g, m) in W.items()}
            names = list(W)
            for x in B:
                for y in names:
                    if W[x][0] == W[y][0] or y in B and y <= x or not ((BB[x][:3] < BB[y][3:]).all() and (BB[y][:3] < BB[x][3:]).all()):
                        continue
                    if "motor_screw" in x or "motor_screw" in y or {x, y} == {"hub_setscrew", "roll_motor"}:
                        continue
                    v = vol(W[x][1], W[y][1])
                    if v > 0.5:
                        seen.setdefault((x, y), []).append((round(q), round(v, 1)))
        bad += len(seen)
        print(f"{j}:", seen or "free")
    I = {i.name: i for i in I}
    for j, m, s in (("base", "base", "base"), ("shoulder", "shoulder", "shoulder"), ("elbow", "elbow", "elbow"), ("wrist", "tilt", "tilt"), ("roll", "roll", "roll")):
        lo, hi = travel(j)
        T = frames(**{j: lo if HOME[j] < 0 else hi})
        a, b = I[f"{m}_magnet"], I[f"{s}_sensor"]
        A, C = T[a.group] @ a.m, T[b.group] @ b.m
        d = np.linalg.inv(C) @ (A @ [0, 0, 0, 1])
        side, gap = math.hypot(*d[:2]), d[2]
        lift = {"base": 76, "shoulder": 38, "elbow": 34, "wrist": 33.5, "roll": 20}[j] * math.radians(SENSOR_PAST[j])
        ok = abs(side - lift) < 0.5 and 0 < gap < 3.5
        bad += not ok
        print("ok  " if ok else "FAIL", f"{j} home sensor: magnet {gap:.1f} mm above, {side:.1f} mm to the side at the stop, {lift:.1f} wanted")
    return bad


if __name__ == "__main__":
    mode = sys.argv[1]
    sys.exit(bool(screw_report() if mode == "screws" else motion() if mode == "motion" else walk(mode == "access")))
