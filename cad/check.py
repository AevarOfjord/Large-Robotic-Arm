"""Collision checks on the cached meshes. Run build.py first.

static : every pair of parts in the straight-up pose
sweep  : each joint alone, limit to limit, then the parked pose and random poses
stops  : each joint is free up to its hard stop and blocked just past it
planner: random poses the control software allows, half of them right at the edge
         of what it allows. Needs ../software, or its path as a third argument.
"""
import random
import sys
from pathlib import Path
import manifold3d as mf
import numpy as np
import trimesh
from arm import LIMITS, travel
from assembly import frames

B = Path(__file__).parent.parent / "build"
# parts that are meant to be pressed or screwed into each other
PRESS = [("pin", "carrier"), ("grip_pinion", "jaw"), ("roll_hub", "roll_motor")]


def load():
    P = {}
    for f in sorted(B.glob("*.ply")):
        g, n = f.stem.split("__")
        t = trimesh.load(f, process=False)
        t.merge_vertices(digits_vertex=5)
        m = mf.Mesh64(np.asarray(t.vertices, float), np.asarray(t.faces, np.uint64))
        m.merge()
        P[n] = (g, mf.Manifold(m))
    return P


def hits(P, F, across_only=False, names=None, tol=0.5):
    W = {n: (g, m.transform(F[g][:3])) for n, (g, m) in P.items() if names is None or n in names}
    BB = {n: np.array(m.bounding_box()) for n, (g, m) in W.items()}
    N, out = list(W), []
    for i, a in enumerate(N):
        for b in N[i + 1:]:
            if across_only and W[a][0] == W[b][0]:
                continue
            if any(x in a and y in b or x in b and y in a for x, y in PRESS):
                continue
            A, C = BB[a], BB[b]
            if (A[:3] > C[3:]).any() or (C[:3] > A[3:]).any():
                continue
            v = (W[a][1] ^ W[b][1]).volume()
            if v > tol:
                out.append((a, b, round(v, 1)))
    return out


if __name__ == "__main__":
    mode = sys.argv[1]
    P = load()
    bad = 0
    if mode == "static":
        h = hits(P, frames())
        bad += len(h)
        print("static:", *(h or ["no collisions between", len(P), "parts"]), sep="\n  " if h else " ")
    # gear internals do not change with pose, so later modes use shells and structure
    shell = [n for n in P if not any(k in n for k in ("planet", "pin", "sun", "spacer", "bearing", "carrier1", "gearbox"))
             or n in ("grip_pinion", "tilt_carrier1", "tilt_gearbox")]
    if mode == "sweep":
        for j, (a, b) in LIMITS.items():
            seen = {}
            for q in np.linspace(a, b, 19):
                for x, y, v in hits(P, frames(**{j: q}), True, shell):
                    seen.setdefault((x, y), []).append((round(q), v))
            bad += len(seen)
            print(f"{j} {a}..{b}:", seen or "free")
        for name, pose in {"parked": dict(shoulder=-110, elbow=135, wrist=-100, roll=-150),
                           "parked on stops": dict(shoulder=-118, elbow=143, wrist=-108, roll=-150)}.items():
            h = hits(P, frames(**pose), True, shell, 1.0)
            bad += len(h)
            print(f"{name}:", h or "free")
    if mode == "stops":
        for j in LIMITS:
            lo, hi = travel(j)
            for q, want in ((lo + 0.6, 0), (hi - 0.6, 0), (lo - 2, 1), (hi + 2, 1)):
                h = hits(P, frames(**{j: q}), True, shell, 0.5)
                ok = bool(h) == bool(want)
                bad += not ok
                print("ok  " if ok else "FAIL", j, f"{q:+.1f}", h or "free")
    if mode == "random":
        rng = random.Random(1)
        n = int(sys.argv[2]) if len(sys.argv) > 2 else 200
        blocked = []
        big = [n_ for n_ in shell if n_ not in ("base_stop", "floor", "rear_panel")]
        for _ in range(n):
            q = {j: rng.uniform(*LIMITS[j]) for j in ("shoulder", "elbow", "wrist", "roll")}
            h = hits(P, frames(**q), True, big, 1.0)
            if h:
                blocked.append((q, h))
        print(f"random poses: {len(blocked)} of {n} touch")
        for q, h in blocked[:12]:
            print("  ", {k: round(v) for k, v in q.items()}, h[:3])
    if mode == "planner":
        n, seed = int(sys.argv[2]), int(sys.argv[4]) if len(sys.argv) > 4 else 1
        sys.path.insert(0, sys.argv[3] if len(sys.argv) > 3 else str(Path(__file__).parent.parent / "software"))
        from armctl import config
        from armctl.kinematics import Kinematics
        from armctl.planner import Planner
        robot = config.load()
        ok = lambda q: Planner(robot, Kinematics(robot)).problem(q) is None
        rng = random.Random(seed)
        pick = lambda want: next(q for q in iter(lambda: [rng.uniform(*LIMITS[j]) for j in LIMITS], None) if ok(q) == want)
        for i in range(n):
            q = pick(True)
            if i % 2:                       # walk to the edge of the allowed region
                r = pick(False)
                for _ in range(12):
                    m = [(x + y) / 2 for x, y in zip(q, r)]
                    q, r = (m, r) if ok(m) else (q, m)
            h = hits(P, frames(**dict(zip(LIMITS, q))), True, shell, 1.0)
            if h:
                bad += 1
                print("  ", "edge" if i % 2 else "open", [round(v, 1) for v in q], h[:3])
        print(f"poses the software allows: {bad} of {n} touch")
    sys.exit(bool(bad))
