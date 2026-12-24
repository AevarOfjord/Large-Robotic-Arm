"""Every wire in the arm: what runs where, how it folds inside each joint, and whether it fits.

At each joint the wires lie flat, side by side, in the ring-shaped space between two links. They leave the
slot of the fixed link, run round on its face, turn over in one fold and come back on the face of the moving
link to its slot. As the joint turns, the fold rolls along at half the speed and nothing slides or pulls.

    python cables.py folds     each joint, stop to stop: does the fold touch anything, and how tight does it bend
    python cables.py runs      the stretches between the joints, as route.py laid them
"""
import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path
import numpy as np
import arm
import hardware as hw
from arm import CAPZ, L1, L2, TILT_FACE
from assembly import frames
from shapes import cyl, sector

# outside diameters of silicone wire with 0.08 mm strands (maker's figures vary by about 0.1 mm)
OD = {24: 1.6, 28: 1.2, 30: 0.8}
ROUTES = Path(__file__).parent / "cable_routes.json"
GAP = 0.3                       # air between the wires and the plastic, all round


@dataclass(frozen=True)
class Cable:
    name: str
    start: str
    end: str
    wires: tuple                # AWG of each wire
    joints: tuple               # joints it passes through
    colour: str


def _c(n, a, b, w, last, col):
    J = ("base", "shoulder", "elbow", "wrist", "roll")
    return Cable(n, a, b, w, J[:J.index(last) + 1] if last else (), col)


# The four sensors beyond the base share one 5 V and ground pair with the servo, which saves eight wires in the shoulder and elbow.
CABLES = [
    _c("shoulder_motor_cable", "controller", "shoulder_motor", (24,) * 4, "base", "#e0852f"),
    _c("elbow_motor_cable", "controller", "elbow_motor", (28,) * 4, "elbow", "#d9b22f"),
    _c("tilt_motor_cable", "controller", "tilt_motor", (28,) * 4, "elbow", "#4aa564"),
    _c("roll_motor_cable", "controller", "roll_motor", (28,) * 4, "wrist", "#3f8fd2"),
    _c("supply_5v", "converter", "servo", (28, 28), "wrist", "#c8453b"),
    _c("servo_signal", "controller", "servo", (28,), "wrist", "#8d63c7"),
    _c("shoulder_signal", "controller", "shoulder_sensor", (28,), "base", "#8d63c7"),
    _c("elbow_signal", "controller", "elbow_sensor", (28,), "elbow", "#8d63c7"),
    _c("tilt_signal", "controller", "tilt_sensor", (28,), "elbow", "#8d63c7"),
    _c("roll_signal", "controller", "roll_sensor", (28,), "wrist", "#8d63c7"),
    _c("servo_lead", "wrist splice", "servo", (30,) * 3, "roll", "#8d63c7"),
]


def through(joint):
    out = []
    for c in CABLES:
        if joint not in c.joints or (c.name == "servo_lead" and joint != "roll"):
            continue
        out += [(c.name, g) for g in c.wires]
    return sorted(out, key=lambda x: x[1])


@dataclass(frozen=True)
class Fold:
    joint: str
    own: str                    # fixed link
    link: str                   # moving link
    m: np.ndarray               # joint axis is z, 0 on the fixed face
    h: tuple                    # floor and ceiling heights
    r: tuple                    # free ring
    slot: float                 # angle of the fixed slot
    phi: object                 # angle from the fixed slot to the moving slot, by joint position
    side: str = "face"          # wires lie on the two faces, or for the roll joint on the two round walls


X = hw.frame((0, 0, 0), (1, 0, 0), (0, 1, 0))
FOLDS = {
    "base": Fold("base", "base", "turret", hw.upright(arm.DECK_Y), (0, 13.3), (45.5, 66.0), 180, lambda q: q),
    "shoulder": Fold("shoulder", "turret", "upper", hw.frame((0, 0, CAPZ)), (0, 14.0), (42.6, 53.8), 270, lambda q: 180 - q),
    "elbow": Fold("elbow", "fore", "upper", hw.frame((0, 0, CAPZ)), (0, 14.0), (37.6, 46.3), 0, lambda q: 180 + q),
    "wrist": Fold("wrist", "fore", "wrist", hw.frame((L2, 0, TILT_FACE)), (1.0, 11.0), (21.6, 27.0), 180, lambda q: -q),
    "roll": Fold("roll", "wrist", "grip", X, (30.8, 35.4), (17.0, 22.8), 79, lambda q: 127.6 + q, "wall"),
}


def layers(f):
    """Rows of wires across the space, thickest first: [[(name, awg), ...], ...]."""
    room = (f.r[1] - f.r[0] if f.side == "face" else f.h[1] - f.h[0]) - 2 * GAP
    rows, w = [[]], 0
    for n, g in through(f.joint):
        if w + OD[g] > room + 1e-6:
            rows.append([]); w = 0
        rows[-1].append((n, g)); w += OD[g]
    return rows


def stack(f):
    return sum(max(OD[g] for _, g in row) for row in layers(f))


def length(f):
    """Angle that the wires cover: enough to reach the far hard stop with 5 degrees left over."""
    return max(abs(f.phi(q)) for q in arm.travel(f.joint)) + 5


def fold_at(f, q):
    """Angles, from the fixed slot, of the moving slot and of the fold."""
    p = f.phi(q)
    return p, (p + length(f)) / 2


def bend(f):
    """Inner radius of the fold."""
    d = (f.h[1] - f.h[0]) if f.side == "face" else (f.r[1] - f.r[0])
    return (d - 2 * GAP - 2 * stack(f)) / 2


def envelope(f, q):
    """(fixed pass, moving pass, fold) as solids in the joint's own axes."""
    p, s = fold_at(f, q)
    t, a = stack(f), f.slot
    (h0, h1), (r0, r1) = f.h, f.r
    out = []
    if f.side == "face":
        r0, r1 = r0 + GAP, r1 - GAP
        lo, hi = (h0 + GAP, h0 + GAP + t), (h1 - GAP - t, h1 - GAP)
        n = math.degrees((hi[1] - lo[0]) / 2 / ((r0 + r1) / 2))
        out = [(r0, r1, 0, s, *lo), (r0, r1, p, s, *hi), (r0, r1, s, s + n, lo[0], hi[1])]
    else:
        h0, h1 = h0 + GAP, h1 - GAP
        n = math.degrees((r1 - r0) / 2 / ((r0 + r1) / 2))
        out = [(r1 - GAP - t, r1 - GAP, 0, s, h0, h1), (r0 + GAP, r0 + GAP + t, p, s, h0, h1), (r0 + GAP, r1 - GAP, s, s + n, h0, h1)]
    return [sector(A, B, a + u, a + v, z0, z1) if v - u > 0.5 else None for A, B, u, v, z0, z1 in out]


def folds(n=15):
    from check import load
    from fit_check import vol
    from meshes import to_manifold
    P = load()
    for i in hw.items():
        P[i.name] = (i.group, to_manifold(i.solid(), 0.03))
    bad = 0
    for j, f in FOLDS.items():
        rows = layers(f)
        big = max(OD[g] for _, g in through(j))
        print(f"{j}: {len(through(j))} wires in {len(rows)} rows, {stack(f):.1f} mm thick; fold radius {bend(f):.1f} mm = {bend(f)/big:.1f} x wire; "
              f"{math.radians(length(f)) * sum(f.r) / 2:.0f} mm between the slots")
        lo, hi = arm.travel(j)
        seen = {}
        for q in np.linspace(lo, hi, n):
            F = frames(**{j: q})
            M = F[f.own] @ f.m
            for part, s in zip(("fixed run", "moving run", "fold"), envelope(f, q)):
                if s is None:
                    continue
                s = to_manifold(s, 0.05).transform(M[:3])
                b = np.array(s.bounding_box())
                for name, (g, m) in P.items():
                    if g not in (f.own, f.link):
                        continue
                    w = m.transform(F[g][:3])
                    c = np.array(w.bounding_box())
                    if (b[:3] < c[3:]).all() and (c[:3] < b[3:]).all():
                        v = vol(s, w)
                        if v > 0.2:
                            seen.setdefault((part, name), []).append((round(float(q)), round(v, 1)))
        for k, v in seen.items():
            bad += 1
            print("   touches:", *k, v)
        if bend(f) < 1.8 * big:
            bad += 1
            print("   fold too tight")
    return bad


@dataclass(frozen=True)
class Strip:
    """Wires of one cable that lie side by side in one row of a fold."""
    cable: str
    n: int
    od: float
    r: float                    # inner edge
    row: int
    off: tuple                  # degrees added to the fixed and the moving slot, so that no row crosses another


def strips(j):
    if j == "base":
        a, b = (12, 8), (0, -2)
        return [Strip("shoulder_motor", 4, OD[24], 45.8, 0, a), Strip("elbow_motor", 4, OD[28], 52.3, 0, a), Strip("tilt_motor", 4, OD[28], 57.2, 0, a),
                Strip("roll_motor", 4, OD[28], 45.8, 1, b), Strip("signals", 7, OD[28], 50.7, 1, b)]
    if j in ("shoulder", "elbow"):
        r = FOLDS[j].r[0] + GAP
        out = []
        for k, c in enumerate(("elbow_motor", "tilt_motor", "roll_motor")):
            o = (6 - 6 * k,) * 2
            out += [Strip(c, 4, OD[28], r, k, o), Strip("signals", 2, OD[28], r + 4 * OD[28] + 0.1, k, o)]
        return out
    if j == "wrist":
        return [Strip("roll_motor", 4, OD[28], 21.9, 0, (6, 8)), Strip("signals", 4, OD[28], 21.9, 1, (-6, -8))]
    return [Strip("servo_lead", 3, OD[30], FOLDS[j].h[0] + 0.6, 0, (0, 0))]


def level(f, s):
    """Middle height (or radius) between the two passes of a strip, and half the distance between them."""
    rows = {}
    for t in strips(f.joint):
        rows[t.row] = max(rows.get(t.row, 0), t.od)
    d = GAP + sum(v for k, v in rows.items() if k < s.row) + s.od / 2
    a, b = f.h if f.side == "face" else f.r
    return (a + b) / 2, (b - a) / 2 - d


def pieces(f, s, q):
    """(fixed run, fold, moving run) of a strip as solids in the joint's own axes."""
    import cadquery as cq
    p, e = fold_at(f, q)
    a0, a1 = f.slot + s.off[0], f.slot + p + s.off[1]
    e = f.slot + e + sum(s.off) / 2
    mid, R = level(f, s)
    w, t = s.n * s.od, s.od * 0.96
    if f.side == "face":
        run = lambda u, v, h: smooth(s.r, s.r + w, u, v, h - t / 2, h + t / 2) if v - u > 0.5 else None
        c = cq.Workplane("YZ", origin=(s.r, 0, mid)).circle(R + t / 2).circle(R - t / 2).extrude(w)
        c = c.intersect(cq.Workplane("YZ", origin=(s.r - 1, 0, mid)).center(20, 0).rect(40, 40).extrude(w + 2))
        return run(a0, e, mid - R), c.rotate((0, 0, 0), (0, 0, 1), e), run(a1, e, mid + R)
    run = lambda u, v, r: smooth(r - t / 2, r + t / 2, u, v, s.r, s.r + w)
    c = cq.Workplane("XY", origin=(mid, 0, s.r)).circle(R + t / 2).circle(R - t / 2).extrude(w)
    c = c.intersect(cq.Workplane("XY", origin=(mid, 20, s.r)).rect(40, 40).extrude(w))
    return run(a0, e, mid + R), c.rotate((0, 0, 0), (0, 0, 1), e), run(a1, e, mid - R)


def smooth(r0, r1, a0, a1, z0, z1):
    """sector() with true arcs."""
    import cadquery as cq
    from shapes import polar
    m = (a0 + a1) / 2
    return (cq.Workplane("XY", origin=(0, 0, z0)).moveTo(*polar(r0, a0)).lineTo(*polar(r1, a0)).threePointArc(polar(r1, m), polar(r1, a1))
            .lineTo(*polar(r0, a1)).threePointArc(polar(r0, m), polar(r0, a0)).close().extrude(z1 - z0))


def tube(points, d, n=12):
    """A cable as a chain of capsules."""
    import manifold3d as mf
    ball = mf.Manifold.sphere(d / 2, n)
    b = [ball.translate(tuple(p)) for p in points]
    return mf.Manifold.batch_boolean([mf.Manifold.batch_hull([p, q]) for p, q in zip(b, b[1:])], mf.OpType.Add)


def bends(P, d):
    """Tightest bend: the curve's radius over a stretch of two cable widths."""
    P = np.array(P)
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    if s[-1] < 4 * d:
        return math.inf
    at = lambda u: np.array([np.interp(u, s, P[:, i]) for i in range(3)]).T
    u = np.arange(d, s[-1] - d, 0.5)
    a, b, c = at(u - d), at(u), at(u + d)
    t, v = b - a, c - b
    k = np.arccos(np.clip((t * v).sum(1) / np.linalg.norm(t, axis=1) / np.linalg.norm(v, axis=1), -1, 1))
    return float(d / max(k.max(), 1e-6))


def resample(P, d, step=5.0, least=1.3):
    """The path as evenly spaced points for a smooth curve, eased where it bends tighter than `least` cable widths."""
    P = np.array(P, float)
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    u = np.linspace(0, s[-1], max(3, int(s[-1] / 0.5)))
    Q = np.array([np.interp(u, s, P[:, i]) for i in range(3)]).T
    w = np.ones(len(Q) - 2)
    ease = lambda Q, w: Q[1:-1] + w[:, None] * (Q[:-2] - 2 * Q[1:-1] + Q[2:]) / 4
    for _ in range(6):
        Q[1:-1] = ease(Q, w)
    n = 6                               # points in 3 mm
    for _ in range(400):
        if len(Q) < 4 * n:
            break
        a, b = Q[n:-n] - Q[:-2 * n], Q[2 * n:] - Q[n:-n]
        k = np.arccos(np.clip((a * b).sum(1) / np.linalg.norm(a, axis=1) / np.linalg.norm(b, axis=1), -1, 1)) / np.linalg.norm(a, axis=1)
        t = np.r_[np.zeros(n), k > 1 / (least * d), np.zeros(n)]
        if not t.any():
            break
        w = np.clip(np.convolve(t, np.ones(4 * n + 1), "same"), 0, 1)[1:-1]
        for _ in range(8):
            Q[1:-1] = ease(Q, w)
    return Q[np.unique(np.linspace(0, len(Q) - 1, max(3, int(s[-1] / step) + 1)).astype(int))]


def runs():
    """The fixed stretches between joints, against every part of their link and each other."""
    from check import load
    from fit_check import vol
    from meshes import to_manifold
    P = load()
    for i in hw.items():
        P[i.name] = (i.group, to_manifold(i.solid(), 0.03))
    import power
    for k, s in {**{k: power.PARTS[k][0]() for k in ("psu_sleeve", "psu_end", "psu_lid")}, **power.bought()}.items():
        P[k] = ("power", to_manifold(s, 0.03))
    bad = 0
    for g, R in json.loads(ROUTES.read_text()).items():
        from scipy.interpolate import CubicSpline
        S = {}
        for n, r in R.items():          # the curve that the 3D Builds page draws
            q = resample(r["points"], r["d"])
            S[n] = CubicSpline(np.arange(len(q)), q)(np.linspace(0, len(q) - 1, 4 * len(q)))
        T = {n: tube(S[n], r["d"]) for n, r in R.items()}
        for n, r in R.items():
            b = np.array(T[n].bounding_box())
            hit = []
            for k, (h, m) in {**P, **{f"cable {k}": (g, t) for k, t in T.items() if k > n}}.items():
                c = np.array(m.bounding_box())
                if h == g and (b[:3] < c[3:]).all() and (c[:3] < b[3:]).all():
                    v = vol(T[n], m)
                    if v > (10 if k.startswith("cable") else 0.5):       # wires give way to each other a little
                        hit.append((k, round(v, 1)))
            bad += bool(hit)
            print(f"{g:7}{n:16}{r['mm']:6.0f} mm  {r['d']} mm thick, tightest bend {bends(S[n], r['d']):.1f} mm", "touches " + str(hit) if hit else "")
    return bad


if __name__ == "__main__":
    sys.exit(bool({"folds": folds, "runs": runs}[sys.argv[1]]()))
