"""Finds a way for every cable through the free space inside each link and writes cable_routes.json.

Each link is cut into 1 mm cubes. A route keeps as far from the plastic as it can, and later cables go round earlier ones.
"""
import json
import math
import sys
from pathlib import Path
import multiprocessing as mp
import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage
from skimage.graph import MCP_Geometric
import arm
import assembly as asm
import hardware as hw
from arm import CAPZ, HUBZ, L1, L2, TILT_FACE, TT_Y, DECK_Y
from shapes import polar

OUT = Path(__file__).parent / "cable_routes.json"
BOX = {"base": ((-112, -284, -112), (112, -123, 112)), "turret": ((-74, -111, -88), (74, 74, 38)), "upper": ((-60, -60, 36), (262, 60, 84)),
       "fore": ((-54, -54, -131), (246, 54, 38)), "wrist": ((-30, -30, -28), (47, 30, 35)), "grip": ((25, -38, -28), (95, 38, 28)),
       "power": ((-14, -72, -20), (316, 72, 72))}
ROWS = (6, 0, -6)       # degrees by which the three rows of wires are spread in a slot, so that none has to cross another
MOTORS, SIGNALS = ("elbow_motor", "tilt_motor", "roll_motor"), "signals"


def raster(g):
    from check import load
    from meshes import to_manifold
    if g == "power":
        import power
        P = [to_manifold(power.PARTS[k][0](), 0.05) for k in ("psu_sleeve", "psu_end", "psu_lid")] + [to_manifold(s, 0.05) for s in power.bought().values()]
    else:
        P = [m for n, (k, m) in load().items() if k == g] + [to_manifold(i.solid(), 0.05) for i in hw.items() if i.group == g]
    lo, hi = (np.array(b, float) for b in BOX[g])
    n = (hi - lo).astype(int)
    V = np.zeros(n, bool)
    for m in P:
        b = np.array(m.bounding_box())
        for k in range(max(0, int(b[2] - lo[2] - 0.5)), min(n[2], int(b[5] - lo[2]) + 1)):
            X = np.zeros((n[1], n[0]), bool)
            for poly in m.slice(lo[2] + k + 0.5).to_polygons():
                im = Image.new("1", (int(n[0]), int(n[1])))
                ImageDraw.Draw(im).polygon([tuple(p) for p in np.asarray(poly) - lo[:2] - 0.5], fill=1)
                X ^= np.array(im)
            V[:, :, k] |= X.T
    return V, lo


def ring(m, r, a, h):
    """Point in a link from a joint's own axes."""
    return tuple((m @ [*polar(r, a), h, 1])[:3])


def runs():
    """link: [(cable, thickness, points to pass in order)]. Thickness is that of the wires twisted into one round bundle."""
    base, tt = hw.upright(DECK_Y), hw.upright(TT_Y)
    sh, el = hw.frame((0, 0, CAPZ)), hw.frame((0, 0, CAPZ))
    top, etop = hw.frame((0, 0, HUBZ)), hw.frame((L1, 0, HUBZ))
    ti = hw.frame((L2, 0, TILT_FACE))
    y = arm.TABLE_Y + arm.FLOOR_T + 6.65 + 6            # where plugs sit on the board; its layout is not published
    slot_b = {"shoulder_motor": (49.5, 192), "elbow_motor": (54.5, 192), "tilt_motor": (59.5, 192), "roll_motor": (50, 180), "signals": (57, 180)}
    slot_t = {"shoulder_motor": (44.6, 188), "elbow_motor": (48.2, 188), "tilt_motor": (51.7, 188), "roll_motor": (45.5, 178), "signals": (50.5, 178)}
    d = dict(shoulder_motor=3.9, elbow_motor=2.9, tilt_motor=2.9, roll_motor=2.9, signals=3.6)
    zs = dict(shoulder_motor=-32, elbow_motor=-18, tilt_motor=-4, roll_motor=10, signals=24)
    R = {g: [] for g in BOX}
    for n in d:
        r, a = slot_b[n]
        R["base"].append((n, d[n], [(-37, y, zs[n]), ring(base, r, a, -7), ring(base, r, a, -0.5)]))
    s = arm.stops("base", 0, 1, arm.B_HALF)[2] + 180
    R["base"] += [
        ("base_motor", 3.9, [(-37, y, 38), (-32, asm.BY - 34, 0)]),
        ("base_sensor", 1.7, [ring(base, arm.MAG_B + 6, s, -3), ring(base, arm.MAG_B + 6, s, -14), (37, y, -36)]),
        ("power_in", 4.6, [(-81, -262, 32), (-72, -262, 6)]),
        ("power_board", 4.6, [(-72, -262, -6), (-30, y, -44)]),
        ("power_converter", 2.6, [(-20, y, 46), (-33, -268, 66)]),
        ("supply_5v", 2.6, [(-33, -262, 78), (-44, -235, 40)]),
        ("fan", 2.6, [(-10, y, -46), (-18, -270, -76)]),
        ("stop_button", 2.6, [(78, -258, 0), (37, y, 10)])]
    t = {n: ring(tt, *slot_t[n], 0) for n in d}
    up = {n: ring(tt, *slot_t[n], 11) for n in d}
    R["turret"].append(("shoulder_motor", 3.9, [t["shoulder_motor"], up["shoulder_motor"], (0, -31, asm.ZL - 34)]))
    for n, k in zip((SIGNALS,) + MOTORS, (0,) + ROWS):
        r = 45.3 if n != SIGNALS else 49.5
        R["turret"].append((n, d[n], [t[n], up[n], ring(sh, 63.5, 270 + k, -7.1 if n != SIGNALS else -4), ring(sh, r + 1, 270 + k, -5.5 if n != SIGNALS else -2.5), ring(sh, r, 270 + k, 0.5)]))
        R["upper"].append((n, d[n], [ring(top, r, k, 0), ring(top, r, k, 15), ring(etop, 40.3 if n != SIGNALS else 43.4, 180 + k, 15),
                                     ring(etop, 40.3 if n != SIGNALS else 43.4, 180 + k, 0)]))
        start = [ring(el, 40.3 if n != SIGNALS else 44, k, 0), ring(el, 42 if n != SIGNALS else 46, k, -12)]
        q = {"elbow_motor": [(31, 0, asm.ZM - 34)], "tilt_motor": [(L2 - 46, 0, -70.5), (L2 - 34, 0, -71.5), *[(L2 - 32.55, 0, z) for z in (-74.5, -76.5, -78.5, -80.5, -83)], (L2 - 31, 0, asm.ZS - 34)],
             "roll_motor": [ring(ti, 38.5, 186, -8), ring(ti, 38.5, 186, 2.6), ring(ti, 26, 186, 2.6)],
             "signals": [ring(ti, 38.5, 174, -8), ring(ti, 38.5, 174, 2.6), ring(ti, 26, 174, 2.6)]}[n]
        R["fore"].append((n, 2.9 if n == SIGNALS else d[n], start + q))
    R["wrist"] = [("roll_motor", 2.9, [(-23.4, -4, -26), (-23.2, -4, -16), (-23, 0, 25), (-14, 0, 30)]),
                  ("signals", 2.9, [(-23.4, 4, -26), (-23.2, 4, -16), (-23, 7, 25), (0, 11, 26), (24, 8, 26), (33, 5, 25)])]
    R["grip"] = [("servo_lead", 1.8, [(33.2, -16.5, -8), (33.5, -8, -7.8), (47, -7.6, -7.6), (55, -19, 0)])]
    R["power"] = [("mains_live", 2.6, [(216.5, -44, 32), (242.5, -34, 36)]), ("mains_neutral", 2.6, [(216.5, -33, 32), (242.5, -48, 36)]),
                  ("mains_earth", 2.6, [(216.5, -22, 32), (242.5, -41, 14)]),
                  ("fused_12v", 2.3, [(216.5, 33, 32), (228.5, 28, 10)]), ("fuse_to_socket", 2.3, [(271.5, 28, 10), (276.5, 31, 28)]),
                  ("minus_12v", 2.3, [(216.5, 11, 32), (276.5, 24, 30)])]
    return R


def simplify(P, tol):
    """Fewer points, none further than tol from the path."""
    a, b = P[0], P[-1]
    u = b - a
    q = np.clip(((P - a) @ u) / max(u @ u, 1e-9), 0, 1)
    e = np.linalg.norm(P - a - q[:, None] * u, axis=1)
    k = int(e.argmax())
    return np.vstack([a, b]) if e[k] < tol else np.vstack([simplify(P[:k + 1], tol)[:-1], simplify(P[k:], tol)])


def solve(g):
    V, lo = raster(g)
    out = {}
    for name, d, pts in runs()[g]:
        D = ndimage.distance_transform_edt(~V)
        path = []
        for a, b in zip(pts, pts[1:]):
            ends = [np.clip(np.floor(np.array(p) - lo).astype(int), 0, np.array(V.shape) - 1) for p in (a, b)]
            c = 1 + 6 / np.maximum(D - d / 2 + 0.5, 0.25) ** 1.5
            c[D < d / 2] = 400          # only where there is no other way, and then reported by the exact check
            m = MCP_Geometric(c)
            m.find_costs([tuple(ends[0])], [tuple(ends[1])])
            q = np.array(m.traceback(tuple(ends[1])), float) + lo + 0.5
            q[0], q[-1] = a, b
            path += list(q if not path else q[1:])
        P = np.array(path)
        S = P.copy()
        fixed = [int(np.linalg.norm(P - np.array(p), axis=1).argmin()) for p in pts]
        for _ in range(12):             # round the steps off, but stay out of the plastic
            T = S.copy()
            T[1:-1] = (S[:-2] + 2 * S[1:-1] + S[2:]) / 4
            T[[0, -1]] = P[[0, -1]]
            i = np.clip(np.floor(T - lo).astype(int), 0, np.array(V.shape) - 1)
            ok = D[tuple(i.T)] >= d / 2 + 0.3
            S[ok] = T[ok]
        Q = simplify(S, 0.35)
        out[name] = {"d": d, "points": np.round(Q, 2).tolist(), "mm": round(float(np.linalg.norm(np.diff(Q, axis=0), axis=1).sum()), 1)}
        lim = np.indices(V.shape)
        for p, q in zip(S, S[1:]):
            c = (p + q) / 2 - lo - 0.5
            w = [slice(max(0, int(x - d / 2 - 1)), int(x + d / 2 + 2)) for x in c]
            V[tuple(w)] |= sum((lim[i][tuple(w)] - c[i]) ** 2 for i in range(3)) < (d / 2) ** 2
    return g, out


if __name__ == "__main__":
    old = json.loads(OUT.read_text()) if OUT.exists() else {}
    with mp.get_context("spawn").Pool(3) as p:
        for g, o in p.imap_unordered(solve, sys.argv[1:] or list(BOX)):
            old[g] = o
            print(g, {k: (len(v["points"]), v["mm"]) for k, v in o.items()})
    OUT.write_text(json.dumps(old, indent=1))
