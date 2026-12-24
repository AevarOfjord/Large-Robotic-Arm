"""Enclosure for the 12 V supply: a vented sleeve round the metal case and a closed end for all the wiring.

x runs along the supply, from its blind end to its terminals. z = 0 is its underside. Nothing depends on the supply's
screw holes, because they differ between makers: rails hold it and pads stop it at both ends.
python power.py checks the fit and writes the STEP and STL files.
"""
import sys
from pathlib import Path
import cadquery as cq
from shapes import INSERT3, M3, box, csk, cyl, slot, xcyl

# ---- measure these on the real parts ----
CASE = (215, 115, 50)       # supply: length, width, height. The usual size, NOT measured on Aevar's
MAINS = -1                  # side with L, N and earth: -1 is on the left, looking at the terminals with the label side up
INLET = (27.8, 48.4)        # hole for the mains inlet, across and up. Makers list 27.25 to 27.8 by 47 to 48
INLET_HOLES = 40            # its two screws, across. Listed as 39 to 40
DC = 16.2                   # hole for the GX16 socket
DEEP = 34                   # inlet behind the panel; listed as 28 to 34

W = 3.0                     # walls
SIDE, UNDER, OVER, BACK = 8, 8, 14, 8       # air round the case
L, B, H = CASE
YI = B / 2 + SIDE                           # inside of the side walls
YO = YI + W
Z0, Z1 = -UNDER, H + OVER                   # inside of floor and top
X0, X1 = -BACK - W, L + 15                  # sleeve
X2 = L + 85                                 # outside of the panel
LAP = L + 3                                 # the end piece reaches this far into the sleeve
OPEN = (L - 30, X2 - 11)                    # top opening over the terminals
OY = 50                                     # half its width
LID_Y = 60
FOOT = 5
SLOT = 3.0                                  # width of the air slots, too narrow for a finger
INY = MAINS * (YI - 24.5)                   # centre of the inlet
DIV = MAINS * (YI - 50.5)                   # wall between mains and 12 V
ZC = (Z0 + Z1) / 2
SIDE_SCREWS = [(L + 9, z) for z in (Z0 + 14, Z1 - 14)]
LID_SCREWS = [(x, s * 55) for x in (X1 + 8, X2 - 6) for s in (-1, 1)]


def tube(x0, x1, y, z0, z1, r):
    return box((x0, x1), (-y, y), (z0, z1)).edges("|X").fillet(r)


def vent(l, t0, t1, at, turn=None):
    """Air slot with round ends, along x unless turned; at = its middle."""
    s = slot(l, SLOT, t0, t1)
    return (s.rotate((0, 0, 0), *turn) if turn else s).translate(at)


def words(text, at, size=5.5):
    """Letters cut 0.5 mm into the panel."""
    return cq.Workplane(cq.Plane((X2, *at), (0, 1, 0), (1, 0, 0))).text(text, size, -0.5, font="DejaVu Sans", kind="bold")


def skids(x0, x1):
    return [box((x0, x1), (s * 48 - 6, s * 48 + 6), (Z0 - W - FOOT, Z0 - W + 1)).edges("|X and <Z").chamfer(2) for s in (-1, 1)]


def rails(x0, x1):
    """Run the full length, so they print without supports."""
    out = [box((x0, x1), (s * 40 - 3, s * 40 + 3), (Z0 - 1, 0)) for s in (-1, 1)]
    out += [box((x0, x1), (s * 40 - 2, s * 40 + 2), (H + 0.8, Z1 + 1)) for s in (-1, 1)]
    for s in (-1, 1):
        for z in (6, H - 6):
            a, b = sorted((s * (B / 2 + 0.8), s * (YI + 1)))
            out.append(box((x0, x1), (a, b), (z - 2, z + 2)))
    return out


def sleeve(vents=True):
    s = tube(X0, X1, YO, Z0 - W, Z1 + W, 8).edges("<X").chamfer(2).cut(tube(X0 + W, X1 + 1, YI, Z0, Z1, 5))
    for r in rails(X0 + 1, L - 32) + skids(X0 + 2, X1):
        s = s.union(r)
    for sy in (-1, 1):              # end stops
        a, b = sorted((sy * (B / 2 - 14), sy * (YI + 1)))
        s = s.union(box((X0 + 1, -1), (a, b), (Z0 - 1, 9)))
    s = s.cut(box((OPEN[0], X1 + 1), (-OY, OY), (Z1 - 1, Z1 + W + 1)))
    if vents:
        rows = [(x, x + 40) for x in (6, 52, 98, 144)]
        for x0, x1 in rows:
            for k in range(-5, 6):
                y = k * 7.0
                if abs(abs(y) - 40) > 4.5:
                    for t in ((Z1 - 1, Z1 + W + 1), (Z0 - W - 1, Z0 + 1)):
                        s = s.cut(vent(x1 - x0, *t, ((x0 + x1) / 2, y, 0)))
            for z in (12.5, 19, 25, 31, 37.5):
                s = s.cut(vent(x1 - x0, -YO - 1, YO + 1, ((x0 + x1) / 2, 0, z), ((1, 0, 0), 90)))
        for k in range(-7, 8):
            s = s.cut(vent(32, X0 - 1, X0 + W + 1, (0, k * 7, 30), ((0, 1, 0), 90)))
    for x, z in SIDE_SCREWS:
        for a in (90, -90):         # flush countersunk screws from both sides
            s = s.cut(csk((0, 0), YO, YI - 1).rotate((0, 0, 0), (1, 0, 0), a).translate((x, 0, z)))
    return s


def end():
    """Holds the mains inlet and the 12 V socket. Prints standing on its panel."""
    g = 0.3
    s = tube(X1, X2, YO, Z0 - W, Z1 + W, 8).edges(">X").chamfer(1.2).cut(tube(X1 - 1, X2 - W, YI, Z0, Z1, 5))
    # the tongue grows out of the wall on a 45 degree ramp, so that nothing starts in the air
    s = s.union(tube(LAP, X1 + 12, YI - g, Z0 + g, Z1 - g, 5).union(tube(X1, X1 + 12, YI + 0.5, Z0 - 0.5, Z1 + 0.5, 5))
                .cut(tube(LAP - 1, X1 + 9, YI - 3.4, Z0 + 3.4, Z1 - 3.4, 3))
                .cut(tube(X1 + 5, X2 - W, YI, Z0, Z1, 5).faces("<X").chamfer(3.41)))
    s = s.cut(box((OPEN[0], OPEN[1]), (-OY, OY), (Z1 - 4, Z1 + W + 1)))
    for r in skids(X1, X2 - 1.2):
        s = s.union(r)
    inside = tube(LAP, X2 - 1, YI - g, Z0 + g, Z1 - g, 5)
    for sy in (-1, 1):
        a, b = sorted((sy * OY, sy * (YI + 1)))
        s = s.union(box((LAP, X2 - 1), (a, b), (Z1 - 9, Z1 + 1)).intersect(inside.union(tube(X1, X2 - 1, YO - 1, Z0, Z1 + 1, 6))))
        for x, z in SIDE_SCREWS:        # thick columns for the side inserts, down to the panel
            a, b = sorted((sy * (YI - 10.5), sy * (YI - g)))
            s = s.union(box((LAP, X2 - 1), (a, b), (z - 5, z + 5)))
    a, b = sorted((DIV - 1.2, DIV + 1.2))
    s = s.union(box((LAP, X2 - 1), (a, b), (Z0 + g, Z1 + W - 0.4)))
    # inlet with a boss behind each screw
    for sy in (-1, 1):
        y = INY + sy * INLET_HOLES / 2
        s = s.union(xcyl(8, X2 - 13, X2 - 1, (y, ZC)))
        for d in (-0.4, 0, 0.4):
            s = s.cut(xcyl(INSERT3 if d == 0 else M3, X2 - 10.5 if d == 0 else X2 - 3, X2 + 1, (y + d, ZC)))
    s = s.cut(box((X2 - 14, X2 + 1), (INY - INLET[0] / 2, INY + INLET[0] / 2), (ZC - INLET[1] / 2, ZC + INLET[1] / 2)))
    s = s.cut(xcyl(DC, X2 - 12, X2 + 1, (-MAINS * 28, ZC)))
    s = s.cut(words("12 V OUT", (-MAINS * 28, ZC + 20))).cut(words("MAINS IN", (INY, ZC + 34), 5))
    for x, z in SIDE_SCREWS:
        for sy in (-1, 1):
            c = cq.Workplane("XZ", origin=(x, sy * (YI - 4) + 6, z)).circle(INSERT3 / 2).extrude(12)
            s = s.cut(c.intersect(box((LAP - 1, X2), *(((YI - 8, YI + 1),) if sy > 0 else ((-YI - 1, -YI + 8),)), (Z0, Z1))))
    for x, y in LID_SCREWS:
        s = s.cut(cyl(INSERT3, Z1 - 7, Z1 + W + 1, (x, y)))
    for y in (MAINS * 40, -MAINS * 20):     # loops for cable ties on the floor
        t = box((X2 - 45, X2 - 1), (y - 9, y + 9), (Z0 - 1, Z0 + 5)).cut(box((X2 - 41, X2 - 37), (y - 5, y + 5), (Z0, Z0 + 6)))
        s = s.union(t.cut(box((X2 - 46, X2), (y - 6, y + 6), (Z0 + 3, Z0 + 6))).cut(box((X2 - 41, X2 - 37), (y - 10, y + 10), (Z0 + 0.6, Z0 + 2.6))))
    return s


def lid():
    """Screwed down, so that the terminals can only be reached with a tool. Prints with its outside on the bed."""
    z = Z1 + W
    s = box((OPEN[0] - 5, X2 - 1.5), (-LID_Y, LID_Y), (z, z + W)).edges("|Z").fillet(5).edges(">Z").chamfer(1)
    s = s.union(box((OPEN[0] + 0.4, OPEN[1] - 0.4), (-OY + 0.4, OY - 0.4), (z - W, z + 0.5))
                .cut(box((OPEN[0] + 2.8, OPEN[1] - 2.8), (-OY + 2.8, OY - 2.8), (z - W - 1, z))))
    s = s.union(box((OPEN[0] - 8, OPEN[0] + 3), (-30, 30), (Z1 - 2.4, Z1 - 0.3)).union(box((OPEN[0] + 0.4, OPEN[0] + 3), (-30, 30), (Z1 - 2.4, z + 0.5))))
    s = s.cut(box((LAP - 1, OPEN[1] + 1), (DIV - 1.6, DIV + 1.6), (z - W - 3, z)))
    for sy in (-1, 1):                      # lips either side of the dividing wall
        a, b = sorted((DIV + sy * 1.7, DIV + sy * 3.9))
        s = s.union(box((LAP, OPEN[1] - 1), (a, b), (z - W - 3, z + 0.5)))
    for x, y in LID_SCREWS:
        s = s.cut(csk((x, y), z + W, z - 1))
    return s


def fit_ring():
    """A slice of the sleeve: it must slide along the real supply before the big part is printed."""
    return sleeve(False).intersect(box((100, 106), (-200, 200), (-100, 200)))


def fit_panel():
    """The panel's holes on a thin tile."""
    return end().intersect(box((X2 - 3, X2 + 1), (-YO + 9, YO - 9), (ZC - 33, ZC + 33)))


def bought():
    """Simple shapes for the checks: the supply, and the room that the connectors and their plugs need."""
    s = -MAINS
    return {
        "supply": box((0, L), (-B / 2, B / 2), (0, H)),
        "inlet": box((X2 - DEEP, X2), (INY - 13.6, INY + 13.6), (ZC - 24, ZC + 24)).union(
            box((X2, X2 + 3), (INY - 24.6, INY + 24.6), (ZC - 29.3, ZC + 29.3))),
        "inlet_tabs": box((X2 - DEEP - 22, X2 - DEEP), (INY - 12, INY + 12), (ZC - 20, ZC + 20)),
        "dc_socket": xcyl(16, X2 - 22, X2 + 10, (s * 28, ZC)).union(xcyl(21.5, X2 - 6.5, X2 - 3, (s * 28, ZC))),
        "fuse": box((X2 - 70, X2 - 30), (s * 28 - 10, s * 28 + 10), (Z0 + 8, Z0 + 28)),
    }


PARTS = {"psu_sleeve": (sleeve, ("y", -90), 4, 25), "psu_end": (end, ("y", 90), 4, 40), "psu_lid": (lid, ("x", 180), 4, 40),
         "psu_fit_ring": (fit_ring, ("y", 90), 4, 40), "psu_fit_panel": (fit_panel, ("y", 90), 4, 40)}


def check(P):
    vol = lambda a, b: a.intersect(b).val().Volume() if a.intersect(b).vals() else 0
    bad = []
    G = bought()
    all_ = {**{k: P[k] for k in ("psu_sleeve", "psu_end", "psu_lid")}, **G}
    n = list(all_)
    for i, a in enumerate(n):
        for b in n[i + 1:]:
            v = vol(all_[a], all_[b])
            if v > 0.5:
                bad.append(f"{a} and {b} overlap by {v:.1f} mm3")
    # the supply slides in from the open end; the end piece pushes in after it; the lid goes on last
    for x in range(10, 260, 25):
        if vol(P["psu_sleeve"], G["supply"].translate((x, 0, 0))) > 0.5:
            bad.append(f"supply jams {x} mm out")
    for x in range(1, 20, 3):
        if vol(P["psu_sleeve"], P["psu_end"].translate((x, 0, 0))) > 0.5:
            bad.append(f"end piece jams {x} mm out")
    for x in (3, 6, 9):
        if vol(P["psu_lid"].translate((x, 0, 0)), P["psu_sleeve"]) > 0.5:
            bad.append(f"lid jams {x} mm out")
    # metal that can be touched from outside must stay 2 mm of plastic away from the mains space
    e = P["psu_end"]
    probes = [xcyl(INSERT3, X2 - 12.4, X2 - 10.6, (INY + sy * INLET_HOLES / 2, ZC)) for sy in (-1, 1)]
    probes += [cyl(INSERT3, Z1 - 8.9, Z1 - 7.1, (x, y)) for x, y in LID_SCREWS]
    for x, z in SIDE_SCREWS:
        for sy in (-1, 1):
            a, b = sorted((sy * (YI - 10.4), sy * (YI - 8.1)))
            probes.append(box((x - 2, x + 2), (a, b), (z - 2, z + 2)))
    for q in probes:
        if vol(e, q) < 0.98 * q.val().Volume():
            bad.append("a screw comes too close to the mains space")
    # a straight driver from above to the terminals and from outside to every screw
    for y in range(-44, 45, 11):
        t = cyl(8, H - 25, 200, (L - 8, y))
        for k in ("psu_sleeve", "psu_end"):
            if vol(P[k], t) > 0.5:
                bad.append(f"no way to a terminal screw at y {y}")
    return bad


if __name__ == "__main__":
    import trimesh, numpy as np
    from meshes import to_trimesh
    from export import mass
    root = Path(__file__).parent.parent
    rows = []
    P = {k: f[0]() for k, f in PARTS.items()}
    bad = check(P)
    (root / "stl/7-power-supply").mkdir(parents=True, exist_ok=True)
    (root / "step").mkdir(exist_ok=True)
    for k, (f, turn, walls, infill) in PARTS.items():
        cq.exporters.export(P[k], str(root / "step" / f"{k}.step"))
        t = to_trimesh(P[k], 0.02, 0.12)
        t.apply_transform(trimesh.transformations.rotation_matrix(np.radians(turn[1]), {"x": [1, 0, 0], "y": [0, 1, 0]}[turn[0]]))
        t.apply_translation(-np.array([*t.bounds.mean(axis=0)[:2], t.bounds[0][2]]))
        t.export(root / "stl/7-power-supply" / f"{k}.stl")
        n, z = t.face_normals, t.triangles_center[:, 2]
        flat = t.area_faces[(n[:, 2] < -0.9) & (z > 0.3)].sum() / 100
        foot = t.area_faces[(n[:, 2] < -0.9) & (z < 0.05)].sum() / 100
        size = np.ptp(t.bounds, axis=0)
        print(k, "x".join(f"{v:.0f}" for v in size), f"{mass(t, walls, infill):.0f} g, bed {foot:.0f} cm2, flat ceilings {flat:.1f} cm2")
        rows.append(dict(file=f"7-power-supply/{k}.stl", size="x".join(f"{v:.0f}" for v in size), walls=walls, infill=infill, grams=round(float(mass(t, walls, infill)))))
        if not t.is_watertight or len(t.split(only_watertight=False)) != 1 or max(size) > 250:
            bad.append(f"{k}: closed {t.is_watertight}, pieces {len(t.split(only_watertight=False))}, size {size.round()}")
    print("PROBLEMS:", *(bad or ["none"]), sep="\n  ")
    sys.exit(bool(bad))
