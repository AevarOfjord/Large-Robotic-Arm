"""Pictures from the cached meshes. Run build.py first; needs a display (xvfb-run works)."""
import sys
from pathlib import Path
import numpy as np
import vtk
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray
import trimesh
from assembly import frames

ROOT = Path(__file__).parent.parent
WHITE, DARK, ORANGE, STEEL, GOLD = "#e9ebee", "#30343b", "#f0702a", "#aeb4bc", "#e0a93a"
COL = {"floor": DARK, "base_shell": WHITE, "rear_panel": DARK, "deck": DARK, "turntable": WHITE, "turret": WHITE,
       "turret_back": DARK, "shoulder_cap": DARK, "upper_link": WHITE, "upper_cover": ORANGE,
       "fore_upper": WHITE, "fore_lower": WHITE, "elbow_cap": DARK, "tilt_cup": DARK, "tilt_cap": DARK, "tilt_collar": DARK,
       "wrist_body": WHITE, "motor_flange": DARK, "nose": WHITE, "roll_hub": DARK, "grip_body": DARK, "grip_lid_a": DARK, "grip_lid_b": DARK,
       "jaw_a": ORANGE, "jaw_b": ORANGE}


def colour(n):
    if n in COL:
        return COL[n]
    if "motor" in n or "stop" in n:
        return DARK
    if "needle" in n:
        return STEEL
    if "planet" in n:
        return GOLD
    if "sun" in n or "carrier" in n or "pinion" in n:
        return ORANGE
    return STEEL if any(k in n for k in ("bearing", "pin", "spacer", "sleeve")) else "#8f98a3"


def scene(items, path, pos, target, scale, size=(1500, 1500)):
    ren = vtk.vtkRenderer()
    ren.SetBackground(1, 1, 1)
    for v, f, col, op in items:
        pd, pts, ca = vtk.vtkPolyData(), vtk.vtkPoints(), vtk.vtkCellArray()
        pts.SetData(numpy_to_vtk(np.asarray(v, float), deep=True))
        ff = np.hstack([np.full((len(f), 1), 3), f]).astype(np.int64).ravel()
        ca.ImportLegacyFormat(numpy_to_vtkIdTypeArray(ff, deep=True))
        pd.SetPoints(pts); pd.SetPolys(ca)
        n = vtk.vtkPolyDataNormals(); n.SetInputData(pd); n.SetFeatureAngle(28)
        m = vtk.vtkPolyDataMapper(); m.SetInputConnection(n.GetOutputPort())
        a = vtk.vtkActor(); a.SetMapper(m)
        p = a.GetProperty()
        p.SetColor(*[int(col[i:i + 2], 16) / 255 for i in (1, 3, 5)])
        p.SetOpacity(op); p.SetAmbient(0.22); p.SetDiffuse(0.75); p.SetSpecular(0.15); p.SetSpecularPower(20)
        ren.AddActor(a)
    for d, i in (((0.4, 1, 0.8), 0.75), ((-1, 0.3, 0.5), 0.35), ((0.6, -0.2, -1), 0.3), (tuple(np.array(pos) / 1000), 0.45)):
        l = vtk.vtkLight(); l.SetLightTypeToSceneLight(); l.SetPositional(False)
        l.SetPosition(*d); l.SetFocalPoint(0, 0, 0); l.SetIntensity(i); ren.AddLight(l)
    w = vtk.vtkRenderWindow(); w.SetOffScreenRendering(1); w.SetMultiSamples(8); w.SetSize(*size); w.AddRenderer(ren)
    c = ren.GetActiveCamera(); c.SetPosition(*(np.array(target) + np.array(pos))); c.SetFocalPoint(*target)
    c.SetViewUp(0, 1, 0); c.ParallelProjectionOn(); c.SetParallelScale(scale); ren.ResetCameraClippingRange()
    w.Render()
    g = vtk.vtkWindowToImageFilter(); g.SetInput(w); g.ReadFrontBufferOff()
    o = vtk.vtkPNGWriter(); o.SetFileName(str(path)); o.SetInputConnection(g.GetOutputPort()); o.Write()


def load():
    P = {}
    for f in sorted((ROOT / "build").glob("*.ply")):
        g, n = f.stem.split("__")
        P[n] = (g, trimesh.load(f, process=False))
    return P


def small(pose):
    """The bought parts and plugs that stay in sight."""
    import hardware as hw
    from meshes import to_trimesh
    F, out = frames(**pose), []
    for i in hw.items():
        n = i.name
        if i.kind == "countersunk" or n in ("power_switch", "stop_button", "power_socket", "servo"):
            c = "#c03030" if n == "stop_button" else STEEL if n == "power_socket" else "#1c1e22"
        elif i.kind == "plug":
            c = ORANGE if n.startswith("cover") else DARK if n.startswith("back") else WHITE
        else:
            continue
        t = to_trimesh(i.solid(), 0.05, 0.2)
        out.append((trimesh.transform_points(t.vertices, F[i.group]), t.faces, c, 1))
    return out


def posed(P, pose, skip=(), clear=(), shift=None):
    F, out = frames(**pose), []
    for n, (g, t) in P.items():
        if n in skip:
            continue
        v = trimesh.transform_points(t.vertices, F[g])
        if shift and n in shift:
            v = v + np.array(shift[n])
        out.append((v, t.faces, colour(n), 0.18 if n in clear else 1))
    return out


if __name__ == "__main__":
    P = load()
    D = ROOT / "docs"
    reach = dict(base=25, shoulder=25, elbow=75, wrist=35, roll=0)
    which = sys.argv[1:] or ["arm", "back", "parked", "inside", "gearbox", "test", "supply"]
    if "arm" in which:
        scene(posed(P, reach) + small(reach), D / "arm.png", (520, 330, 900), (110, -20, 0), 330)
    if "back" in which:
        scene(posed(P, reach) + small(reach), D / "arm-back.png", (-800, 330, -620), (110, -20, 0), 330)
    if "parked" in which:
        park = dict(shoulder=-110, elbow=135, wrist=-100)
        scene(posed(P, park) + small(park), D / "arm-parked.png", (300, 220, 900), (-70, -40, 0), 300)
    if "inside" in which:
        c = {"base_shell", "deck", "turntable", "turret", "turret_back", "upper_cover", "fore_upper", "fore_lower", "tilt_cup",
             "wrist_body", "nose", "motor_flange", "grip_body", "grip_lid_a", "grip_lid_b", "shoulder_gearbox", "elbow_gearbox",
             "base_gearbox", "tilt_gearbox", "shoulder_cap", "elbow_cap", "tilt_cap"}
        scene(posed(P, reach, clear=c), D / "arm-inside.png", (520, 330, 900), (110, -20, 0), 330)
    if "gearbox" in which:
        order = ["motor", "gearbox", "sun", "planet1", "pin1", "carrier1", "planet2", "pin2", "carrier2",
                 "bearing_a", "spacer", "bearing_b", "cap", "sleeve"]
        off = [-70, 0, 45, 75, 75, 100, 135, 135, 165, 190, 205, 220, 250, 285]
        items = []
        F = np.eye(4)
        for n, (g, t) in P.items():
            if not n.startswith("shoulder_") or n == "shoulder_stop":
                continue
            k = next(i for i, o in enumerate(order) if n[9:].startswith(o))
            v = t.vertices + (np.array([-205, 0, 0]) * 0) + np.array([0, 0, off[k] + (13 if "needle" in n else 0)])
            items.append((v, t.faces, colour(n), 1))
        scene(items, D / "gearbox.png", (900, 330, 260), (0, -5, 95), 165, (2000, 1000))
    if "test" in which:         # as printed, lying flat
        t = trimesh.load(ROOT / "stl" / "0-test-first" / "gear_test.stl")
        t.apply_transform(trimesh.transformations.rotation_matrix(-np.pi / 2, [1, 0, 0]))
        scene([(t.vertices, t.faces, GOLD, 1)], D / "gear-test.png", (0, 900, 500), (0, 5, 0), 92, (1500, 1400))
    if "supply" in which:
        import power
        from shapes import cyl as cyl_
        from meshes import to_trimesh

        def it(s, c, d=(0, 0, 0)):          # the box is drawn with z up, the arm with y up
            t = to_trimesh(s, 0.05, 0.2)
            v = t.vertices + np.array(d)
            return np.c_[v[:, 0], v[:, 2], -v[:, 1]], t.faces, c, 1
        S, E, C, B = power.sleeve(), power.end(), power.lid(), power.bought()
        tint = dict(supply=STEEL, inlet="#111111", inlet_tabs=GOLD, dc_socket=STEEL, fuse="#c03030")
        near = [it(B[k], tint[k]) for k in ("inlet", "dc_socket")]
        head = lambda m: it(m, "#1c1e22")
        near += [head(cyl_(5.8, power.Z1 + 2 * power.W - 1.2, power.Z1 + 2 * power.W - 0.1, q)) for q in power.LID_SCREWS]
        near += [head(cyl_(5.8, power.YO - 1.2, power.YO - 0.1).rotate((0, 0, 0), (1, 0, 0), a).translate((x, 0, z))) for x, z in power.SIDE_SCREWS for a in (90, -90)]
        scene([it(S, WHITE), it(E, DARK), it(C, DARK), *near], D / "supply.png", (600, 450, 600), (140, 28, 0), 172)
        scene([it(S, WHITE), it(E, DARK), it(C, DARK, (0, 0, 110)), *[it(s, tint[k]) for k, s in B.items()]],
              D / "supply-inside.png", (600, 700, 450), (150, 60, 0), 165)
