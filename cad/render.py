"""Pictures for the docs: the assembled shoulder and the whole-arm layout."""
import cadquery as cq
import vtk
import shoulder as s

COL = {"output_gear": "#e8743b", "mid_gear": "#f2b134", "motor_pinion": "#c0392b",
       "test_lever": "#4a90c2", "plate": "#8f98a3", "base": "#6b7480", "brace": "#6b7480",
       "spacer": "#dddddd", "motor": "#30343a", "steel": "#c9ced6"}


def rgb(h):
    return [int(h[i:i + 2], 16) / 255 for i in (1, 3, 5)]


def shot(items, path, pos, target, up=(0, 1, 0), size=(1600, 1200), scale=170):
    ren = vtk.vtkRenderer(); ren.SetBackground(1, 1, 1)
    for shape, col, op in items:
        v, f = shape.val().tessellate(0.1, 0.2) if isinstance(shape, cq.Workplane) else shape.tessellate(0.1, 0.2)
        pts = vtk.vtkPoints(); [pts.InsertNextPoint(*p.toTuple()) for p in v]
        ca = vtk.vtkCellArray()
        for t in f:
            ca.InsertNextCell(3); [ca.InsertCellPoint(i) for i in t]
        pd = vtk.vtkPolyData(); pd.SetPoints(pts); pd.SetPolys(ca)
        n = vtk.vtkPolyDataNormals(); n.SetInputData(pd); n.SetFeatureAngle(30)
        m = vtk.vtkPolyDataMapper(); m.SetInputConnection(n.GetOutputPort())
        a = vtk.vtkActor(); a.SetMapper(m)
        a.GetProperty().SetColor(*rgb(col)); a.GetProperty().SetOpacity(op)
        a.GetProperty().SetAmbient(0.25); a.GetProperty().SetDiffuse(0.8)
        ren.AddActor(a)
    w = vtk.vtkRenderWindow(); w.SetOffScreenRendering(1); w.SetMultiSamples(8); w.SetSize(*size); w.AddRenderer(ren)
    c = ren.GetActiveCamera(); c.SetPosition(*pos); c.SetFocalPoint(*target); c.SetViewUp(*up)
    c.ParallelProjectionOn(); c.SetParallelScale(scale); ren.ResetCameraClippingRange()
    w.Render()
    g = vtk.vtkWindowToImageFilter(); g.SetInput(w); g.ReadFrontBufferOff()
    o = vtk.vtkPNGWriter(); o.SetFileName(path); o.SetInputConnection(g.GetOutputPort()); o.Write()


def motor(x, y, z, d=(0, 0, 1)):
    return cq.Workplane("XY", origin=(x, y, z)).rect(42.3, 42.3).extrude(40).edges("|Z").chamfer(4)


def shoulder_items(lever=True, deg=35, front=0.25):
    out = []
    for n, p in s.parts().items():
        if n == "test_lever" and not lever:
            continue
        if n in ("test_lever", "output_gear"):
            p = p.rotate((0, 0, 0), (0, 0, 1), deg if n == "test_lever" else 0)
        k = next(k for k in COL if n.startswith(k))
        out.append((p, COL[k], front if n == "plate_b" else 1))
    out.append((motor(*s.MOTOR, -46), COL["motor"], 1))
    out.append((s.cyl(8, -14, 74), COL["steel"], 1))
    out.append((s.cyl(8, -12, 72, s.MID), COL["steel"], 1))
    return out


def arm_items():
    """Real shoulder; everything past it is a size mock-up, not a designed part."""
    it = shoulder_items(False)
    L, a1, a2 = 215, 60, -15
    import math
    z0, z1 = s.LINK
    d = lambda a, r, o=(0, 0): (o[0] + r * math.cos(math.radians(a)), o[1] + r * math.sin(math.radians(a)))
    def bar(o, a, l, w0, w1):
        b = cq.Workplane("XY", origin=(0, 0, z0)).polyline([(0, -w0), (l, -w1), (l, w1), (0, w0)]).close().extrude(z1 - z0)
        b = b.union(s.cyl(2 * w0, z0, z1)).union(s.cyl(2 * w1, z0, z1, (l, 0)))
        return b.rotate((0, 0, 0), (0, 0, 1), a).translate((*o, 0))
    e = d(a1, L); w = d(a2, L, e); r = d(a2, 40, w); t = d(a2, 120, w)
    blue, grey = COL["test_lever"], "#b9c3cd"
    it += [(bar((0, 0), a1, L, 36, 24), blue, 1), (bar(e, a2, L, 26, 16), blue, 1)]
    it += [(s.cyl(98, z1 + 2, z1 + 18, e), COL["output_gear"], 1),
           (motor(*d(a1, -55, e), z1 + 2), COL["motor"], 1)]
    it += [(motor(*d(a2, -60, w), z1 + 2), COL["motor"], 1), (s.cyl(44, z1 + 2, z1 + 14, w), COL["output_gear"], 1)]
    zc = (z0 + z1) / 2
    roll = cq.Workplane("YZ", origin=(18, 0, zc)).rect(42.3, 42.3).extrude(40).edges("|X").chamfer(4)
    grip = cq.Workplane("YZ", origin=(62, 0, zc)).rect(40, 30).extrude(22)
    for y in (-16, 10):
        grip = grip.union(cq.Workplane("XY", origin=(84, y, zc - 8)).rect(38, 6, centered=False).extrude(16))
    for b, c in ((roll, COL["motor"]), (grip, grey)):
        it.append((b.rotate((0, 0, 0), (0, 0, 1), a2).translate((*w, 0)), c, 1))
    turn = cq.Workplane("XZ", origin=(5, s.FLOOR - 11, 30)).circle(95).extrude(18)
    stand = cq.Workplane("XZ", origin=(5, s.FLOOR - 30, 30)).circle(105).extrude(50)
    it += [(turn, COL["output_gear"], 1), (stand, grey, 1)]
    return it


if __name__ == "__main__":
    shot(shoulder_items(), "docs/shoulder.png", (250, 260, 700), (30, -30, 30), scale=165)
    shot(arm_items(), "docs/arm-layout.png", (230, 230, 800), (120, 10, 30), scale=265)
