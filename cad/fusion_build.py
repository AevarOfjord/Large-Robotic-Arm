"""Runs inside Fusion: saves every part as its own file and joins them in one assembly.

Call the stages in order from a script in Fusion: files (until none are left), then with an empty assembly
open tree(insert()), joints, links. The part files go in folders by kind. A screw or gear that is used many
times is one file, inserted many times. Printed parts carry the same names as the print files.
"""
import json
import math
import adsk.core
import adsk.fusion

D = "/Users/aevar/Developer/Large-Robotic-Arm/fusion/parts"          # the folder that to_fusion.py wrote, as Fusion sees it
PROJECT = "Large Robotic Arm"
FOLDERS = ("Printed", "Gearbox", "Hardware", "Electronics")


def data():
    return json.load(open(f"{D}/arm.json"))


def design():
    return adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)


def matrix(m):
    a = [float(v) for r in m for v in r]
    for k in (3, 7, 11):
        a[k] /= 10
    t = adsk.core.Matrix3D.create()
    t.setWithArray(a)
    return t


def comps(des):
    return {des.allComponents.item(i).name: des.allComponents.item(i) for i in range(des.allComponents.count)}


def paint(des, hexa):
    name = "Arm " + hexa
    for i in range(des.appearances.count):
        if des.appearances.item(i).name == name:
            return des.appearances.item(i)
    app = adsk.core.Application.get()
    src = None
    for i in range(app.materialLibraries.count):
        lib = app.materialLibraries.item(i)
        for k in range(lib.appearances.count):
            if src is None and lib.appearances.item(k).name in ("Plastic - Matte (White)", "Paint - Enamel Glossy (White)"):
                src = lib.appearances.item(k)
    ap = des.appearances.addByCopy(src, name)
    c = [int(hexa[k:k + 2], 16) for k in (1, 3, 5)]
    n = 0
    for i in range(ap.appearanceProperties.count):
        p = ap.appearanceProperties.item(i)
        if p.objectType.endswith("ColorProperty") and p.name == "Color":
            p.value = adsk.core.Color.create(*c, 255)
            n += 1
    assert n, [ap.appearanceProperties.item(i).name for i in range(ap.appearanceProperties.count)]
    return ap


def shelves():
    """The folders next to the assembly, by name. Makes the ones that are missing."""
    home = next(p for p in adsk.core.Application.get().data.dataProjects if p.name == PROJECT).rootFolder
    have = {f.name: f for f in home.dataFolders}
    for n in sorted({p["shelf"] for p in data()["parts"].values()}):
        if n not in have:
            have[n] = home.dataFolders.add(n)
    return have


def saved(have=None):
    """Every part file that is already in Fusion: (folder, name) -> file."""
    have = have or shelves()
    return {(n, x.name): x for n in {p["shelf"] for p in data()["parts"].values()} for x in have[n].dataFiles}


def files(limit=10):
    """Save each different part as a file of its own. Run it again until it says that none are left."""
    app = adsk.core.Application.get()
    have = shelves()
    done = saved(have)
    todo = [(n, p) for n, p in data()["parts"].items() if (p["shelf"], p["title"]) not in done]
    for n, p in todo[:limit]:
        doc = app.importManager.importToNewDocument(app.importManager.createSTEPImportOptions(f"{D}/{n}.step"))
        des = adsk.fusion.Design.cast(doc.products.itemByProductType("DesignProductType"))
        root = des.rootComponent
        for o in list(root.occurrences):            # the body belongs to the file itself, not to a part inside it
            for x in list(o.bRepBodies):
                x.moveToComponent(root)
            o.deleteMe()
        assert root.bRepBodies.count == 1 and root.occurrences.count == 0, n
        x = root.bRepBodies.item(0)
        x.name = p["title"]
        x.appearance = paint(des, p["colour"])
        doc.saveAs(p["title"], have[p["shelf"]], "", "")
        doc.close(False)
    return len(todo) - min(limit, len(todo)), "left"


def insert():
    """Insert each file once into the open assembly, linked to its file. tree() then places the copies."""
    root = design().rootComponent
    I = adsk.core.Matrix3D.create()
    lib = root.occurrences.addNewComponent(I)
    lib.component.name = "import"
    have = saved()
    by = {}
    for n, p in data()["parts"].items():
        by[n] = lib.component.occurrences.addByInsert(have[p["shelf"], p["title"]], I, True).component
    return by


def tree(by):
    """Put every part in its place, sorted by link and kind. `by` is what insert() returned."""
    des, J = design(), data()
    root = des.rootComponent
    I = adsk.core.Matrix3D.create()
    lib = next(o for o in root.occurrences if o.component.name == "import")
    assert set(by) >= set(J["parts"]), set(J["parts"]) - set(by)
    link, sub, carriers = {}, {}, {}
    for g, t in J["joints"]["titles"].items():
        o = root.occurrences.addNewComponent(I)
        o.component.name = t
        link[g] = o
        for f in FOLDERS:
            if any(p["group"] == g and p["folder"] == f for p in J["places"]):
                s = o.component.occurrences.addNewComponent(I)
                s.component.name = f"{t} {f.lower()}"
                sub[g, f] = s
    n, riders = 0, {p["group"] for p in J["places"]}
    for p in sorted(J["places"], key=lambda p: str(p["group"]).startswith("with:")):
        c, m, g = by[p["file"]], matrix(p["m"]), p["group"]
        if g is None:
            if "with:" + p["inst"] in riders:          # a carrier with its pins, a planet with its bearings
                h = root.occurrences.addNewComponent(I)
                h.component.name = p["inst"].replace("_", " ") + (" with pins" if p["inst"].endswith("_carrier") else " with bearings")
                h.component.occurrences.addExistingComponent(c, m)
                carriers[p["inst"]] = h
                o = h
            else:
                o = root.occurrences.addExistingComponent(c, m)
            o.attributes.add("arm", "inst", p["inst"])
        elif g.startswith("with:"):
            carriers[g[5:]].component.occurrences.addExistingComponent(c, m)
        else:
            sub[g, p["folder"]].component.occurrences.addExistingComponent(c, m)
        n += 1
    for g, o in link.items():
        o.attributes.add("arm", "inst", g)
    lib.deleteMe()
    return n


def occ(root):
    out = {}
    for o in root.occurrences:
        a = o.attributes.itemByName("arm", "inst")
        if a:
            out[a.value] = o
    return out


def joints():
    """Rigid links, five limited joints, two sliding jaws, and every gear on its own axis."""
    des, J = design(), data()
    root = des.rootComponent
    O, K = occ(root), J["joints"]
    for i in range(root.occurrences.count):
        o = root.occurrences.item(i)
        if o.childOccurrences.count:
            c = adsk.core.ObjectCollection.create()
            c.add(o)
            root.rigidGroups.add(c, True).name = o.component.name
    O["base"].isGroundToParent = True
    sk = root.sketches.add(root.xYConstructionPlane)
    sk.name = "Joint axes"
    sk.isComputeDeferred = True

    def axis(m, l):
        o = adsk.core.Point3D.create(*(m[k][3] / 10 for k in range(3)))
        e = adsk.core.Point3D.create(*(m[k][3] / 10 + m[k][2] * l for k in range(3)))
        ln = sk.sketchCurves.sketchLines.addByTwoPoints(sk.modelToSketchSpace(o), sk.modelToSketchSpace(e))
        ln.isConstruction = True
        return ln
    todo = [(j, j["a"], j["b"], "turn", 6) for j in K["main"]] + [(j, "grip", j["b"], "slide", 4) for j in K["slide"]]
    todo += [(K["pinion"], "grip", K["pinion"]["b"], "turn", 2)] + [(j, j["a"], j["b"], "turn", 1) for j in K["gears"]]
    lines = [axis(j["at"], l * j.get("sense", 1)) for j, *_, l in todo]      # positive is positive in the control software too
    sk.isComputeDeferred = False
    D_ = adsk.fusion.JointDirections.ZAxisJointDirection           # along the line that the joint sits on
    for (j, a, b, kind, _), ln in zip(todo, lines):
        g = adsk.fusion.JointGeometry.createByCurve(ln, adsk.fusion.JointKeyPointTypes.StartKeyPoint)
        # the first occurrence is the one that moves
        q = root.asBuiltJoints.createInput(O[b], O[a], g)
        (q.setAsRevoluteJointMotion if kind == "turn" else q.setAsSliderJointMotion)(D_)
        x = root.asBuiltJoints.add(q)
        x.name = j["name"]
        if "limit" in j:
            lim = x.jointMotion.rotationLimits if kind == "turn" else x.jointMotion.slideLimits
            lo, hi = j["limit"]
            f = math.radians(1) if kind == "turn" else 0.1
            lim.isMinimumValueEnabled = lim.isMaximumValueEnabled = True
            lim.minimumValue, lim.maximumValue = lo * f, hi * f
    sk.isLightBulbOn = False
    return root.asBuiltJoints.count


def links():
    """Tie every gear to its joint at the real ratio, and both jaws to the servo pinion."""
    des, J = design(), data()["joints"]
    root = des.rootComponent
    Q = {j.name: j for j in root.asBuiltJoints}
    V = adsk.core.ValueInput.createByString

    def link(a, b, va, vb):
        q = root.motionLinks.createInput(Q[a], Q[b])
        q.valueOne, q.valueTwo = V(va), V(vb.lstrip("-"))
        q.isReversed = vb.startswith("-")
        root.motionLinks.add(q).name = f"{b} follows {a}"
    for g in J["gears"]:
        link(g["follows"], g["name"], "360 deg", f"{g['ratio'] * 360:.6f} deg")
    link("jaw a", "jaw b", "10 mm", "10 mm")
    link("jaw a", "pinion", "10 mm", f"{J['pinion']['per_mm'] * 10:.6f} deg")
    return root.motionLinks.count
