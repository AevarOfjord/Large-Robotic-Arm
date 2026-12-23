"""CadQuery solids to watertight meshes, for fast collision checks and STL export."""
import manifold3d as mf
import numpy as np
import trimesh


def to_trimesh(shape, tol=0.03, ang=0.2):
    vs, fs, n = [], [], 0
    for v in shape.vals():
        for sol in (v.Solids() or [v]):
            p, f = sol.tessellate(tol, ang)
            vs.append(np.array([q.toTuple() for q in p]))
            fs.append(np.array(f) + n)
            n += len(p)
    t = trimesh.Trimesh(np.vstack(vs), np.vstack(fs), process=False)
    t.merge_vertices(digits_vertex=5)
    t.update_faces(t.nondegenerate_faces(height=1e-9))
    t.remove_unreferenced_vertices()
    return t


def to_manifold(shape, tol=0.05, ang=0.25):
    t = to_trimesh(shape, tol, ang)
    m = mf.Mesh64(np.asarray(t.vertices, float), np.asarray(t.faces, np.uint64))
    m.merge()
    return mf.Manifold(m)
