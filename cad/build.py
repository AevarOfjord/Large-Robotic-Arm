"""Build every part once and cache the meshes in build/ for the checks and pictures."""
import multiprocessing as mp
import sys
from pathlib import Path
import trimesh

OUT = Path(__file__).parent.parent / "build"


def job(n):
    import assembly as asm
    from meshes import to_trimesh
    if n.startswith("act:"):
        A = asm.actuators()
        for k, (g, s) in A.items():
            to_trimesh(s).export(OUT / f"{g}__{k}.ply")
        return n, 0
    g, f = asm.place_names()[n]
    try:
        s = f()
    except Exception as e:
        raise RuntimeError(n) from e
    t = to_trimesh(s)
    t.export(OUT / f"{g}__{n}.ply")
    return n, s.solids().size()


if __name__ == "__main__":
    import assembly as asm
    OUT.mkdir(exist_ok=True)
    names = sys.argv[1:] or ["act:"] + list(asm.place_names())
    with mp.get_context("spawn").Pool(3, maxtasksperchild=6) as p:
        for n, k in p.imap_unordered(job, names):
            if k > 1:
                print("WARNING", n, "is", k, "separate solids")
    print("built", len(names))
