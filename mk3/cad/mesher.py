"""Solid meshes of gmsh: for the calculations, and for checks.py, which asks whether every part that carries load can be meshed at all."""
import gmsh

WAYS = ((1, 1.0), (6, 1.0), (1, .97), (5, .97))                     # kind of surface mesh, factor on the size: where the kernel stumbles over its own surface mesh, another one
SHORT = 0.3                                                         # mm: shorter edges and narrower faces are slivers that no workshop makes and no mesh likes


def fill(model, h=8.0, least=1.2, curve=10, log=print):
    """model() puts the shapes into a fresh session of gmsh, which stays open with the finished mesh -> (what model() gave, which of the WAYS did it). A new session for each way: an old one repeats its error."""
    for k, (alg, q) in enumerate(WAYS):
        gmsh.initialize(["-nt", "1"], interruptible=False)
        for name, v in (("General.Terminal", 0), ("Mesh.MeshSizeMax", h), ("Mesh.MeshSizeMin", least), ("Mesh.MeshSizeFromCurvature", curve), ("Mesh.SecondOrderLinear", 1),      # straight edges: thin sheets with small discs, curved elements would fold
                        ("Mesh.Algorithm", alg), ("Mesh.MeshSizeFactor", q)):
            gmsh.option.setNumber(name, v)
        out = model()
        gmsh.model.occ.synchronize()
        try:
            gmsh.model.mesh.generate(3)
            return out, k
        except Exception as e:
            log(f"   mesh {k}: {e}")
            gmsh.finalize()
            if k == len(WAYS) - 1:
                raise


def alone(job):
    """(name, file of the shape) -> (name, way that did it or None, what the kernel said, nodes)"""
    name, f = job
    said = []
    try:
        k = fill(lambda: gmsh.model.occ.importShapes(f), log=said.append)[1]
        n = len(gmsh.model.mesh.getNodes()[0])
        gmsh.finalize()
        return name, k, said, n
    except Exception:
        return name, None, said, 0


def slivers(s):
    """Edges and faces of a shape below SHORT: [(what, size, place)]. Width of a face: that of the rectangle with its area and edge length."""
    out, at = [], lambda q: [round(x, 1) for x in q.Center().toTuple()]
    for e in s.Edges():
        if e.geomType() != "OTHER" and 1e-6 < e.Length() < SHORT:
            out.append(("edge", round(e.Length(), 3), at(e)))
    for f in s.Faces():
        a, p = f.Area(), sum(e.Length() for e in f.Edges()) / 2
        w = (p - (p * p - 4 * a) ** .5) / 2 if p * p > 4 * a else a ** .5
        if w < SHORT:
            out.append(("face", round(w, 3), at(f)))
    return out
