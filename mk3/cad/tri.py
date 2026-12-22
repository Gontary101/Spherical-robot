"""
Triangulated surfaces with a known error, for every check that works on triangles (checks, sweep, sequence).

    V, F = tri(shape, tol)          every point of the real surface lies within tol of the triangles

CadQuery's own tessellate() does not promise that: its tolerance is relative to the length of each edge, so a ball of 300 mm radius asked for
"0.05" is up to 3 mm off. Here the tolerance is absolute, and the error is then measured: OpenCASCADE evaluates the exact surface at the centre
and at the three edge midpoints of every triangle. Over one triangle the error is close to a quadratic function that is zero at the corners;
the largest value of such a function is at most 1.07 times the largest of those four. SAFE covers that and the higher terms.
If the measured error is too large the mesh is refined; if that does not help, tri() raises instead of returning a surface it cannot vouch for.
"""
import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepLib import BRepLib
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools
from OCP.TopAbs import TopAbs_Orientation
from OCP.TopLoc import TopLoc_Location

SAFE, WELD = 1.25, 1e-3


def tri(shape, tol, ang=0.6):
    lin = tol / SAFE * 0.9
    for _ in range(4):
        V, F, dev = _mesh(shape, lin, ang)
        if dev * SAFE + WELD <= tol:
            return V, F
        lin, ang = lin * 0.4, ang * 0.6
    raise RuntimeError(f"triangulation is {dev:.3f} mm off, wanted {tol}")


def _mesh(shape, lin, ang):
    BRepTools.Clean_s(shape.wrapped)
    BRepMesh_IncrementalMesh(shape.wrapped, lin, False, ang, False)
    BRepLib.UpdateDeflection_s(shape.wrapped)
    vs, fs, n, dev = [], [], 0, 0.0
    for f in shape.Faces():
        loc = TopLoc_Location()
        t = BRep_Tool.Triangulation_s(f.wrapped, loc)
        if t is None:
            raise RuntimeError("a face without triangles")
        dev = max(dev, t.Deflection())
        v = np.array([(p.X(), p.Y(), p.Z()) for p in map(t.Node, range(1, t.NbNodes() + 1))])
        if not loc.IsIdentity():
            M = loc.Transformation()
            v = v @ np.array([[M.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)]).T + np.array([M.Value(i, 4) for i in (1, 2, 3)])
        q = np.array([t.Triangle(i).Get() for i in range(1, t.NbTriangles() + 1)]) - 1
        vs.append(v)
        fs.append((q[:, ::-1] if f.wrapped.Orientation() == TopAbs_Orientation.TopAbs_REVERSED else q) + n)
        n += len(v)
    V, F = np.concatenate(vs), np.concatenate(fs)
    # one vertex where faces meet; slivers that collapse go
    _, i, inv = np.unique(np.round(V / (WELD / 2)).astype(np.int64), axis=0, return_index=True, return_inverse=True)
    V, F = V[i], inv.reshape(-1)[F]
    return V, F[(F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])], dev
