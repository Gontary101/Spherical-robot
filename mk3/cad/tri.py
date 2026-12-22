"""
Triangulated surfaces with a known error, for every check that works on triangles (checks, sweep, sequence).

    V, F = tri(shape, tol)          every point of the real surface lies within tol of the triangles
    V, F, err = surface(shape, tol) the same with the error that was measured (it aims at tol, but may be a little more): cheaper, for callers that subtract err

CadQuery's own tessellate() does not promise that: its tolerance is relative to the length of each edge, so a ball of 300 mm radius asked for
"0.05" is up to 3 mm off. Here the tolerance is absolute, and the error is then measured: OpenCASCADE evaluates the exact surface at the centre
and at the three edge midpoints of every triangle. Over one triangle the error is close to a quadratic function that is zero at the corners;
the largest value of such a function is at most 1.07 times the largest of those four. SAFE covers that and the higher terms.
If the measured error is too large the mesh is refined; if that does not help, tri() raises instead of returning a surface it cannot vouch for.
"""
import tempfile

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepLib import BRepLib
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools
from OCP.StlAPI import StlAPI_Writer
from OCP.TopLoc import TopLoc_Location

SAFE, WELD = 1.25, 1e-3


def surface(shape, tol, ang=0.6):
    V, F, dev = _mesh(shape, tol / SAFE * 0.9, ang)
    return V, F, dev * SAFE + WELD


def tri(shape, tol, ang=0.6):
    lin = tol / SAFE * 0.9
    for _ in range(6):
        V, F, dev = _mesh(shape, lin, ang)
        if dev * SAFE + WELD <= tol:
            return V, F
        lin, ang = lin * max(0.25, min(0.8, 0.85 * tol / (dev * SAFE))), ang * 0.8
    raise RuntimeError(f"triangulation is {dev:.3f} mm off, wanted {tol}")


def _mesh(shape, lin, ang):
    for _ in range(5):                                                          # the mesher leaves out a face of a valid solid now and then; a little finer it does not
        BRepTools.Clean_s(shape.wrapped)
        BRepMesh_IncrementalMesh(shape.wrapped, lin, False, ang, False)
        BRepLib.UpdateDeflection_s(shape.wrapped)
        T = [BRep_Tool.Triangulation_s(f.wrapped, TopLoc_Location()) for f in shape.Faces()]
        if all(t is not None for t in T):
            break
        lin, ang = lin * 0.83, ang * 0.9
    else:
        raise RuntimeError("a face without triangles")
    dev = max(t.Deflection() for t in T)
    with tempfile.NamedTemporaryFile(suffix=".stl") as q:                        # the quickest way from OpenCASCADE to numpy (32 bit: 2e-5 mm)
        w = StlAPI_Writer()
        w.ASCIIMode = False
        w.Write(shape.wrapped, q.name)
        T = np.fromfile(q.name, np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), offset=84)["v"].astype(float)
    V = T.reshape(-1, 3)
    _, i, inv = np.unique(np.round(V / (WELD / 2)).astype(np.int64), axis=0, return_index=True, return_inverse=True)       # one vertex where faces meet
    V, F = V[i], inv.reshape(-1, 3)
    return V, F[(F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])], dev
