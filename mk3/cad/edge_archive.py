"""Generate reduced, uncoupled PA11 replay for local section comparisons."""
import hashlib
import json
from pathlib import Path
import tempfile
import sys
from unittest.mock import patch
import numpy as np
from scipy import sparse
import probe_interfaces as D

splu = sparse.linalg.splu


class FileFactor:
    """Re-factor each unmodified matrix on request so we never keep 41 LUs."""
    def __init__(self, path, A):
        self.path = path
        sparse.save_npz(self.path, A, compressed=False)

    def solve(self, rhs):
        return splu(sparse.load_npz(self.path)).solve(rhs)


def replay(directory, dest):
    for fn, digest in {"torus-loads.json": "0f4131cbf639812b6b77c7c686788cb1787623f72b550cf426c567d28ec3f667",
                       "torus-contact.log": "ec8b81a6057eeb0df4039403f4fde108a6e079657cf887e6b6b47c744768902a"}.items():
        assert hashlib.sha256((directory / fn).read_bytes()).hexdigest() == digest
    data = json.loads((directory / "torus-loads.json").read_text())
    with tempfile.TemporaryDirectory() as tmp:
        def delayed(A):
            return FileFactor(Path(tmp) / ("%03d.npz" % len(list(Path(tmp).glob("*.npz")))), A)
        with patch.object(sparse.linalg, "splu", delayed):
            H, = D.C.wheels(nominal_only=True)
            print("wheel constructed")
            case = D.archived(H, data, 45, 155, 6270)
        # Real FE nodal coordinates of both faces adjacent to the corner, sorted along contour.
        r, y = H.m.X.T
        ri, yo = D.C.W.RI, D.C.W.Y_S0
        nodes = H.m.X[((abs(r-ri) < 1e-6) & (y >= yo - 1e-6) & (y < yo + 11)) |
                      ((abs(y-yo) < 1e-6) & (r >= ri - 1e-6) & (r < ri + 11))]
        nodes = nodes[np.argsort(nodes[:,0]-nodes[:,1])]
        # Confirm actual contiguous quadratic edges, including each midside.
        tri = H.m.T
        edges = np.vstack([tri[:, [k, (k+1)%3, k+3]] for k in range(3)])
        edges = {tuple(v) for v in np.vstack((edges,edges[:,[1,0,2]]))}
        node_id = H.tree.query(nodes)[1]
        assert len(nodes)%2 and all((i,k,j) in edges for i,j,k in zip(node_id[::2],node_id[1::2],node_id[2::2]))
        print("FE nodes at local PA11 corner",nodes)
        angles = np.arange(128)*360./128
        moved = np.array([D.samples(case, a, nodes) for a in angles])
        assert len(case["c"].U)==41 and len(H.stop)==41
        direct = D.samples(case, D.static(), nodes)
        ii = np.argmin(np.linalg.norm(nodes-[ri,yo], axis=1))
        assert np.allclose(nodes[ii], [ri,yo])
        assert np.allclose(direct[ii], [246.3468, 64.8064], atol=1e-4, rtol=0.)
        print("replayed physical corner",direct[ii])
        np.savez(dest, angles=angles, nodes=nodes, moved=moved, corner=ii, direct=direct)
        if "--fixture" in sys.argv:
            import test_wheel_trim
            test_wheel_trim.run(H,case)


if __name__ == "__main__":
    import sys
    replay(Path(sys.argv[1]), Path(sys.argv[2]))
