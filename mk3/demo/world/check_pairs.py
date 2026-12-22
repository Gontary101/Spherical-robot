"""Quick look at which objects of an export cut into each other (seconds, for one part of the world; check_overlap.py is the full test).

    <bpy python> export_visible.py out/x.blend out/x.npz;  python3 check_pairs.py out/x.npz
"""
import sys

import fcl
import numpy as np

import check_overlap as C


def main(path):
    N, M, _, _ = C.load(path)
    N = [n for n in N if not n.startswith("far_")]
    B = {n: (M[n][0].min(0), M[n][0].max(0)) for n in N}
    for i, a in enumerate(N):
        for b in N[i + 1:]:
            lo, hi = np.maximum(B[a][0], B[b][0]), np.minimum(B[a][1], B[b][1])
            if (hi <= lo).any():
                continue
            G = []
            for n in (a, b):                                  # only the triangles that reach into the common box
                v, f = M[n]
                t = v[f]
                G.append((v, f[((t.max(1) >= lo - 1e-6) & (t.min(1) <= hi + 1e-6)).all(1)]))
            if min(len(g[1]) for g in G) == 0:
                continue
            r = fcl.CollisionResult()
            fcl.collide(fcl.CollisionObject(C.model(*G[0])), fcl.CollisionObject(C.model(*G[1])), fcl.CollisionRequest(num_max_contacts=4000, enable_contact=True), r)
            if r.contacts:
                p = np.array([c.pos for c in r.contacts])
                print(a, "x", b, len(p), "contacts, from", p.min(0).round(3), "to", p.max(0).round(3), flush=True)


if __name__ == "__main__":
    main(sys.argv[1])
