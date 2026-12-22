"""Finding the own place in a known map, put down anywhere.   reloc.py <map.npz from slam.py> <its keyframes.npz> <keyframes.npz of another drive> <out.npz> [name=value ...]
Every piece of the other drive is one try, without any idea where it is: look over the whole map, all headings. The answer is a place, or "not sure".
Options: way = metres driven for one try (10; 0: a single scan, standing), step = m between tries."""
import sys

import numpy as np

import loops as L
import slam


def load(name):
    z = np.load(name)
    n = np.r_[0, np.cumsum(z["kf_n"])]
    T, x = z["T"][z["kf"]], z["kf_x"]
    return T, [x[a:b] for a, b in zip(n, n[1:])], z["t"][z["kf"]], np.r_[0, np.cumsum(np.linalg.norm(np.diff(T[:, :3, 3], axis=0), axis=1))]


def main():
    o = {k: float(v) for k, v in (a.split("=") for a in sys.argv[5:])}
    m = np.load(sys.argv[1])
    T, X, t, way = load(sys.argv[2])
    M = L.pieces(m["T"], X, way)
    T1, X1, t1, way1 = load(sys.argv[3])
    d, step, out = o.get("way", L.PIECE), o.get("step", 10.0), []
    if d:
        Q = L.pieces(T1, X1, way1, d, step)
    else:
        Q = []
        for s in np.arange(way1[0], way1[-1], step):
            k = int(np.searchsorted(way1, s))
            Q.append(L.Piece([T1[k]], [X1[k]], 0, float(way1[k])))
            Q[-1].key = k
    for q in Q:
        a = slam.look(q, M, lambda p: L.flat(m["T"][p.key]), lambda p: None)
        q.rot, q.hrot = {}, None
        if a is None:
            out.append([t1[q.key], q.key, -1, 0, 0, 1, 0, 0, 0] + [0] * 16)
        else:
            out.append([t1[q.key], q.key, a["t"], a["s"], a["share"], a["against"], a["lead"], a["ok"], t[a["t"]]] + (m["T"][a["t"]] @ a["D"]).ravel().tolist())
    np.savez_compressed(sys.argv[4], tries=np.array(out), map_t=m["t"], map_T=m["T"], odo=T1, odo_t=t1)


if __name__ == "__main__":
    main()
