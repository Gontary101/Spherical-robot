"""Finding the own place in a known map, put down anywhere.   reloc.py <map.npz from slam.py> <its keyframes.npz> <keyframes.npz of another drive> <out.npz> [name=value ...]
Every piece of the other drive is one try, without any idea where it is: look over the whole map, all headings. The answer is a place, or "not sure".
Options: way = metres driven for one try (10; 0: a single scan, standing), step = m between tries.
until = m: as it is used. Put down every `step` metres of the other drive, it drives on and looks as after a cut (slam.Slam: pieces of 3, 6, 8, 10 m and then every 5 m, three loops that tell the same story) until it is sure
or has driven so far. Written for each start: time, metres and seconds until sure (-1: never), the old keyframe and the pose in the map at that moment."""
import copy
import sys

import numpy as np

import loops as L
import slam


def load(name):
    z = np.load(name)
    n = np.r_[0, np.cumsum(z["kf_n"])]
    T, x = z["T"][z["kf"]], z["kf_x"]
    return T, [x[a:b] for a, b in zip(n, n[1:])], z["t"][z["kf"]], np.r_[0, np.cumsum(np.linalg.norm(np.diff(T[:, :3, 3], axis=0), axis=1))]


def until(m, T, X, way, T1, X1, t1, way1, step, far):
    """Rows: second and metre of the start, metres and seconds driven until sure or -1, number of the keyframe there, place in the map (4 x 4)."""
    S, out = slam.Slam(), []
    S.G.odo, S.G.T, S.X, S.way, S.P = list(m["T"]), list(m["T"]), list(X), list(way), L.pieces(m["T"], X, way)
    for s in np.arange(way1[0], way1[-1] - 10, step):
        A = copy.copy(S)
        A.G = copy.copy(S.G)
        A.G.odo, A.G.T, A.G.loops, A.G.gaps, A.X, A.way, A.P, A.wait, A.log, A.events, A.taken = S.G.odo[:], S.G.T[:], [], [], S.X[:], S.way[:], S.P[:], [], [], [], []
        A.gap()
        a = int(np.searchsorted(way1, s))
        for k in range(a, len(T1)):
            A.add(T1[k], X1[k])
            if A.G.joined(0, len(A.X) - 1) or way1[k] - way1[a] > far:
                break
        sure = A.G.joined(0, len(A.X) - 1)
        out.append([t1[a], way1[a], way1[k] - way1[a] if sure else -1, t1[k] - t1[a] if sure else -1, k] + A.G.T[-1].ravel().tolist())
        print(f"put down at {way1[a]:.0f} m: " + (f"sure after {way1[k] - way1[a]:.1f} m, {t1[k] - t1[a]:.0f} s" if sure else f"not sure within {way1[k] - way1[a]:.0f} m"), flush=True)
    return np.array(out)


def main():
    o = {k: float(v) for k, v in (a.split("=") for a in sys.argv[5:])}
    m = np.load(sys.argv[1])
    T, X, t, way = load(sys.argv[2])
    M = L.pieces(m["T"], X, way)
    T1, X1, t1, way1 = load(sys.argv[3])
    if o.get("until"):
        np.savez_compressed(sys.argv[4], until=until(m, T, X, way, T1, X1, t1, way1, o.get("step", 20.0), o["until"]), map_t=m["t"], map_T=m["T"], odo_t=t1)
        return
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
