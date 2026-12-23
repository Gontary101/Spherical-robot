"""How much air is there between the moving parts, by the CAD's own shapes (out/robot.glb)?   python3 clearance.py [processes]     needs python-fcl, about 5 min
Writes sim/arm_air.npz: air (m) between arm F with its tip and arm R with its tip for every pair of arm angles, the least over the angles of the tips' wheels, and
sim/arm_shapes.json, the convex pieces sim/model.py gives contact to; prints how well these agree, and for every other pair of groups that move against each other the least air
and where it is. Angles as in the simulation: 0 folded in, 2.7 rad standing, 4.27 rad the stop."""
import json, math, os, struct, sys
import multiprocessing as mp
import numpy as np, fcl

MK = os.environ.get("MK", os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))); sys.path.insert(0, MK)
import spec as S
KIND = {5120: "i1", 5121: "u1", 5122: "<i2", 5123: "<u2", 5125: "<u4", 5126: "<f4"}
UP = S.MAST_TRAVEL * 1e-3; PX = S.PIVOT_X * 1e-3; ST = math.radians(S.STOW_DEG); L = S.ARM_L * 1e-3; HI = math.radians(S.STOW_DEG - S.MIN_DEG)


def meshes(path):
    """{part: triangles (n, 3, 3) in the robot's axes, arms folded in} of a .glb"""
    b = open(path, "rb").read(); n = struct.unpack("<I", b[12:16])[0]; J = json.loads(b[20:20 + n]); D = b[28 + n:]; out = {}
    def rd(i, w):
        a = J["accessors"][i]; v = J["bufferViews"][a["bufferView"]]; o = v.get("byteOffset", 0) + a.get("byteOffset", 0); t = np.dtype(KIND[a["componentType"]])
        return np.ndarray((a["count"], w), t, D, o, (v.get("byteStride") or w * t.itemsize, t.itemsize))
    def walk(i, M):
        q = J["nodes"][i]; m = np.eye(4)
        if "matrix" in q: m = np.array(q["matrix"]).reshape(4, 4).T
        else:
            x, y, z, w = q.get("rotation", [0, 0, 0, 1]); m[:3, 3] = q.get("translation", [0, 0, 0])
            m[:3, :3] = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]) * np.array(q.get("scale", [1, 1, 1]))
        M = M @ m
        for p in J["meshes"][q["mesh"]]["primitives"] if "mesh" in q else ():
            v = rd(p["attributes"]["POSITION"], 3).astype(float) @ M[:3, :3].T + M[:3, 3]; out.setdefault(q["name"], []).append(v[rd(p["indices"], 1)[:, 0].astype(int)].reshape(-1, 3, 3))
        for c in q.get("children", []): walk(c, M)
    for i in J["scenes"][J.get("scene", 0)]["nodes"]: walk(i, np.eye(4))
    return {k: np.concatenate(v) for k, v in out.items()}


def bvh(t):
    v, i = np.unique(t.reshape(-1, 3).round(6), axis=0, return_inverse=True); m = fcl.BVHModel(); m.beginModel(len(v), len(t)); m.addSubModel(v, i.reshape(-1, 3)); m.endModel(); return m


def turn(a, p):
    """pose of what turns by a about the axis parallel to y through p = (x, z)"""
    c, s = math.cos(a), math.sin(a); R = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]); p = np.array([p[0], 0, p[1]]); return R, p - R @ p


def air(a, b):
    r = fcl.DistanceResult(); d = fcl.distance(a, b, fcl.DistanceRequest(), r); return max(d, 0.0)


NODES = json.load(open(MK + "/out/robot.json"))["nodes"]; T = meshes(MK + "/out/robot.glb"); G = {}
for n, t in T.items(): G.setdefault(NODES[n]["body"], {})[n] = t
SIGN = dict(F=1, R=-1); HUB = {k: (SIGN[k] * PX, 0.0) for k in "FR"}; TIP = {k: (SIGN[k] * (PX + L * math.cos(ST)), L * math.sin(ST)) for k in "FR"}
OBJ = {}


def obj(key, tri):
    if key not in OBJ: OBJ[key] = fcl.CollisionObject(bvh(tri))
    return OBJ[key]


def place(k, q, roll=0.0):
    """arm k (F, R) at angle q, its tip's wheels turned by roll: [arm, tip]"""
    A = obj("arm" + k, np.concatenate(list(G["arm" + k].values()))), obj("tip" + k, np.concatenate(list(G["tip" + k].values())))
    R, t = turn(SIGN[k] * q, HUB[k]); r, u = turn(roll, TIP[k])
    A[0].setTransform(fcl.Transform(R, t)); A[1].setTransform(fcl.Transform(R @ r, R @ u + t)); return A


Q = np.concatenate([np.arange(0, 1.8, 0.04), np.arange(1.8, HI + 0.05, 0.12)])
def row(i):
    """air between the arms: front arm at Q[i], every angle of the rear one"""
    out = []
    for q in Q:
        d = 9.0
        for rf, rr in ((0.0, 0.0), (0.0, 0.13), (0.2, 0.26), (0.5, 0.39)):
            F, R = place("F", Q[i], rf), place("R", q, rr); d = min(d, *(air(a, b) for a in F for b in R))
            if d > 0.12: break                                 # (turning wheels do not matter that far away)
        out.append(d)
    return out


def box(t): return t.reshape(-1, 3).min(0), t.reshape(-1, 3).max(0)
LIFTS, ROLLS = [round(x, 3) for x in np.linspace(0, UP, 7)], (0.0, 0.05, 0.11, 0.18)
def other(a):
    """(moving group, angle or height): least air between each of its parts and each part of the others it can come near, nearer than 15 mm:
    arm k at angle q to the frame, to the wheels at four angles and to the mast at seven heights; both wheels at four angles and the mast at seven heights to the frame and to each other"""
    k, q = a; out = []; I = np.eye(3)
    if k in "FR": P = [(*turn(SIGN[k] * q, HUB[k]), g) for g in ("arm" + k, "tip" + k)]; near = [("base", I, np.zeros(3), "")]
    elif k == "wheel": P = [(*turn(q, (0, 0)), "wheelL"), (*turn(q, (0, 0)), "wheelR")]; near = [("base", I, np.zeros(3), "")]
    else: P = [(I, np.array([0, 0, q]), "mast")]; near = [("base", I, np.zeros(3), "")]
    if k != "wheel": near += [(w, *turn(r, (0, 0)), "wheel at %.2f rad" % r) for w in ("wheelL", "wheelR") for r in ROLLS]
    if k in "FR": near += [("mast", I, np.array([0, 0, h]), "mast %3.0f mm up" % (1e3 * h)) for h in LIFTS]
    for R, t, g in P:
        for n, tri in G[g].items():
            a_, b_ = box(tri @ R.T + t)
            for g2, R2, t2, how in near:
                for m, tri2 in G[g2].items():
                    lo, hi = BOX[m] if g2[:5] != "wheel" else box(tri2 @ R2.T); lo, hi = lo + t2, hi + t2
                    if (np.maximum(np.maximum(lo - b_, a_ - hi), 0) ** 2).sum() > 0.015 ** 2: continue
                    x, y = obj(n, tri), obj(m, tri2); x.setTransform(fcl.Transform(R, t)); y.setTransform(fcl.Transform(R2, t2)); d = air(x, y)
                    if d < 0.015: out.append((n, m, how, round(q, 3), round(1e3 * d, 1)))
    return out
BOX = {n: box(t) for n, t in T.items()}


def shapes():
    """The front arm in convex pieces, corners in the arm's own axes (m, from its pivot, folded in); the rear one is the same turned by 180 deg about z."""
    from scipy.spatial import ConvexHull
    o = np.array([PX, 0, 0]); tip = T["arm_tip_F"].reshape(-1, 3); out = {}
    for n, v in dict(boss=tip[tip[:, 1] < 0.0291], strip=tip[tip[:, 1] > 0.0289], tube=T["arm_tube_F"].reshape(-1, 3), hub=T["arm_hub_F"].reshape(-1, 3)).items():
        h = ConvexHull(v); out[n] = (h.points[h.vertices] - o).round(5).tolist()
    ax = lambda n: [round(float(f(T[n][..., 1])), 4) for f in (np.min, np.max)]                 # what turns with the tip or lies round its axle: from, to along y, radius
    out["round"] = {n: [*ax(n), round(float(np.hypot(T[n][..., 0] - TIP["F"][0], T[n][..., 2] - TIP["F"][1]).max()), 4)] for n in G["tipF"]}
    out["round_R"] = {n: [*ax(n), round(float(np.hypot(T[n][..., 0] - TIP["R"][0], T[n][..., 2] - TIP["R"][1]).max()), 4)] for n in G["tipR"]}
    return out


if __name__ == "__main__":
    J = int(sys.argv[1]) if len(sys.argv) > 1 else 2
    json.dump(shapes(), open(os.environ.get("OUT", MK + "/sim/arm_air.npz").replace("arm_air.npz", "arm_shapes.json"), "w"))
    if "shapes" in sys.argv: sys.exit()
    with mp.Pool(J) as P:
        A = np.load(os.environ["OUT"])["air"] if "other" in sys.argv else np.array(P.map(row, range(len(Q)), chunksize=1)); np.savez_compressed(os.environ.get("OUT", MK + "/sim/arm_air.npz"), q=Q, air=A.astype(np.float32))
        X = P.map(other, [("wheel", r) for r in ROLLS] + [("mast", h) for h in LIFTS] + [(k, float(q)) for q in np.arange(0, HI, 0.06) for k in "FR"], chunksize=1)
    tip = np.array([[math.hypot(2 * PX + L * (math.cos(ST - f) + math.cos(ST - r)), L * (math.sin(ST - f) - math.sin(ST - r))) for r in Q] for f in Q])
    print("arms: they touch while the tips' axles are up to %.0f mm apart; free from %.0f mm on; 10 mm of air from %.0f mm on" % (1e3 * tip[A <= 0].max(), 1e3 * min(tip[A > 0][tip[A > 0] > tip[A <= 0].max()].min(), 9), 1e3 * tip[A < 0.010].max()))
    i = np.argwhere(A < 0.010); print("less than 10 mm with the front arm at %.2f to %.2f rad and the rear one at %.2f to %.2f" % (Q[i[:, 0].min()], Q[i[:, 0].max()], Q[i[:, 1].min()], Q[i[:, 1].max()]))
    D, body = {}, {n: b for b, v in G.items() for n in v}
    for n, m, how, q, d in sum(X, []): D.setdefault((n, m), []).append((d, how, q))
    print("pairs of parts that move against each other and come nearer than 15 mm; those that touch in every place are the joint itself (bearings, seals, rails)")
    for (n, m), v in sorted(D.items(), key=lambda kv: (body[kv[0][0]], min(kv[1])[0])):
        d, how, q = min(v); hit = sum(e[0] < 0.05 for e in v)
        print("%-6s %-28s %-6s %-24s least air %5.1f mm at %.2f %s%s" % (body[n], n, body[m], m, d, q, how, "" if not hit else " | the joint itself" if hit > 0.9 * len(v) else " | TOUCHES at %d of %d places" % (hit, len(v))))
