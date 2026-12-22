"""
Does anything jump? The step of every object between two moments of the film against the speed the physics had at that time. A thing that is set
somewhere else, appears, vanishes or runs faster than it moves is found here without eyes: verify.py looks at places, not at the way between them.

    python3 steps.py [push,kerb,..|all] [--json f]     recordings only, seconds: every step of 1/60 s of every body
    $BPY steps.py -- [push|all] [--json f]             the picture: every object of the scene at the beginning, middle and end of every exposure
    python3 steps.py test                              known answers: a ball set 10 mm further, a person who skips 0.1 s, .. must be found

Recorded bodies: the step must be the recorded speed times the time, to within half of what the speed changed meanwhile and FIT. A body whose speed changes
without a contact (the kick of a ball) shows as a change of speed, never as a step. What has no recorded speed (leaves, twigs, cloth, limbs of people,
camera) must not make a single step that is out of line with the steps before and after it (ALONE times the larger of them, and SMALL).
verify.py runs the second kind over the whole shot; its limits count like every other one there.
"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import filmspec as FS  # noqa: E402

FIT = .003                                                        # m in a step of 1/60 s or less: 0.18 m/s; a pixel or so of the nearest shot
SPIN = .06                                                        # rad, the same for turning
ALONE, SMALL = 3.0, .008                                          # times, m: gravity alone changes a half-frame step by 4 mm
AT = -.25, 0.0, .25                                               # frames: exposure opens, middle, closes (shutter .5)


def turn(a, b):
    """Angle between attitudes (rad)."""
    return 2 * np.arccos(np.clip(np.abs((a * b).sum(-1)) / np.linalg.norm(a, axis=-1) / np.linalg.norm(b, axis=-1), 0, 1))


def way(V, hz, t):
    """What the recorded speeds add up to until the times t: m, and rad as a sum of amounts; and how much the speed changed until then."""
    C = np.vstack([np.zeros(3), np.cumsum((V[1:, :3] + V[:-1, :3]) / 2 / hz, 0)]); w = np.linalg.norm(V[:, 3:], axis=1); A = np.r_[0, np.cumsum(np.maximum(w[1:], w[:-1]) / hz)]
    D = np.r_[0, np.cumsum(np.linalg.norm(np.diff(V[:, :3], axis=0), axis=1))]; x = np.arange(len(V)) / hz; f = lambda y: np.interp(t, x, y)
    return np.stack([f(C[:, k]) for k in range(3)], -1), f(A), f(D)


def follows(X, Q, V, hz, t, turns=True):
    """Largest misfit of the places X (and attitudes Q) at the times t with the recorded speeds: (m, index), (rad, index)."""
    if len(X) < 2: return (0.0, 0), (0.0, 0)
    W, A, D = way(V, hz, t); dt = np.maximum(np.diff(t), 1 / hz); miss = np.linalg.norm(np.diff(X, axis=0) - np.diff(W, axis=0), axis=1) - np.diff(D) * dt / 2; i = int(miss.argmax())
    spin = turn(Q[1:], Q[:-1]) - np.minimum(np.diff(A), np.pi) if turns else np.zeros(1); j = int(spin.argmax()); return (max(0.0, float(miss[i])), i), (max(0.0, float(spin[j])), j)


def alone(X, t):
    """X: moments x points x 3. The step most out of line with its neighbours: (m beyond what they allow, moment, point)."""
    if len(X) < 4: return 0.0, 0, 0
    d = np.diff(t); v = np.linalg.norm(np.diff(X, axis=0), axis=2) / d[:, None]; n = np.vstack([v[1:2], np.maximum(v[2:], v[:-2]), v[-2:-1]]); e = (v - ALONE * n) * d[:, None]; i = np.unravel_index(int(e.argmax()), e.shape)
    return max(0.0, float(e[i])), int(i[0]), int(i[1])


def recording(r):
    """[(what, amount, limit, time)] of the worst steps of every body and person of a recording."""
    hz, out, Z = r["hz"], [], r.get("vel", {})
    for b, P in [*r["B"].items(), *r["D"].items()]:
        if len(P) < 2: continue
        t = np.arange(len(P)) / hz
        if Z.get(b):
            V = np.reshape(np.array(Z[b], float), (-1, 6)); (d, i), (a, j) = follows(P[:, :3], P[:, 3:], V, hz, t, not b.startswith("tip")); out += [(f"step {b}", d, FIT, i / hz), (f"turn {b} (rad)", a, SPIN, j / hz)]
        else: d, i, _ = alone(P[:, None, :3], t); out.append((f"step {b} (no speeds recorded)", d, SMALL, i / hz))
    for p in range(max((len(x) for x in r["people"]), default=0)):
        k = [i for i, x in enumerate(r["people"]) if len(x) > p]; T = np.array([r["people"][i][p] for i in k], float)
        if k != list(range(k[0], k[-1] + 1)): out.append((f"person{p} vanishes for a while", 1.0, 0.0, k[0] / hz))
        if len(T) < 2: continue
        d = np.linalg.norm(np.diff(T[:, :2], axis=0), axis=1) - np.maximum(T[1:, 4], T[:-1, 4]) / hz; i = int(d.argmax()); h = np.abs((np.diff(T[:, 3]) + np.pi) % (2 * np.pi) - np.pi); j = int(h.argmax())
        out += [(f"step person{p}", max(0.0, float(d[i])), FIT, (k[0] + i) / hz), (f"turn person{p} (rad)", float(h[j]), .25, (k[0] + j) / hz)]
    m = np.abs(np.diff(r["mast"])) if len(r["mast"]) > 1 else np.zeros(1); out.append(("step mast", max(0.0, float(m.max()) - .6 / hz), FIT, int(m.argmax()) / hz))      # the drive raises it by 0.45 m/s at most
    return out


def film(F, s, S, act):
    """[(what, amount, limit, place, frame)] for the picture itself: what Blender has at the three moments of every exposure."""
    import bpy
    r, hz, n, o = act.r, act.r["hz"], s["n"], []; Z = r.get("vel", {}) if s["scene"] != "studio" else {}; name = {b: next((x for x in act.loose if x.name == r.get("dyn_obj", {}).get(b, b)), None) for b in r["D"]}
    rigid = {**{b: act.bodies[b] for b in r["B"]}, **{b: x for b, x in name.items() if x is not None}, "mast": act.bodies["mast"]}; B = act.breeze; fly = list(B.flying) if B else []; plants = B.moving if B else []; cloth = B.cloth if B else []
    off = [x for x in plants if not x.hide_viewport]; T, seen, X, bones, leaf, twig, veil, eye = [], None, {b: [] for b in rigid}, [[] for _ in act.people], {x.name: [] for x in fly}, {x.name: [] for x in plants}, {x.name: [] for x in cloth}, []
    for x in off: x.hide_viewport = True                         # their places come from the wind's own numbers below, not from a scene built again three times a frame
    for k in range(n):
        for a in AT:
            f = k + a; i = int(np.floor(f)); S.frame_set(i, subframe=f - i)
            if a == AT[0] and B: B(k); S.frame_set(i, subframe=f - i)      # the wind's state of this frame holds for its whole exposure
            dg = bpy.context.evaluated_depsgraph_get(); T.append(f / F["fps"])
            for b, x in rigid.items(): M = x.evaluated_get(dg).matrix_world; X[b].append([*M.translation, *M.to_quaternion()])
            for j, p in enumerate(act.people): e = p["arm"].evaluated_get(dg); M = np.array(e.matrix_world); H = np.array([y for b in e.pose.bones for y in (b.head, b.tail)]); bones[j].append(H @ M[:3, :3].T + M[:3, 3])
            for x in fly:
                if not x.hide_render: leaf[x.name].append([*x.evaluated_get(dg).matrix_world.translation])
            c = FS.camera(F, s, f); eye.append([c["pos"], np.asarray(c["pos"]) - 3 * np.asarray(c["R"])[:, 2]])
        for x in cloth: v = np.empty(3 * len(x.data.vertices), np.float32); x.data.vertices.foreach_get("co", v); veil[x.name].append(v.reshape(-1, 3)[::5])
        now = {x.name for x in S.objects if x.type == "MESH" and x.hide_render and x not in off}
        if seen is not None and now != seen: o.append((f"appears or vanishes: {', '.join(sorted(now ^ seen)[:4])}", 1.0, 0.0, None, k))
        seen = now
    for x in off: x.hide_viewport = False
    T = np.array(T); fr = lambda i: i // 3; at = lambda P: tuple(np.round(np.asarray(P, float)[:3], 2).tolist()); t = np.clip(s["from"] + T * s["speed"], 0, None)
    for b, P in X.items():
        P = np.array(P)
        if np.ptp(P[:, :3], 0).max() < 5e-4 and turn(P, P[:1]).max() < 1e-3 if False else np.ptp(P, 0).max() < 5e-4: continue
        if Z.get(b): V = np.reshape(np.array(Z[b], float), (-1, 6)); (d, i), (a, j) = follows(P[:, :3], P[:, 3:], V, hz, t, not b.startswith("tip")); o += [(f"step {b}", d, FIT, at(P[i]), fr(i)), (f"turn {b} (rad)", a, SPIN, at(P[j]), fr(j))]
        else: d, i, _ = alone(P[:, None, :3], T); o.append((f"step {b} alone", d, SMALL, at(P[i]), fr(i)))
    for j, H in enumerate(bones): H = np.array(H); d, i, p = alone(H, T); o.append((f"step person{j} limb alone", d, SMALL, at(H[i, p]), fr(i)))
    for what, L, u in (("leaf", leaf, 3), ("cloth", veil, 1)):
        for m, P in L.items():
            if len(P) > 3: P = np.array(P).reshape(len(P), -1, 3); d, i, p = alone(P, T[:: 3 // u][: len(P)]); o.append((f"step {what} {m} alone", d, SMALL, at(P[i, p]), i // u))
    if B:
        for x in plants:                                         # every 20th shoot, twice a frame, as pose_tree stores them
            R = B.w._rig(x); Y = np.array([B.w.shoots_at(R, B.t0 + (k - .5) / F["fps"], B.w.KP, B.w.KA)[0][::20] for k in np.arange(0, n + .5, .5)]); sc = float(np.max(x.matrix_world.to_scale())); d, i, p = alone(Y * sc, np.arange(len(Y)) / 2 / F["fps"]); o.append((f"step twig {x.name} alone", d, SMALL, at(x.matrix_world.translation), i // 2)); R.pop("_last", None)
    E = np.array(eye); d, i, p = alone(E, T); o.append(("step camera alone", d, SMALL, at(E[i, 0]), fr(i))); print(f"  {s['id']}: steps of {len(X)} rigid bodies, {len(bones)} people, {sum(len(P) > 3 for P in leaf.values())} leaves, {len(plants)} plants, {len(cloth)} cloths and the camera over {n} exposures", flush=True)
    return o


def test():
    """Known answers on a recording made up here: a ball that flies, a person who walks."""
    hz = 60; t = np.arange(181) / hz; g = np.array([0, 0, -9.81]); v0 = np.array([5.0, 1, 6]); v = v0 + g * t[:, None]; P = v0 * t[:, None] + g * t[:, None] ** 2 / 2; w = 9.0; Q = np.c_[np.cos(w * t / 2), 0 * t, np.sin(w * t / 2), 0 * t]; V = np.c_[v, 0 * t, 0 * t + w, 0 * t]
    man = [[[1.3 * x, 0, 0, 0, 1.3]] for x in t]; mk = lambda P=P, Q=Q, V=V, man=man, vel=True: dict(hz=hz, B={}, D=dict(ball=np.c_[P, Q]), vel=dict(ball=V.ravel().tolist()) if vel else {}, people=man, mast=[0.0] * len(t))
    fails = lambda r: sorted({x[0].split(" (")[0] for x in recording(r) if x[1] > x[2]}); J = P.copy(); J[90:] += [.01, 0, 0]; K = P.copy(); K[90:] += [6.7, 0, 0]; H = P.copy(); H[80:] = H[80]; W = V.copy(); W[:60] = 0; R_ = P.copy(); R_[:60] = R_[60]; Q2 = Q.copy(); Q2[90:] = np.c_[np.cos((w * t[90:] + .5) / 2), 0 * t[90:], np.sin((w * t[90:] + .5) / 2), 0 * t[90:]]
    cases = [("nothing wrong", mk(), []), ("nothing wrong, no speeds", mk(vel=False), []), ("10 mm further", mk(P=J), ["step ball"]), ("6.7 m further", mk(P=K), ["step ball"]), ("6.7 m further, no speeds", mk(P=K, vel=False), ["step ball"]), ("stands still although it has speed", mk(P=H), ["step ball"]),
             ("kicked where it lies", mk(P=R_, V=W, Q=Q), ["turn ball"]), ("turned by 0.5 rad", mk(Q=Q2), ["turn ball"]), ("person skips 0.1 s", mk(man=man[:90] + man[96:] + man[-6:]), ["step person0"]), ("person gone for 0.1 s", mk(man=man[:90] + [[]] * 6 + man[96:]), ["person0 vanishes for a while", "step person0"])]
    bad = 0
    for n, r, want in cases: got = fails(r); ok = got == want; bad += not ok; print(f"{'ok  ' if ok else 'FAIL'} {n}: {got}" + ("" if ok else f", expected {want}"))
    return bad


def main():
    a = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]; ids = a[0] if a and not a[0].startswith("--") else "all"
    if ids == "test": sys.exit(1 if test() else 0)
    F = FS.film(); bad = 0; log = {}; seen = set()
    for s in F["shots"]:
        if ids != "all" and s["id"] not in ids.split(","): continue
        if "--" in sys.argv:
            os.environ["FILM_AIR"] = "0"; import blender_film as BF
            BF.DIET = False; S, act = BF.load_shot(F, s, dict(BF.Q["draft"]), 1); L = film(F, s, S, act)
        elif s["rec"] in seen: continue
        else: seen.add(s["rec"]); L = [(w, d, lim, None, f"{t:.2f} s") for w, d, lim, t in recording(FS.rec(s["rec"]))]
        L.sort(key=lambda x: -x[1] / max(x[2], 1e-9)); n = sum(x[1] > x[2] for x in L); bad += n; log[s["id"]] = L; print(f"{s['id']} ({s['rec']}): {len(L)} checks, {n} steps that do not fit")
        for w, d, lim, at, k in L[: max(6, n)][:30]: print(f"   {'FAIL' if d > lim else 'ok  '} {w:44s} {d:.4f}  (limit {lim})  at {k} {at or ''}")
    if "--json" in sys.argv: json.dump(log, open(sys.argv[sys.argv.index("--json") + 1], "w"), indent=1, default=float)
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
