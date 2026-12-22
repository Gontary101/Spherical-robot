"""
Second table: what size, ground contact and seeing a thing again change, compared with the picture alone.

    python3 confirm.py way <plan> <truth> <dir> <dets> <way.json>        the long drives of plan.py ways: every thing, from where it was seen and entered, and every false entry
    python3 confirm.py <plan.json> <truth.json> <dir> <dets,dets> <plan of the drives> <truth of the drives> <dir of the drives> <dets of the drives> <confirm.json> [net]

Thresholds "with size" come from the tuning pictures only (like in measure.py, after the check of the size); people may cost twice as many false alarms,
because a person missed is worse than a false one. Then: test pictures, single; and the drives, single and with memory.py.
"""
import collections
import json
import math
import sys

import numpy as np

import measure as M
from memory import Memory

FLOOR, ALLOW, DT = .15, collections.defaultdict(lambda: M.ALARM, person=2 * M.ALARM), .3


def load(files):
    D = {}
    for f in files.split(","):
        D.update(json.load(open(f)))
    return D


def sort(p, dets, d, low):
    """Detections above `low`, each with its place: [(det, place or None, refuted)]."""
    v, out = M.look(p, d), []
    for q in dets:
        if q[0] in M.MAIN and q[1] >= low:
            f = v.find(q[0], q[2])
            out.append((q, f, f is None or f["fit"] is False))    # without any place it is only a direction
    return out


def split(things):
    return [t for t in things if M.counted(t)], [t for t in things if not M.counted(t)]


def count(rows, th, use):
    """rows: (things, ignored, sorted detections). -> class -> [hits, things, false alarms, hits lost to the check of the size]"""
    R = {c: [0, 0, 0, 0] for c in M.MAIN}
    for things, ig, S in rows:
        hit, wrong = M.judge([q for q, f, no in S if q[1] >= th[q[0]] and not (use and no)], things, ig)
        for t, (s, _) in zip(things, hit):
            R[t["cls"]][0] += s > 0
            R[t["cls"]][1] += 1
        for w in wrong:
            R[w[0]][2] += 1
        if use:
            for t, (s, _), (s0, _) in zip(things, hit, M.judge([q for q, *_ in S if q[1] >= th[q[0]]], things, ig)[0]):
                R[t["cls"]][3] += s0 > 0 and s == 0
    return R


def show(name, n, R):
    print(f"{name:34s} {n:3d} pictures | " + " | ".join(f"{c} {a}/{b} missed {b - a}, false {f}" + (f", lost to size {x}" if x else "") for c, (a, b, f, x) in R.items() if b or f) + f" | false alarms per picture {sum(r[2] for r in R.values()) / max(1, n):.2f}, of these people {R['person'][2] / max(1, n):.3f}", flush=True)
    return dict(pictures=n, classes={c: dict(hits=a, n=b, false=f, lost_to_size=x) for c, (a, b, f, x) in R.items()})


def drive(V, T, D, d, light, net, th, use):
    """One drive through the memory. -> (true things: obj -> [class, views in which it counts, was entered, first view entered], false entries, double entries, people never even a candidate)"""
    m, Q, bad = Memory(), {}, []
    label = {}
    for k, p in enumerate(V):
        things, ig = split(T[p["id"]])
        S = [(q, f) for q, f, no in sort(p, D[f"{p['id']}|{light}|{net}"], d, FLOOR) if q[1] >= th[q[0]] and not (use and no)]
        hit, wrong = M.judge([q for q, _ in S], things, ig)
        for t in things:
            Q.setdefault(t["obj"], dict(cls=t["cls"], views=0, entered=None, seen=None, dist=t["dist"]))["views"] += 1
        found = []
        for i, (q, f) in enumerate(S):
            if f is None:
                continue
            g = dict(cls=q[0], conf=q[1], at=f["at"], sd=f["sd"], fit=f["fit"], key=(k, i))
            j = next((j for j, (_, a) in enumerate(hit) if a == i), None)
            label[k, i] = things[j]["obj"] if j is not None else "FALSE" if any(w[0] == q[0] and w[2] == q[2] for w in wrong) else "part"
            if j is not None and Q[things[j]["obj"]]["seen"] is None:
                Q[things[j]["obj"]]["seen"] = k
            found.append(g)
        v = M.look(p, d)

        def in_view(x, y):
            u, w, z = M.C.project(np.array([x, y, p["ground"] + .1]), v.R, v.lens, p["mount"])
            return z > .3 and 20 < u < 700 and w < 700 and z < 11
        m.look(k * DT, (p["x"] + v.odo[0], p["y"] + v.odo[1]), found, in_view)
        for q in m.entered():
            a = collections.Counter(label[f["key"]] for f in q["members"]).most_common()
            for o, _ in a:
                if o in Q and Q[o]["entered"] is None:
                    Q[o]["entered"] = k
    false, double, ent = [], 0, collections.Counter()
    for q in m.entered():
        a = collections.Counter(label[f["key"]] for f in q["members"])
        if a["FALSE"] > len(q["members"]) / 2:
            false.append(q["cls"])
        else:
            o = next((o for o, _ in a.most_common() if o in Q), None)
            ent[o] += 1
    parts = ent.pop(None, 0)                                 # entries made only of pieces of things or of things too small to count
    return Q, false, (sum(n - 1 for n in ent.values()), parts)


def way(plan, truth, d, dets, out, net="dfine_s"):
    """The untouched check: thresholds of sensor.py, size and map, memory; nothing here may be changed after the first look at these pictures."""
    from sensor import thresholds
    V, T, D, R = collections.defaultdict(list), json.load(open(truth)), load(dets), []
    for p in json.load(open(plan)):
        if p["id"] in T:
            V[p["drive"]].append(p)
    for v in V.values():
        for l in ("sun",) if v[0]["sun"] else ("shade", "dusk", "night"):
            name = dict(sun="day", shade="day").get(l, l)
            th = thresholds(name)
            L = [(*split(T[p["id"]]), sort(p, D[f"{p['id']}|{l}|{net}"], d, FLOOR)) for p in v]
            one = count(L, th, True)
            Q, false, (double, parts) = drive(v, T, D, d, l, net, th, True)
            far = lambda o, k: next((t["dist"] for t in T[v[k]["id"]] if t["obj"] == o), None)                     # noqa: E731
            things = [dict(obj=o, cls=q["cls"], views=q["views"], seen_at=None if q["seen"] is None else far(o, q["seen"]), entered_at=None if q["entered"] is None else far(o, q["entered"]),
                           nearest=min(t["dist"] for p in v for t in T[p["id"]] if t["obj"] == o)) for o, q in Q.items()]
            r = dict(drive=v[0]["zone"], light=l, pictures=len(v), single={c: x for c, x in one.items() if x[1] or x[2]}, things=things, false_entries=false, double=double, pieces=parts)
            R.append(r)
            print(f"\n{r['drive']} | {l} | {len(v)} pictures | single: " + ", ".join(f"{c} {a} of {b}, false {f}" for c, (a, b, f, _) in r["single"].items()) + f" | FALSE ENTRIES {false} | entered twice {double}, pieces {parts}")
            for q in sorted(things, key=lambda q: (q["cls"], q["nearest"])):
                if q["views"] >= 3:
                    print(f"   {q['cls']:9s} {q['obj']:18s} in {q['views']:2d} pictures, nearest {q['nearest']:.1f} m, first seen at {q['seen_at']} m, entered at {q['entered_at']} m")
    json.dump(R, open(out, "w"), indent=1)


def main(plan, truth, d, dets, plan_dr, truth_dr, d_dr, dets_dr, out, net="dfine_s"):
    P, T, D = json.load(open(plan)), json.load(open(truth)), load(dets)
    alone = json.load(open(M.os.path.join(M.HERE, "results.json")))[net]["thresholds"]
    rows = {}
    for p in P:
        if p["split"] in ("tune", "test") and p["id"] in T:
            for l in ("sun",) if p["sun"] else ("shade", "dusk", "night"):
                rows.setdefault((p["split"], l), []).append((*split(T[p["id"]]), sort(p, D[f"{p['id']}|{l}|{net}"], d, FLOOR)))
    tune = [r for l in ("sun", "shade", "dusk") for r in rows["tune", l]]
    th = {}
    for c in M.MAIN:
        s = sorted((w[1] for things, ig, S in tune for w in M.judge([q for q, f, no in S if not no], things, ig)[1] if w[0] == c), reverse=True)
        k = int(ALLOW[c] * len(tune))
        th[c] = round(max(FLOOR, s[k] + .005 if len(s) > k else 0), 3)
    if net == M.PLACE:
        from sensor import LOWER
        print("thresholds with size the tuning pictures would give now", th, "- kept are those set before the last change of the check")
        th = LOWER
    print("thresholds: picture alone", alone, "\n            with size    ", th)
    R = dict(net=net, thresholds=dict(alone=alone, size=th))
    for name, keys in (("tuning, day and dusk", [("tune", l) for l in ("sun", "shade", "dusk")]), ("test, day", [("test", "sun"), ("test", "shade")]), ("test, dusk", [("test", "dusk")]), ("test, night", [("test", "night")])):
        L = [r for k in keys for r in rows[k]]
        for v, t, use in (("picture alone", alone, False), ("same threshold, size checked", alone, True), ("own threshold, size checked", th, True)):
            R[f"{name}: {v}"] = show(f"{name}: {v}"[:60], len(L), count(L, t, use))
    if plan_dr != "-":
        V, T, D = collections.defaultdict(list), json.load(open(truth_dr)), load(dets_dr)
        for p in json.load(open(plan_dr)):
            if p["id"] in T:
                V[p["drive"]].append(p)
        for name, lights in (("drives, day", ("sun", "shade")), ("drives, dusk", ("dusk",)), ("drives, night", ("night",))):
            W = [(v, l) for v in V.values() for l in lights if l == "sun" and v[0]["sun"] or l != "sun" and not v[0]["sun"]]
            L = [(*split(T[p["id"]]), sort(p, D[f"{p['id']}|{l}|{net}"], d_dr, FLOOR)) for v, l in W for p in v]
            for n, t, use in (("picture alone", alone, False), ("same threshold, size checked", alone, True), ("own threshold, size checked", th, True)):
                R[f"{name}: single, {n}"] = show(f"{name}: single, {n}"[:60], len(L), count(L, t, use))
            for n, t, use in (("picture alone + memory", alone, False), ("same threshold, size + memory", alone, True), ("own threshold, size + memory", th, True)):
                H, F, dbl, parts, late, never = {c: [0, 0] for c in M.MAIN}, collections.Counter(), 0, 0, collections.defaultdict(list), 0
                for v, l in W:
                    Q, false, two = drive(v, T, D, d_dr, l, net, t, use)
                    dbl, parts = dbl + two[0], parts + two[1]
                    F.update(false)
                    for o, q in Q.items():
                        if q["views"] >= 3:
                            H[q["cls"]][1] += 1
                            H[q["cls"]][0] += q["entered"] is not None
                            if q["entered"] is not None:
                                late[q["cls"]].append(q["entered"] + 1)
                            if q["cls"] == "person" and q["seen"] is None:
                                never += 1
                R[f"{name}: {n}"] = dict(drives=len(W), things={c: h for c, h in H.items() if h[1]}, false_entries=dict(F), double=dbl, pieces=parts, people_never_seen=never, entered_at_view=dict(late))
                print(f"{name}: {n}: {len(W)} drives of 5 views | " + " | ".join(f"{c} entered {a} of {b}, missed {b - a}, false entries {F[c]}" for c, (a, b) in H.items() if b or F[c]) + f" | entered twice {dbl}, pieces or tiny things entered {parts}, people never seen {never}, people entered at view {sorted(late['person'])}, others {sorted(x for c, l in late.items() if c != 'person' for x in l)}", flush=True)
    json.dump(R, open(out, "w"), indent=1)


if __name__ == "__main__":
    way(*sys.argv[2:]) if sys.argv[1] == "way" else main(*sys.argv[1:])
