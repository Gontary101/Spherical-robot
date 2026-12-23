"""Cuts a piece out of a recording of play.py --rec, nothing else changed: cutrec.py <in> <out> <from s> <to s> <start of the recording in the mission, s> <code version> [slim]
slim: without the points and the grid of the map (nine tenths of the file).
What was summed up over the whole recording (touch, scrapes, press) stays when any of it can lie in the piece, so it can only look worse than it is."""
import json, sys
src, out, a, b, t0, code = sys.argv[1], sys.argv[2], *map(float, sys.argv[3:6]), sys.argv[6]
d = json.load(open(src)); n = len(d["t"]); T0 = d["t"][0]; i, j = round(a * d["hz"]), min(round(b * d["hz"]), n)
for k, v in d.items():
    if isinstance(v, list) and len(v) == n and k not in ("say", "path", "points", "grid", "goal", "geoms"):
        d[k] = v[i:j]
for g in ("bodies", "way"):
    for k, v in d[g].items():
        q, r = divmod(len(v), n); assert not r, (g, k, len(v), n)
        d[g][k] = v[i * q:j * q]
d["t"] = [round(t - a, 3) for t in d["t"]]
for k in ("say", "path", "points", "grid", "goal"):                 # [frame, what]: what held at the beginning stays
    v = d[k]; at = max((m for m, q in enumerate(v) if q[0] <= i), default=0); d[k] = [[max(q[0] - i, 0), *q[1:]] for q in v[at:] if q[0] < j]
if "slim" in sys.argv[7:]:
    d["points"], d["grid"] = [], []
for g in ("touch", "scrapes"):
    d[g] = {k: [round(max(v[0] - a, 0.002), 3), round(min(v[1], b) - a, 3), *v[2:]] for k, v in d[g].items() if v[0] < b and v[1] > a}
d["press"] = {k: [round(v[0] - a, 3), *v[1:]] for k, v in d["press"].items()}
d["info"] |= dict(autonomy=code, cut=dict(mission_s=[round(t0 + a, 2), round(t0 + b, 2)], of=src.split("/")[-1]))
json.dump(d, open(out, "w"), separators=(",", ":")); print(out, len(d["t"]), "frames")
