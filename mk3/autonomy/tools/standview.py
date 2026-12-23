"""What was decided on when there was no way for 10 s (stack._shut_in).    standview.py <file.npz> [half width m]
One letter per 10 cm, x to the right, y up: @ robot, G goal, P person or thing that moves, T wall or thing, L drop or what may be one, r strip beside a drop, h a drop
until a second ago, E edge, S steep, m looked at and no height, ? not seen, j place where it did not get through, . free"""
import json, math, sys
import numpy as np

D = np.load(sys.argv[1], allow_pickle=False)
half, C, t = float(sys.argv[2]) if len(sys.argv) > 2 else 3.0, 0.05, float(D["t"])
J, (x, y, yaw), (ox, oy) = json.loads(str(D["text"])), D["pose"], D["corner"]
print("t %.1f  pose %.2f %.2f, %.0f deg, v %.2f w %.2f  goal %s  %s, since %.1f s; place in the map known: %s" % (t, x, y, math.degrees(yaw), D["v"], D["w"], D["goal"].round(2), J["why"], J["since"], J["sure"]))
at = lambda k: float(D[k][int((y - D["view_at"][1]) / C), int((x - D["view_at"][0]) / C)])  # noqa: E731
print("room of the axle: to walls %.2f m, to drops %.2f m; moving things %s; places given up %s; limits %s" % (at("D"), at("Dl"), D["movers"][:, 1:5].round(2).tolist() if len(D["movers"]) else [], D["jams"].round(2).tolist() + D["blocked"].round(2).tolist(), J["limits"]))
n, known = int(half / 0.1), D["known"]
for b in range(n, -n - 1, -1):
    row = ""
    for a in range(-n, n + 1):
        X, Y = x + 0.1 * a, y + 0.1 * b
        i, j = int((Y - oy) / C), int((X - ox) / C)
        w, c = (slice(max(i, 0), i + 2), slice(max(j, 0), j + 2)), "."
        for l, m in (("?", ~known[w]), ("m", (D["look"][w] > 0) & ~known[w]), ("S", D["steep"][w]), ("E", D["edge"][w] > 0), ("h", D["low_t"][w] > t - 1.0), ("r", D["rim"][w]), ("T", D["tall"][w] & ~D["rim"][w] & ~D["drop"][w]), ("L", D["low"][w])):
            c = l if m.any() else c
        c = "j" if any(math.hypot(q[0] - X, q[1] - Y) < q[2] for q in [*D["jams"], *D["blocked"]]) else c
        c = "P" if any(math.hypot(q[1] - X, q[2] - Y) < 0.2 for q in D["movers"]) else c
        c = "G" if math.hypot(D["goal"][0] - X, D["goal"][1] - Y) < 0.07 else c
        row += "@" if a == b == 0 else c
    print(row)
for q in J["log"][-12:]:
    print("  %s %s: %s" % (q.get("t"), q.get("state"), q.get("why")))
