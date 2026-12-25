"""
Film description (film.json) -> numbers: timeline, camera path, telemetry, label positions. Shared by the Cycles renderer
(blender_film.py), the grade/HUD stage (finish.py) and the three.js preview (stage.js reads out/baked.json). numpy only.

    python filmspec.py            bake out/baked.json for the preview and list the shots

A shot:
  id, rec (demo/rec/<rec>.json), from (s in the recording, or {"when": "x > 2.3", "lead": 1}: see when()), dur (s of film), speed (1 = real time), scene (campus | studio)
  camera: pos    [x, y, z] or keys                      locked or sliding camera (a locked one may pan, tilt and shake: the
                                                        background is then rendered once per shot, see render.py)
          orbit  {az, el, dist, off}                    or a camera that travels with the robot (degrees, metres)
          aim    "robot" | [x, y, z] | keys,  off [dx, dy, dz],  lag (s, smoothing of the aim),  frame [u, v] (where the aim sits in
                 the picture, -1 ... 1)
          lens (mm, 36 mm sensor), fstop, focus ("robot" | m), hand (1 = calm operator, 0 = tripod), roll (deg), shutter (0.5 = 180 deg, default 0.3: treads stay readable)
  overlays: [path, goal, points, grid]    explode: number or keys
  title, text, telemetry: [{v, unit, label, digits}], say: true, tags: [{node, at: [x, y], text, sub}], card: {title, text, rows}
Any number or vector can be keyed over the shot: {"k": [[0, a], [0.5, b], [1, c]]} with u = 0 ... 1, eased in between.
"""
import functools
import glob
import hashlib
import json
import math
import os
import re
import runpy
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REC = os.path.join(HERE, "..", "rec")
OUT = os.environ.get("FILM_OUT") or os.path.join(HERE, "out")
WORLD = os.environ.get("CAMPUS") or os.path.join(HERE, "..", "world", "out", "campus.blend")          # set CAMPUS / WORKSHOP / ROBOT to frozen copies for a long render
WORKSHOP = os.environ.get("WORKSHOP") or os.path.join(HERE, "..", "world", "out", "workshop.blend")   # world/workshop.py: a file of its own for home, inside, end
ROBOT = os.environ.get("ROBOT") or os.path.join(HERE, "..", "..", "out")
_recs = {}
sys.path.append(os.path.join(HERE, "..", "world"))


OLD_LAWS = {"1c2d14776680": "crown pads only: the side pads carry too, on flat ground and on edges (found 22 December 2026)"}      # tyre laws that were wrong: record.law()


MK3 = os.path.normpath(os.path.join(HERE, "..", ".."))
RELEASED = os.path.join(MK3, "autonomy", "tools")                # the released controllers with their models (c6/control, c6/sim, c6/spec.py): the film shows no other. Which one a shot takes: "controller" in film.json
FROZEN = os.path.join(MK3, "out", "freeze.json")                 # what cad/freeze.py proved: commit, result of every step, checksums of what it made


ACCEPTED = {("LC7", "one-way clutches", "one alone"), ("LC7", "61902 trunnion", "static load")}      # (load case, part, check) below their minimum by decision of the coordinator (handoff/freeze.md); no others


@functools.lru_cache(None)
def _released(home, stamp):
    """Tyre law, controller files and masses of a released copy; stamp: ages of its files, so that a long queue notices a change."""
    r = subprocess.run([sys.executable, "-c", f"""
import sys; sys.path[:0] = {[os.path.join(home, "sim"), home, os.path.join(HERE, "..")]!r}
import json, mujoco, model, record
print(json.dumps(dict(table=model.MASS, law=record.law(), control=record.controller({os.path.join(home, "control")!r}), masses=record.masses(mujoco.MjModel.from_xml_string(model.build_xml())))))"""], capture_output=True, text=True)
    if r.returncode: raise RuntimeError("cannot read the released controller: " + r.stderr[-600:])
    return json.loads(r.stdout.splitlines()[-1])


def frozen():
    """A final shot needs a full freeze of the local CAD and simulation, including exterior views formerly listed in release.json."""
    if not os.path.exists(FROZEN): return "the CAD is not frozen yet (mk3/out/freeze.json, handoff/freeze.md)"
    with open(FROZEN) as source:
        z = json.load(source)
    if not z.get("commit") or z.get("verdict") != f"FROZEN: commit {z['commit']}" or z.get("missing") != []:
        return "CAD freeze incomplete: " + (z.get("verdict") or "no final verdict")
    # Read the scheduler's definitions without running its CLI or importing the CAD build.
    freeze = runpy.run_path(os.path.join(MK3, "cad", "freeze.py"))
    expected = {"build", *(step[0] for step in freeze["STEPS"])}
    steps = z.get("steps")
    if not isinstance(steps, dict) or set(steps) != expected:
        return "CAD freeze incomplete: step list differs from cad/freeze.py"
    bad = [k for k, v in steps.items() if not isinstance(v, dict) or v.get("result") != "passed"]
    if bad: return f"the freeze run of {z['commit']} has not passed: " + ", ".join(bad)
    if z.get("inputs") != freeze["inputs"](os.path.dirname(MK3)):
        return "CAD or simulation inputs do not match the freeze"
    if not z.get("margins"): return f"the freeze run of {z['commit']} has no margins"
    low = sorted({f"{c}, {p}, {q} ({a:.2f})" for a, _, _, _, c, p, q in z["margins"] if a < 1 and (c, p, q.split(",")[0]) not in ACCEPTED})
    if low: return f"below the minimum in the freeze run of {z['commit']} and not accepted: " + "; ".join(low)
    g = os.path.join(ROBOT, "robot.glb")
    want = z.get("files", {}).get("mk3/out/robot.glb")
    have = freeze["checksum"](g)[:16] if os.path.exists(g) else None
    return None if want and want == have else f"robot.glb here is not the one of the frozen commit {z['commit']}"


def solids(G):
    """Checksum of the shapes a recording was made among; the same as autonomy/quarterworld.fingerprint (which needs scipy). scenes.json, "solids": those of the town in the picture: campus.geoms() for takes.py, geometry(fine) for play.py --full."""
    return hashlib.sha1((repr([(g["name"], g["type"], np.round(g["pos"], 4).tolist(), np.round(g["size"], 4).tolist()) for g in G]) + json.dumps(json.load(open(os.path.join(HERE, "..", "world", "quarter.json")))["heightfield"])).encode()).hexdigest()[:12]


TIP_GIVES = .0025                                                # m: the arms' tips are inline-skate wheels, 80 mm, some 15 mm of polyurethane round the hub: at the first touch of `unfold` (1 m/s) they give 1.9 mm for a few ms, between two pictures; in the picture they never stand deeper than verify.py allows


def posed(s): return s.get("explode") is not None or bool({"until", "bench", "layout"} & set(s.get("show") or ()))


def load_limits(r):
    """Require the actual simulated take's loads, even if a separate run passed or release.json names this shot."""
    earlier = r["info"].get("loads") or {}
    if earlier.get("beyond"): return f"the parts carry more than they may: {', '.join(earlier['beyond'])}"
    def valid(v):
        return type(v) in (float, int) and math.isfinite(v) and v >= 0
    press = r.get("press")
    if not isinstance(press, dict) or set(press) != {"wheelL", "wheelR"}:
        return "missing loads on the main wheels (record.py)"
    for k, x in press.items():
        # cutrec.py keeps the parent run's maximum. Its time can precede the cut.
        if (not isinstance(x, list) or len(x) != 3 or type(x[0]) not in (float, int)
                or not math.isfinite(x[0]) or not all(map(valid, x[1:]))):
            return f"invalid load on {k}"
        if x[1] > FLAT[1]: return f"{k} pressed harder than a wheel may be once ({FLAT[1]:,} N): {x[1]:,} N at {x[0]:.2f} s"
        if x[1] > x[2]: return f"{k}: filtered peak exceeds the raw peak"
    forces = r.get("forces")
    if not isinstance(forces, dict) or not all(isinstance(forces.get(k), dict) for k in ("peaks", "over")):
        return "record again with record.py for loads at 15 and 100 Hz"
    if type(forces.get("samples")) is not int or forces["samples"] < 1:
        return "missing integration samples for loads"
    # Each accepted step spans at most 2 ms. A cut retains the parent run's
    # loads and timestamps of crossings, so more samples are legitimate.
    end = .002 * forces["samples"]
    t = r.get("t")
    if not isinstance(t, list) or not t or not valid(t[-1]) or t[-1] > end + 1e-6:
        return "integration samples for loads do not cover the recording"
    # handoff/control.md, bench/lowlevel.BLOW. hard: arm motor above 60 N m, soft: at most 60 N m.
    limits = dict(front15=515, rear15=383, sideF15=80, sideR15=90, across15=300,
                  alongF100=600, alongR100=570, side100=500, edge100=820, hard100=420, soft100=570)
    for k, limit in limits.items():
        v = forces["peaks"].get(k)
        if not valid(v): return f"missing or invalid load: {k}"
        if v > limit: return f"{k}: {v} N exceeds {limit} N"
    for k in ("tip", "blow", "edge", "wheel"):
        n = forces["over"].get(k)
        if type(n) is not int or n < 0: return f"missing or invalid count above the repeated limit: {k}"
        if n > 1: return f"{k}: above the repeated limit {n} times"
    # FilmLoads records the first crossing of each excursion. The crossing
    # need not be the peak. Combined inner-wheel blows have no separate peak.
    events = forces.get("events")
    if not isinstance(events, list): return "missing load events"
    peaks = forces["peaks"]
    ratios = {"wheel": {k: x[1] / FLAT[0] for k, x in press.items()},
              "tip": {"armF": peaks["front15"] / 383, "armR": peaks["rear15"] / 383},
              "edge": {k: peaks["edge100"] / 600 for k in press},
              "blow": {"armF": math.inf, "armR": math.inf}}
    seen = set()
    for event in events:
        if not isinstance(event, dict): return "invalid load event"
        k, part = event.get("kind"), event.get("part")
        at, ratio = event.get("recording_s"), event.get("ratio")
        if (not isinstance(k, str) or k not in ratios or not isinstance(part, str) or part not in ratios[k]
                or not valid(at) or at > end + 1e-6 or not valid(ratio) or not 1 < ratio <= ratios[k][part]):
            return f"invalid load event: {k}"
        if k in seen: return f"{k}: repeated load events"
        seen.add(k)
    for k in ratios:
        if forces["over"][k] != int(k in seen): return f"{k}: load events disagree with count"
    for k in ("wheel", "tip", "edge"):
        if (max(ratios[k].values()) > 1) != (k in seen): return f"{k}: load events disagree with peak"
    if sum(x > 1 for x in ratios["wheel"].values()) > 1: return "wheel: both wheels exceeded the repeated limit"
    if "blow" not in seen and (peaks["side100"] > 250 or peaks["hard100"] > 350 or peaks["soft100"] > 480):
        return "blow: load events disagree with peak"
    return None


def fit(s):
    """Why a shot may not go into the final film as far as robot and recording go, or None: frozen robot; tyre law, controller and masses of the released controller."""
    with open(SCENES) as f: scenes = json.load(f)
    why = scenes["studio" if s["scene"] == "studio" else "campus"]; why = f"{why['name']}: {why['draft']}" if why.get("draft") else None if why["sha1"] else f"no checksum of the {why['name']} in scenes.json yet"
    why = why or frozen()
    if why: return why
    guided = s.get("controller") in ("getup", "rolling")
    if guided and (posed(s) or s.get("driver") or s["scene"] != "campus" or s["rec"] != s["controller"]):
        return "guided controller requires its own moving campus recording and no alternate driver"
    if posed(s): return None                                     # stands still or is moved by hand: the parts are what it shows, no controller and no motion
    r = rec(s["rec"])
    if not guided and ("rolling_driver.py" in (r.get("control") or {}) or "recovery_sensor.py" in (r.get("control") or {})):
        return "guided recording requires its own released controller and replay proof"
    W = scenes["campus"]
    if s["scene"] == "campus" and W.get("solids") and (k := solids(r["geoms"])) not in W["solids"]: return f"made in another town than the picture shows ({W['name']}): solids {k}, not {' or '.join(W['solids'])}"
    c = s["controller"]; home = os.path.join(RELEASED, c); f = sorted(p for d in ("control", "sim", ".") for p in glob.glob(os.path.join(home, d, "*.py")))
    if not f: return f"controller {c} is not released yet ({os.path.relpath(home, MK3)})"
    now = _released(home, tuple(map(_stamp, f)))
    for k, what in (("law", "tyre law"), ("masses", "robot's masses"), ("control", "controller")):
        if not r.get(k) and not (k == "control" and s.get("driver")): return f"made before recordings kept their {what}"
    if why := load_limits(r): return why
    if r["info"].get("assumed_recovery_clearance"):
        return "self-righting assumed open space without checking obstacles"
    active = _released(MK3, (_stamp(os.path.join(MK3, "sim", "model.py")), _stamp(os.path.join(MK3, "spec.py"))))
    if now["table"] != active["table"]:
        return f"{c} was tested with a different mass table from the current CAD simulation"
    if now["masses"] != active["masses"]:
        return f"{c} compiles to different body masses or inertias from the current CAD simulation"
    if r["info"].get("candidate_mass_file"):
        return "diagnostic recording with an external mass table"
    if not r.get("way"): return "made before recordings kept their speeds (steps.py)"
    if "scrapes" not in r: return "made before recordings kept whether the body touches anything"
    if r["scrapes"]: return "the body touches: " + ", ".join(f"{k}, {1e3 * v[2]:.1f} mm, {v[0]:.2f} to {v[1]:.2f} s" for k, v in r["scrapes"].items())
    if "touch" not in r: return "made before recordings kept everything the robot touches at every physics step"
    deep = [f"{k}, {1e3 * v[2]:.1f} mm, {v[0]:.2f} to {v[1]:.2f} s" for k, v in r["touch"].items() if v[2] > (TIP_GIVES if k.startswith("tip") else .001) and not k.startswith(("wheel", "cap"))]      # tyres and pads give way (touch.py), nothing else does
    if deep: return "deeper in something than the film allows: " + ", ".join(deep)
    if s["scene"] == "campus" and (w := __import__("unseen").touches(s, r)): return "touches an old wall, whose stones lie behind the shape in the picture: " + ", ".join(f"{k}, {a} to {b} s" for k, a, b in w)
    w = claims(s, r) or hasty(s, r)
    if w: return w
    if r["law"] != now["law"]: return OLD_LAWS.get(r["law"]) or f"made with tyre law {r['law']}, {c} has {now['law']}"
    masses = r["masses"]
    if not isinstance(masses, dict) or masses.keys() != now["masses"].keys():
        return f"recorded bodies with mass data differ from {c}"
    bad = [b for b, expected in now["masses"].items()
           if not isinstance(masses[b], list) or len(masses[b]) != len(expected)
           or not all(type(x) in (float, int) and math.isclose(x, y, rel_tol=0, abs_tol=5e-4) for x, y in zip(masses[b], expected))]
    if bad: return "made with other masses, inertia or centre of mass than {c}: ".format(c=c) + ", ".join(bad)
    if guided:
        try:
            proof = runpy.run_path(os.path.join(HERE, "tools", "guided.py"))
            proof["check_release"](c, home, REC, r, now)
        except (OSError, ValueError, KeyError, TypeError) as error:
            return f"{c} controller or replay proof invalid: {error}"
        if c == "rolling": return None                         # all five modules matched, this driver does not load lowlevel.py
    if s.get("driver"): return other_driver(s, r)
    bad = [n for n, h in r["control"].items() if now["control"].get(n) != h]
    return f"made with another controller than {c}: " + ", ".join(bad) if bad or "lowlevel.py" not in r["control"] else None


def other_driver(s, r):
    """Why the recording of a shot that something else drives than the driving controller (film.json: "driver": folder in mk3, the stairs) was not made with the files that lie there, or None. A first line
    "# not proven, .. state of .." is put before them when they are saved and does not count."""
    d = os.path.join(MK3, s["driver"]); M = r["info"].get("md5") or {}; bad = [] if len(M) > 2 else ["the recording names no files"]
    for n, h in M.items():
        f = os.path.join(d, n); b = open(f, "rb").read() if os.path.exists(f) else b""
        c = (b.split(b"\n", 1)[-1] if b.startswith(b"# not proven") else b).replace(b"os.path.dirname(os.path.dirname(HERE))", b"os.path.dirname(HERE)")      # and the line that finds mk3 from one folder deeper
        if h not in (hashlib.md5(b).hexdigest(), hashlib.md5(c).hexdigest()): bad.append(n)
    return f"driven by other files than those in mk3/{s['driver']}: " + ", ".join(bad) if bad or r["control"] else None


def quantities(s, r, reach=(0.0,)):
    """What a caption can be checked against, one value per frame of the shot. speed (m/s), pitch (deg), lean: axle against the horizontal (deg), height: climbed since the start of the shot (m), climbed: since the start of the recording (m),
    slope: of the robot's way over 0.4 m (deg), step: of the ground under the robot over 60 mm (m), stands: 1 when its arms are down and it drives or stands, sees: 1 when the recording has points at that moment."""
    import layout as L
    import quarter as Q
    def ground(x, y):                                            # layout.ground does not know the zebra crossing: gutter filled, kerb lowered
        d = L.X_OPP - x if x < 0 else x - L.X_KERB; low = abs(y - Q.ZEBRA["y"]) < Q.ZEBRA["w"] / 2      # the same on both sides of the street
        return 0.0 if low and L.GUT_X < x < L.X_KERB else Q.ZEBRA["drop"] + (L.KERB - Q.ZEBRA["drop"]) * d / 0.8 if low and 0 <= d < 0.8 else float(L.ground(x, y))
    t = s["from"] + np.arange(s["n"]) * s["dur"] / s["n"] * s["speed"]; n = len(r["t"]); i = np.clip(np.round(t * r["hz"]).astype(int), 0, n - 1); P = r["B"]["base"]; g = np.arange(n) / r["hz"]
    q = P[i, 3:]; lean = np.degrees(np.arcsin(np.clip(np.abs(2 * (q[:, 2] * q[:, 3] + q[:, 0] * q[:, 1])), 0, 1))); xy = P[:, :2]; way = np.r_[0, np.cumsum(np.hypot(*np.diff(xy, axis=0).T))]
    def slope(j):
        a, b = np.searchsorted(way, way[j] - .2), min(np.searchsorted(way, way[j] + .2), n - 1); d = way[b] - way[a]; return math.degrees(math.atan2(P[b, 2] - P[a, 2], d)) if d > .3 else 0.0
    def step(j):                                                 # largest one within reach along the way
        o = []
        for e in reach: a, b = ([float(np.interp(way[j] + e + d, way, xy[:, k])) for k in (0, 1)] for d in (-.03, .03)); o.append(ground(*b) - ground(*a))
        return max(o, key=abs) if len(o) > 1 else o[0]
    M = r["info"].get("modes", []); mode = [next((m for a, m in reversed(M) if a <= x), "") for x in t]
    return dict(speed=np.interp(t, g, np.abs(r["v"])), pitch=np.interp(t, g, r["pitch"]), lean=lean, height=P[i, 2] - P[i[0], 2], climbed=P[i, 2] - P[0, 2], slope=np.array([slope(j) for j in i]), step=np.array([step(j) for j in i]),
                stands=np.array([float(m == "drive") for m in mode]), sees=np.array([float(len(latest(r.get("points") or [], j) or []) > 0) for j in i]))


FLAT = (1440, 2180)                                              # N on one main wheel below 100 Hz: 20,000 times, once (cad/README.md, "The tyre")
EDGE = ((.018, .53), (.037, .42))                                  # (from this height in m, at most this speed in m/s): c6 takes single edges up to 30 mm at 0.5 m/s, any angle, at most 703 N (handoff/control.md, 1,200 runs); higher ones at 0.3 to 0.4 (0.02 to 0.03 for the ripple of the speed)


def hasty(s, r):
    """Why a shot shows an edge taken faster than the controller is proven for, or None. The edge is looked for under the robot and 0.35 m before and behind it, where its tips stand."""
    if s.get("driver"): return None                               # the stairs' climber has its own proof and its own count of the loads ("loads": beyond, in fit)
    Q = quantities(s, r, (-.35, 0.0, .35)); e, v = np.abs(Q["step"]), Q["speed"]; most = np.select([e >= h for h, _ in EDGE[::-1]], [x for _, x in EDGE[::-1]], np.inf); k = np.flatnonzero(v > most)
    return f"frame {k[0]}: an edge of {1e3 * e[k[0]]:.0f} mm at {v[k[0]]:.2f} m/s, proven are {most[k[0]] - .02:.1f}" if len(k) else None


def claims(s, r):
    """Why the caption of a shot says more than its recording, or None. film.json: "claim": {"pitch": [-1, 1]} holds in every frame; {"slope": {"most": [7.8, 8.2]}} the largest value;
    "first" and "last": the first and last frame; "end": the last half second. A caption with a number in it needs a claim."""
    c = s.get("claim", {}); words = f"{s.get('title') or ''} {s.get('text') or ''}"
    if re.search(r"(?<![A-Za-z])\d", words) and not c: return f"the caption \"{words.strip()}\" has a number and no claim in film.json that checks it"
    Q = quantities(s, r) if set(c) - {"score"} else {}
    for q, w in c.items():
        if q == "score":                                         # numbers of a whole series of runs: {"file": in mk3/out, "says": "{top} of {begun} .."} filled in from that file must stand in the caption word for word
            f = os.path.join(MK3, "out", w["file"])
            if not os.path.exists(f): return f"the caption quotes mk3/out/{w['file']}, which is not here"
            try: say = w["says"].format(**json.load(open(f)))
            except KeyError as e: return f"mk3/out/{w['file']} has no {e}"
            if say not in words: return f"the caption must say \"{say}\" (mk3/out/{w['file']})"
            continue
        for how, (lo, hi) in (w.items() if isinstance(w, dict) else [("all", w)]):
            x = dict(all=Q[q], most=Q[q].max(), least=Q[q].min(), first=Q[q][0], last=Q[q][-1], end=Q[q][-12:])[how]; a, b = float(np.min(x)), float(np.max(x))
            if not (a >= lo and b <= hi): return f"the caption needs {q} ({how}) between {lo} and {hi}, the recording has {a:.3g}" + (f" to {b:.3g}" if how in ("all", "end") else "")
    return None


LEAVES = os.path.join(HERE, "leaves.json")
APART = os.path.join(HERE, "tools", "film_inside.json")            # the exploded view: two pictures for the owner, no shot of the film


def leaves(s, key=None):
    """Why the loose leaves of a shot are not checked against its robot and people (leaves.py), or None. key: the leaves of the scene that is open."""
    if s.get("scene") == "studio": return None
    d = json.load(open(LEAVES)) if os.path.exists(LEAVES) else {}; o = inputs(s)
    if d.get("shots", {}).get(s["id"]) != [o["rec"], o["shot"], o["wind"]]: return "loose leaves not checked against this take: python3 leaves.py <fall.npz of the build>"
    return None if key in (None, d["key"]) else f"leaves.json belongs to leaves {d['key']}, the scene has {key}: python3 leaves.py <fall.npz of the build>"


NEAR = 6.0                                                      # m: nearer to the camera nobody may come; faces and cloth do not hold up, and the shots are about the robot


def nearest(F, s):
    """Smallest distance of a person in the picture to the camera over a shot (m), and its frame."""
    r = rec(s["rec"]); best = (99.0, 0)
    for k in range(0, s["n"], 4) if r.get("people") else ():
        c = camera(F, s, k); j = min(int(round(float(rec_time(F, s, k)) * r["hz"])), len(r["people"]) - 1)
        for w in r["people"][j]:
            v = np.array([w[0], w[1], w[2] + 1.6]) - c["pos"]; d = c["R"].T @ v
            if d[2] < 0 and abs(d[0] / d[2]) < 18 / c["lens"] * 1.1: best = min(best, (float(np.linalg.norm(v)), k))
    return best


def unseen_people(F, s, reach=6.0):
    """Persons of the recording that a shot does not put on stage: never in the picture, nor within `reach` (their shadow) of anything in it, nor within 3 m of the robot. {number: smallest distance to the camera}"""
    r = shot_rec(s); P = r.get("people") or [[]]; out = {}; a = np.linspace(0, 2 * np.pi, 16, endpoint=False); D = np.array([(0, 0, h) for h in (0, .6, 1.2, 1.85)] + [(q * math.cos(b), q * math.sin(b), 0) for q in (.5, 2, 4, reach) for b in a])
    for i in range(len(P[0])):
        far, here = 99.0, False
        for k in [*range(0, s["n"], 4), s["n"] - 1]:
            c = camera(F, s, k); t = float(rec_time(F, s, k)); p = np.array(P[min(int(round(t * r["hz"])), len(P) - 1)][i][:3], float); d = (p + D - c["pos"]) @ c["R"]; z = -d[:, 2]; ok = z > .05
            here |= bool((ok & (np.abs(d[:, 0]) < z * 18 / c["lens"] * 1.15) & (np.abs(d[:, 1]) < z * 10.125 / c["lens"] * 1.15)).any()) or np.hypot(*(p - pose(r["B"]["base"], r["hz"], t)[0])[:2]) < 3; far = min(far, float(np.linalg.norm(p - c["pos"])))
        if not here or i in s.get("leave_out", ()): out[i] = far      # "leave_out" in film.json: persons far in the background who are not put on stage, with the reason in the note
    return out


def number(x):
    """A number, or an expression with names of world/layout.py: "X_STAIR + 0.6", "X_WALL - 1", "DESK.x0". So the film follows the world."""
    if not isinstance(x, str): return x
    import ast
    import layout as L
    def f(n):
        if isinstance(n, ast.Constant) and isinstance(n.value, (int, float)): return n.value
        if isinstance(n, ast.Name): return getattr(L, n.id)
        if isinstance(n, ast.Attribute): return f(n.value)[n.attr]
        if isinstance(n, ast.Subscript): return f(n.value)[f(n.slice)]
        if isinstance(n, ast.UnaryOp) and isinstance(n.op, ast.USub): return -f(n.operand)
        if isinstance(n, ast.BinOp): return {ast.Add: float.__add__, ast.Sub: float.__sub__, ast.Mult: float.__mul__, ast.Div: float.__truediv__}[type(n.op)](float(f(n.left)), float(f(n.right)))
        raise ValueError(f"not allowed in a film expression: {x}")
    return float(f(ast.parse(x, mode="eval").body))


def numbers(c):
    """Every expression in a camera -> its number."""
    if isinstance(c, dict): return {k: v if k == "aim" and v == "robot" else numbers(v) for k, v in c.items()}
    return [numbers(v) for v in c] if isinstance(c, list) else number(c)


def plan(path=None):
    """Shot definitions before recording availability, substitutions or editing decisions."""
    with open(path or os.environ.get("FILM") or os.path.join(HERE, "film.json")) as source:
        F = json.load(source)
    if q := F.pop("robot", None):
        with open(os.path.join(HERE, q["file"])) as source:
            shots = {s["id"]: s for s in json.load(source)["shots"]}
        F["shots"] = [shots[i] for i in q["shots"]] + F["shots"]
    for s in F["shots"]:
        s.setdefault("controller", F.get("controller", "c6"))
    return F


def film(path=None):
    F = plan(path)
    for s in F["shots"]:
        s["camera"] = numbers(s["camera"])
    for s in F["shots"]:                                         # a recording made for this shot alone (rec/round_people.json), from the mission before one from takes.py, goes before the general one
        for r in (f"round_{s['id']}", f"{s['rec']}_{s['id']}"):
            if os.path.exists(os.path.join(REC, r + ".json")): s["rec"] = r; break
    t = w = 0; place = {}
    for s in F["shots"]:                                         # time of the wind: the place among all shots in town, recorded yet or not; the workshop has no wind and does not move it on. "start" moves when a missing recording arrives, and the wind would jump inside a shot that is half rendered
        n = int(round(s["dur"] * F["fps"])); a = place.get(s.get("only_without") or s.get("instead_of"))
        place[s["id"]] = w if a is None else a; w += n if a is None and s["scene"] == "campus" else 0; s["wind"] = s.get("wind_at", place[s["id"]] / F["fps"])
    t = 0; F["missing"] = {}; there = {s["id"] for s in F["shots"] if os.path.exists(os.path.join(REC, s["rec"] + ".json"))}
    for s in list(F["shots"]):
        why = None if os.path.exists(os.path.join(REC, s["rec"] + ".json")) else f"no recording {s['rec']}"
        if why is None and s.get("only_without") in there: why = f"not needed: there is a recording for {s['only_without']}"
        c = s.get("instead_of", s["id"]); use = F.get("choice", {}).get(c, c)
        if use != s["id"]: why = f"not chosen: film.json takes {use} (\"choice\")"
        if why is None and isinstance(s.get("from"), dict):
            s["from"] = when(rec(s["rec"]), s["from"]); why = None if s["from"] is not None else f"{s['rec']} never gets there"
        if why:
            F["missing"][s["id"]] = why; F["shots"].remove(s); continue
        s.setdefault("speed", 1.0); s.setdefault("from", 0.0); s.setdefault("scene", "campus"); s.setdefault("overlays", [])
        s["n"] = int(round(s["dur"] * F["fps"])); s["start"] = t; t += s["n"]
    F["total"] = t
    return F


def when(r, w):
    """Moment of a recording: {"when": "x > X_KERB - 0.7", "lead": 1.0} is 1 s before the robot first passes that place. Quantities: x, y, z (m),
    v (m/s), pitch (deg), mast (m), t (s); several conditions joined by "and". "after": s skips the start. So a cut follows
    the event when the run is recorded again. {"when": .., "hit": 21}: the ball meets the robot just after the exposure of frame 21, so that the few milliseconds in
    which it is pressed in fall between two exposures."""
    if "mode" in w:                                              # {"mode": "drive", "lead": 4.6}: so long before the controller first goes into that mode
        t = [a for a, m in r["info"].get("modes", []) if m == w["mode"] and a > 0]; return max(0.0, t[0] - w.get("lead", 0.0)) if t else None
    if "hit" in w and "hit" in r["info"]: return r["info"]["hit"] - 0.0114 - w["hit"] / 24
    P = r["B"]["base"]; q = dict(x=P[:, 0], y=P[:, 1], z=P[:, 2], v=np.array(r["v"]), pitch=np.array(r["pitch"]), mast=np.array(r["mast"]), t=np.arange(len(P)) / r["hz"])
    ok = q["t"] >= w.get("after", 0)
    for c in w["when"].split(" and "):
        a, op, b = c.strip().split(" ", 2); ok = ok & (q[a] > number(b) if op == ">" else q[a] < number(b))
    return max(0.0, float(np.argmax(ok)) / r["hz"] - w.get("lead", 0.0)) if ok.any() else None


def shot(F, sid):
    return next(s for s in F["shots"] if s["id"] == sid)


def even(r):
    """The recorder samples on the first physics step after each 1/hz, up to a few ms late and not always equally late; the film reads sample i as time i / hz.
    So everything is brought to exactly those times, with the time each sample really has. (A ball at 9 m/s would stand 70 mm wrong otherwise.)"""
    t = np.array(r["t"], float); n = len(t); g = np.arange(n) / r["hz"]
    if n < 2 or np.abs(t - g).max() < 1e-4: return r
    x = np.interp(g, t, np.arange(n)); i = np.minimum(x.astype(int), n - 2); u = x - i; mix = lambda A: A[i] * (1 - u.reshape(-1, *[1] * (A.ndim - 1))) + A[i + 1] * u.reshape(-1, *[1] * (A.ndim - 1))
    def poses(P):
        if len(P) != n: return P
        Q = P[:, 3:].copy(); s = np.cumprod(np.r_[1, np.where((Q[1:] * Q[:-1]).sum(1) < 0, -1, 1)]); Y = mix(np.c_[P[:, :3], Q * s[:, None]]); Y[:, 3:] /= np.linalg.norm(Y[:, 3:], axis=1, keepdims=True); return Y
    for k in "BD": r[k] = {b: poses(P) for b, P in r[k].items()}
    for k in ("mast", "tau", "v", "w", "pitch"):
        if len(r.get(k, ())) == n: r[k] = mix(np.array(r[k], float)).tolist()
    r["way"] = {b: mix(np.reshape(np.array(v, float), (n, -1))) for b, v in r.get("way", {}).items() if v}; P = r["people"]
    def crowd(j):
        a, b = P[i[j]], P[i[j] + 1]
        if len(a) != len(b): return a if u[j] < .5 else b
        o = []
        for p, q in zip(a, b): d = [y - z for y, z in zip(q, p)]; d[3] = (d[3] + math.pi) % (2 * math.pi) - math.pi; o.append([z + e * float(u[j]) for z, e in zip(p, d)])
        return o
    r["people"] = [crowd(j) for j in range(n)] if any(P) else P; return r


# Who is who in the "people" of a mission's recording: the order of the actors in autonomy/play.py (Stage). A recording may say it itself: info "who". What stands 20 m below the ground is not on stage.
WHO = {"daily_round": ["person"] * 8 + ["car", "barrier", "ball"]}
BOX = dict(car=(.93, 2.2, 1.40), barrier=(.05, 1.5, 1.0), ball=(.08, .08, .16))                # m: half along x, half along y (they are never turned in the simulation), height


def stage(r):
    """Leaves only persons in "people". What else the mission has moved by hand (car, barrier, ball) has no model in the town: "offstage" says where it stands, and unseen.py that no picture may show that place."""
    P = r["people"]; n = max(map(len, P), default=0); who = r["info"].get("who") or WHO.get(r["info"].get("mission")) or ["person"] * n; r["offstage"] = {}
    if n > len(who): raise SystemExit(f"{r['name']}: {n} actors, {len(who)} known (filmspec.WHO)")
    if not n: return r
    Z = np.array([[p[i][2] for i in range(n)] for p in P]); on = Z > -5
    for i in range(n):
        if on[:, i].any() and who[i] != "person": r["offstage"][who[i]] = np.array([[*p[i][:4], z] for p, z in zip(P, on[:, i])], float)
        if who[i] == "person" and on[:, i].any() != on[:, i].all(): raise SystemExit(f"{r['name']}: person {i} appears out of nothing at {np.flatnonzero(np.diff(on[:, i]))[0] / r['hz']:.1f} s")
    r["people"] = [[p[i] for i in range(n) if who[i] == "person" and on[0, i]] for p in P]; return r


def load(path):
    with open(path) as source:
        r = json.load(source)
    r["name"] = os.path.basename(path)[:-5]
    avatars = None
    if "actor_clock" in r["info"]:
        from actor_clock import actors
        avatars = actors(r, r["info"].get("who") or WHO.get(r["info"].get("mission")))
        r["cylinders"] = r["people"]
    r["B"], r["D"] = ({b: np.array(v, float).reshape(-1, 7) for b, v in r.get(k, {}).items()} for k in ("bodies", "dyn")); r["fine"] = {b: np.array(v, float) for b, v in r.get("fine", {}).items()}
    stage(even(r))
    if avatars is not None: r["people"] = avatars
    return r


def rec(name):
    # A queue can outlive a take. Never check the cached file's loads against
    # a replacement file's checksum.
    path = os.path.join(REC, name + ".json")
    stamp = _stamp(path)
    if name not in _recs or _recs[name][0] != stamp:
        _recs[name] = stamp, load(path)
    return _recs[name][1]


def recorded(s): return os.path.exists(os.path.join(REC, s["rec"] + ".json"))


STUDIO = np.array([60.0, 0.0, 0.0])                               # world/studio.py, S


def shot_rec(s):
    """The recording of a shot. In the studio the robot as it stands in the recording, moved as a whole to the middle of the workshop
    (STUDIO); it faces `turn` degrees (default 180: towards the camera side, with the work bench behind it)."""
    r = rec(s["rec"])
    if s["scene"] != "studio":
        return r
    if "_r" not in s or ("bench" not in (s.get("show") or {}) and s["_r"]["t"] is not r["t"]):
        p, q = pose(r["B"]["base"], r["hz"], s["from"]); yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2)) - math.radians(s.get("turn", 180)); g = 0.0
        try:
            import layout as L
            g = float(L.ground(p[0], p[1]))
        except Exception:
            pass
        c, si = math.cos(yaw), math.sin(yaw); M = np.array([[c, si, 0], [-si, c, 0], [0, 0, 1]]); a, b = math.cos(yaw / 2), -math.sin(yaw / 2); B = {}
        for n, P in r["B"].items():
            w, x, y, z = P[:, 3:].T; B[n] = np.c_[(P[:, :3] - [p[0], p[1], g]) @ M.T + STUDIO, a * w - b * z, a * x - b * y, a * y + b * x, a * z + b * w]
        s["_r"] = dict(r, B=B, way={n: np.c_[w[:, :3] @ M.T, w[:, 3:]] for n, w in r.get("way", {}).items() if n in B}, people=[[] for _ in r["people"]], D={}); s["shift"] = [float(p[0]), float(p[1]), g, yaw]
    return s["_r"]


def rec_time(F, s, k):
    """Recording time (s) of film frame k (may be fractional) of a shot."""
    return s["from"] + np.asarray(k, float) / F["fps"] * s["speed"]


def ease(u):
    return u * u * (3 - 2 * u)


def val(x, u):
    """Constant or keyed value at u (0 ... 1)."""
    if not isinstance(x, dict):
        return np.asarray(x, float)
    K = x["k"]
    if u <= K[0][0]:
        return np.asarray(K[0][1], float)
    for (a, p), (b, q) in zip(K[:-1], K[1:]):
        if u <= b:
            w = ease((u - a) / (b - a)) if x.get("ease", True) else (u - a) / (b - a)
            return np.asarray(p, float) * (1 - w) + np.asarray(q, float) * w
    return np.asarray(K[-1][1], float)


def pose(P, hz, t):
    """Interpolated pose (pos, quat wxyz) of a recorded body at time t."""
    f = np.clip(t * hz, 0, len(P) - 1)
    i = min(int(f), max(len(P) - 2, 0)); u = f - i; j = min(i + 1, len(P) - 1)
    a, b = P[i], P[j]; q = b[3:] if a[3:] @ b[3:] >= 0 else -b[3:]
    q = a[3:] * (1 - u) + q * u
    return a[:3] * (1 - u) + b[:3] * u, q / np.linalg.norm(q)


def track(r, b, P, t):
    """Places and attitudes of a recorded body at the times t (s): from every physics step where the recording has them (footballs), else from its samples P."""
    F = r.get("fine", {}).get(b)
    if F is None: X = [pose(P, r["hz"], x) for x in t]; return np.array([x[0] for x in X]), np.array([x[1] for x in X])
    q = F[:, 4:8] * np.cumprod(np.r_[1, np.where((F[1:, 4:8] * F[:-1, 4:8]).sum(1) < 0, -1, 1)])[:, None]; Q = np.stack([np.interp(t, F[:, 0], q[:, k]) for k in range(4)], 1)
    return np.stack([np.interp(t, F[:, 0], F[:, 1 + k]) for k in range(3)], 1), Q / np.linalg.norm(Q, axis=1, keepdims=True)


def ways(r, b, t):
    """What the recorded speeds of a body add up to until the times t (record.py: m along x, y, z; rad; m of doubt), or None."""
    F = r.get("fine", {}).get(b); W = r.get("way", {}).get(b)
    if F is not None and "shift" not in r: return np.stack([np.interp(t, F[:, 0], F[:, 8 + k]) for k in range(5)], 1)
    return None if W is None else np.stack([np.interp(t, np.arange(len(W)) / r["hz"], W[:, k]) for k in range(5)], 1)


def smooth_robot(r, t, lag):
    """Robot position smoothed over a window (the operator follows the machine, not its vibration)."""
    P, hz = r["B"]["base"][:, :3], r["hz"]
    w = max(lag, 1e-3) * hz; i = np.arange(-int(2.5 * w) - 1, int(2.5 * w) + 2) + t * hz
    g = np.exp(-.5 * ((i - t * hz) / w) ** 2)
    x = np.stack([np.interp(i, np.arange(len(P)), P[:, k]) for k in range(3)], 1)
    return (g[:, None] * x).sum(0) / g.sum()


def _noise(t, seed):
    """Smooth hand movement: a few incommensurate slow sines, unit rms or so."""
    R = np.random.default_rng(seed)
    f = np.array([.23, .41, .73, 1.27, 2.1, 3.7]); a = np.array([1, .8, .55, .3, .12, .05]); p = R.uniform(0, 2 * math.pi, 6); f = f * R.uniform(.85, 1.15, 6)
    return float((a * np.sin(2 * math.pi * f * t + p)).sum() / 1.05)


_sums = {}


MIST = dict(desk=0.6, wide=0.0)                                  # strength of the light in the mist (world/air.py) when grading; every other shot outdoors: 0.8, workshop: none


def mist(s):
    """Strength for a shot; "air": {"gain": x} in film.json goes before it, "air": false leaves out the motes as well."""
    a = s.get("air")
    if a is False or s.get("scene") != "campus": return 0.0
    return float((a or {}).get("gain", MIST.get(s["id"], 0.8)))


def proven(s):
    """None when verify.py found nothing in this shot, for the present recording and robot (out/verified.json)."""
    f = os.path.join(OUT, "verified.json"); v = json.load(open(f)).get(s["id"]) if os.path.exists(f) else None; now = {k: v_ for k, v_ in inputs(s).items() if k in ("rec", "robot", "pads", "ways", "shot", "touch.py", "blender_film.py", "robot_materials.py", *(("people.py", "people") if s["scene"] == "campus" else ()))}
    if not v: return "not verified (verify.py)"
    if not v.get("steps"): return "verified without the steps (steps.py): verify.py again"
    if v.get("every", 9) != 1: return "verified, but people and moving parts not in every frame: verify.py .. --every 1"
    if v["made_of"].get("shot") == inputs({k: x for k, x in s.items() if k not in ("led", "lamps")})["shot"]: now["shot"] = v["made_of"]["shot"]      # light only: nothing stands or moves otherwise than in the shot that was checked
    if any(v["made_of"].get(k) != x for k, x in now.items()): return "verified with another " + ", ".join(k for k, x in now.items() if v["made_of"].get(k) != x)
    if s["scene"] == "campus" and v.get("unseen") != __import__("unseen").key(s): return "its camera was not checked for what must not be seen (unseen.py): verify.py again"
    if v["violations"]: return f"{v['violations']} violations (verify.py)"
    if posed(s): return None                                     # no recording moves it
    f = os.path.join(OUT, "joints.json"); j = json.load(open(f)).get(s["rec"]) if os.path.exists(f) else None      # between the pictures too: the robot's parts against each other, all the way
    if not j or j["rec"] != now.get("rec") or j["robot"] != now.get("robot"): return "the robot's moving parts not checked against each other for this recording (joints.py)"
    return f"the robot goes through itself: {j['bad'][0][0]}, {1e3 * j['bad'][0][1]:.0f} mm at {j['bad'][0][2]} s (joints.py)" if j["bad"] else "the arms go through each other (joints.py)" if j["air"] and j["air"][0] <= 0 else None


def checked(main):
    """Runs a check so that breaking off never reads like a verdict. Exit 0: everything asked for was looked at, nothing found. 1: something found. 3: NOT CHECKED, whatever stopped it (an error, a missing file,
    no memory, known answers that are wrong, nothing to look at). Killed from outside it cannot say anything: any other exit code means NOT CHECKED too (tools/verdict.sh)."""
    try: main(); why = "it ended without a verdict"
    except SystemExit as e:
        if isinstance(e.code, int) and int(e.code) in (0, 1): raise
        why = e.code
    except BaseException as e: import traceback; traceback.print_exc(); why = f"{type(e).__name__}: {e}"
    sys.stdout.flush(); print(f"NOT CHECKED: {why}", flush=True); sys.exit(3)


def known(ids, all_):
    """Shots or recordings asked for that do not exist: a check of nothing finds nothing."""
    if (no := [x for x in ids if x not in all_]) or not ids: raise SystemExit(f"no such shot or recording: {', '.join(no)}" if no else "nothing named to look at")


def _stamp(p):
    stat = os.stat(p)
    return p, stat.st_ino, stat.st_mtime_ns, stat.st_ctime_ns, stat.st_size


def sha(p):
    if not os.path.exists(p): return None
    k = _stamp(p)
    if k not in _sums:
        h = hashlib.sha1()
        with open(p, "rb") as f:
            while b := f.read(1 << 24): h.update(b)
        _sums[k] = h.hexdigest()[:16]
    return _sums[k]


SCENES = os.path.join(HERE, "scenes.json")                       # the one place where the film's scene files are named: {"campus": {"name", "sha1": [..], "draft": why it may not be in the film}, "studio": ..}


def world(s):
    """The scene file of a shot."""
    return WORKSHOP if s.get("scene") == "studio" else WORLD


def pinned(s, have=None):
    """Why the scene file of a shot (or the one with the checksum `have`) is not the film's, or None."""
    w = json.load(open(SCENES))["studio" if s.get("scene") == "studio" else "campus"]; p = world(s); v = "WORKSHOP" if s.get("scene") == "studio" else "CAMPUS"
    if have is None and not os.path.exists(p): return f"no scene file at {p}: set {v} to the {w['name']}"
    have = have or sha(p)
    if os.environ.get("LIGHT") and os.path.exists(p + ".of"): have = open(p + ".of").read().strip()      # a copy without its pictures, for checks only (tools/light.py): beside it lies the checksum of the file it was made of
    if not w["sha1"]: return f"no checksum of the {w['name']} in {os.path.basename(SCENES)} yet"
    return None if any(x.startswith(have) for x in w["sha1"]) else f"the scene file has sha1 {have}, the {w['name']}, has {w['sha1'][0][:16]} ({os.path.basename(SCENES)}): set {v} to the right file"


SECTION = ("parts.json", "sequence.json", "robot_layout.json", "robot_build.json")      # what robot_shots.py reads beside robot.glb


def inputs(s):
    """Checksums of everything a rendered frame of a shot depends on (not the words and numbers laid over it later)."""
    if "bench" in s.get("show", {}): s = {**s, "from": .1, "speed": 1.0}      # what robot_shots.bench makes of it; the queue and the machine must count alike
    j = lambda *a: os.path.normpath(os.path.join(HERE, *a))
    o = {n: sha(p) for n, p in dict(rec=os.path.join(REC, s["rec"] + ".json"), robot=os.path.join(ROBOT, "robot.glb"), people=j("assets", "people.blend"), pads=j("..", "..", "out", "pad_on_edge.json"),
                                    **{f: j(f) for f in ("blender_film.py", "people.py", "robot_materials.py", "touch.py")},
                                    wind=j("..", "world", "wind.py"), air=j("..", "world", "air.py"), leaves=j("..", "world", "fall_out.json"), world=world(s)).items()}
    if s.get("explode") is not None: o["ways"] = moves_key()
    if "show" in s: o["section"] = hashlib.sha1("".join(sha(p) or "-" for p in [j("robot_shots.py"), j("tools", "robot_build.py"), *(os.path.join(ROBOT, n) for n in SECTION)]).encode()).hexdigest()[:16]
    if s.get("scene") == "studio": o["wind"] = o["leaves"] = o["air"] = None
    else: o["wind"] = f"{o['wind']} from {s.get('wind', 0):.3f} s"
    o["shot"] = hashlib.sha1(json.dumps({k: s.get(k) for k in ("camera", "from", "n", "speed", "scene", "explode", "overlays", "full", *(k for k in ("led", "lamps", "show", "turn", "leave_out") if k in s))} | {"air": {a: b for a, b in s["air"].items() if a != "gain"} or None if isinstance(s.get("air"), dict) else s.get("air")}, sort_keys=True).encode()).hexdigest()[:16]
    if s.get("scene") == "campus" and recorded(s) and "actor_clock" in rec(s["rec"])["info"]:
        o["shot"] = hashlib.sha1((o["shot"] + sha(j("actor_clock.py"))).encode()).hexdigest()[:16]
    return o


def is_static(s):
    c = s["camera"]
    return "pos" in c and not isinstance(c["pos"], dict)


def camera(F, s, k):
    """Camera at film frame k (fractional allowed) of a shot: dict(pos, R (columns right, up, back), lens, focus, fstop)."""
    c, r = s["camera"], shot_rec(s)
    u = min(1.0, max(0.0, k / max(1, s["n"] - 1))); t = float(rec_time(F, s, k)); tf = k / F["fps"]
    robot = smooth_robot(r, t, c.get("lag", .35) * s["speed"] + .02)
    off = val(c.get("off", [0, 0, 0]), u)
    aim = c.get("aim", "robot")
    target = robot + off if isinstance(aim, str) else val(aim, u) + (off if "off" in c else 0)
    if "orbit" in c:
        o = c["orbit"]; az, el, d = (math.radians(float(val(o["az"], u))), math.radians(float(val(o["el"], u))), float(val(o["dist"], u)))
        centre = smooth_robot(r, t, c.get("lag", .35) * 2 * s["speed"] + .02) + val(o.get("off", c.get("off", [0, 0, 0])), u)
        pos = centre + d * np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
    else:
        pos = val(c["pos"], u)
    hand = c.get("hand", 1.0); sd = sum(map(ord, s["id"])) * 7
    if not is_static(s):
        pos = pos + hand * .004 * np.array([_noise(tf, sd + 11), _noise(tf, sd + 12), .7 * _noise(tf, sd + 13)])
    z = pos - target; z /= np.linalg.norm(z)
    x = np.cross([0, 0, 1.0], z); x /= np.linalg.norm(x); y = np.cross(z, x)
    lens = float(val(c.get("lens", 35), u)); R = np.stack([x, y, z], 1)
    fu, fv = val(c.get("frame", [0, 0]), u); h = 18.0 / lens
    a = -math.radians(hand * .13) * np.array([_noise(tf, sd + 1), _noise(tf, sd + 2), .5 * _noise(tf, sd + 3)]) * min(1.0, 35 / lens)
    pan, tilt, roll = math.atan(fu * h) + a[0], -math.atan(fv * h * F["height"] / F["width"]) + a[1], a[2] + math.radians(float(val(c.get("roll", 0), u)))

    def rot(ax, q):
        co, si = math.cos(q), math.sin(q); i, j = [(1, 2), (2, 0), (0, 1)][ax]; M = np.eye(3); M[i, i] = M[j, j] = co; M[i, j], M[j, i] = -si, si; return M
    R = R @ rot(1, pan) @ rot(0, tilt) @ rot(2, roll)
    fo = c.get("focus", "robot")
    if isinstance(fo, str):
        p = smooth_robot(r, t, .25 * s["speed"] + .02); focus = float(-(p - pos) @ R[:, 2]) - .15
    else:
        focus = float(val(fo, u))
    return dict(pos=pos, R=R, lens=lens, focus=max(.12, focus), fstop=float(val(c.get("fstop", 4.0), u)))


def project(cam, F, P):
    """World points -> pixels (x right, y down) of the final picture, and depth."""
    q = (np.atleast_2d(P) - cam["pos"]) @ cam["R"]
    w, h = F["width"], F["height"]; f = cam["lens"] / 36 * w; d = np.maximum(-q[:, 2], 1e-6)
    return np.stack([w / 2 + f * q[:, 0] / d, h / 2 - f * q[:, 1] / d], 1), -q[:, 2]


WAYS = os.path.join(HERE, "ways.json")                          # tools/draw_apart.py: how every part moves when the robot is drawn apart, so that none goes through another one
LIFT = .22                                                       # m: the whole robot rises meanwhile, so that nothing is pushed through the floor (apart.py)


@functools.lru_cache(None)
def moves(): return json.load(open(WAYS)) if os.path.exists(WAYS) else {}


def inner(N, t):
    """An omni tip has two wheels side by side that turn each for itself: its parts are called ..0 and ..1, "tipR" and "tipRi" in a recording. The CAD puts the screws of both into one node: those beyond y (m)
    on this side (+1, -1) belong to wheel 1. N: nodes of robot.json, t: "tipF" or "tipR"."""
    y = [np.mean([d["centre"][1] for n, d in N.items() if d["body"] == t and n.endswith(k)]) for k in "01"]; return (y[0] + y[1]) / 2, np.sign(y[1] - y[0])


def pieces(tri):
    """A merged mesh (n triangles x 3 corners x 3) taken into its single bodies: [(middle, numbers of its triangles)], sorted by place.
    A screw that ends flush with its press nut shares corners with it: the two follow each other in the file and each is closed by itself."""
    _, i = np.unique(tri.reshape(-1, 3).round(5), axis=0, return_inverse=True); f = i.reshape(-1, 3); l = np.arange(i.max() + 1)
    while True:                                                   # every corner takes the lowest number of its triangles until nothing changes
        n = l.copy(); np.minimum.at(n, f.ravel(), np.repeat(l[f].min(1), 3)); n = n[n]
        if (n == l).all(): break
        l = n
    g = l[f[:, 0]]; o = []

    def closed(k):
        e = np.sort(np.vstack([f[k][:, :2], f[k][:, 1:], f[k][:, ::2]]), 1); return (np.unique(e, axis=0, return_counts=True)[1] % 2 == 0).all()
    for u in np.unique(g):
        k = np.flatnonzero(g == u); r = np.split(k, np.flatnonzero(np.diff(k) > 1) + 1); o += r if len(r) > 1 and all(closed(x) for x in r) else [k]
    o = [((tri[k].reshape(-1, 3).min(0) + tri[k].reshape(-1, 3).max(0)) / 2, k) for k in o]
    return sorted(o, key=lambda x: tuple(x[0].round(4)))


def moves_key(w=None, proof=False):
    """The ways of all parts, for the frames; for the proof in ways.json also what it was made with: this robot.glb and this way of counting."""
    w = w or moves(); k = json.dumps([w.get(k) for k in ("parts", "screws")], sort_keys=True)
    return hashlib.sha1((k + (sha(os.path.join(ROBOT, "robot.glb")) + sha(os.path.join(HERE, "tools", "draw_apart.py")) + sha(os.path.join(HERE, "pierce.py")) if proof else "")).encode()).hexdigest()[:16]


def soft(u): u = min(1.0, max(0.0, u)); return u * u * (3 - 2 * u)


def along(w, X):
    """Displacement of a part (m, robot axes), without the lift, when X of the movement (0 ... 1) is over; w: its moves [dx, dy, dz, from, long], added up."""
    return sum((soft((X - f) / n) * np.array([x, y, z]) for x, y, z, f, n in w), np.zeros(3))


def explode_offset(m, X, name=""):
    """Displacement of a part in the exploded view (robot axes); m: entry of mk3/out/robot.json nodes."""
    w = moves().get("parts", {}).get(name, moves().get("screws", {}).get(name))
    if w is None: raise KeyError(f"{name} has no way in ways.json: tools/draw_apart.py")
    return along(w, X) + [0, 0, LIFT * X]


def latest(L, k):
    v = None
    for i, x in L:
        if i <= k: v = x
        else: break
    return v


def telemetry(r, t, v, t0=0.0):
    """Recorded quantity at time t. height: what the robot has climbed since t0, the start of the shot."""
    i = int(np.clip(round(t * r["hz"]), 0, len(r["t"]) - 1)); m = r["v"]
    j0, j1 = max(0, i - 6), min(len(m), i + 7)
    return {"speed": lambda: abs(float(np.mean(m[j0:j1]))), "pitch": lambda: float(np.mean(r["pitch"][j0:j1])), "mast": lambda: 1000 * r["mast"][i],
            "yaw": lambda: float(np.mean(r["w"][j0:j1])), "time": lambda: t, "climbed": lambda: float(r["B"]["base"][i, 2] - r["B"]["base"][0, 2]), "height": lambda: float(r["B"]["base"][i, 2] - r["B"]["base"][int(np.clip(round(t0 * r["hz"]), 0, len(r["t"]) - 1)), 2]),
            "torque": lambda: float(np.max(np.abs(r["tau"][i]))), "travelled": lambda: float(np.hypot(*np.diff(r["B"]["base"][:i + 1, :2], axis=0).T).sum())}[v]()


def bake(F):
    os.makedirs(OUT, exist_ok=True); o = dict(F, shots=[])
    for s in F["shots"]:
        C = [camera(F, s, k) for k in range(s["n"])]
        o["shots"].append(dict({k: v for k, v in s.items() if k != "_r"}, cams=[[round(float(x), 5) for x in [*(c["pos"] - (STUDIO if s["scene"] == "studio" else 0)), *c["R"].T.ravel(), c["lens"], c["focus"]]] for c in C]))
    o.pop("missing", None); json.dump(o, open(os.path.join(OUT, "baked.json"), "w"), separators=(",", ":"))
    return o


if __name__ == "__main__":
    F = film(); bake(F)
    for s in F["shots"]:
        print(f"{s['id']:12s} {s['start']:5d} +{s['n']:4d}  {s['rec']:14s} {s['scene']:7s} {'locked' if is_static(s) else 'moving'}  {s.get('title', '')}")
        d, k = nearest(F, s)
        if d < NEAR and s["scene"] != "studio": print(f"             PERSON TOO NEAR: {d:.1f} m from the camera in frame {k}")
    for i, w in F["missing"].items():
        print(f"{i:12s} left out: {w}")
    print(F["total"], "frames,", round(F["total"] / F["fps"], 1), "s")
