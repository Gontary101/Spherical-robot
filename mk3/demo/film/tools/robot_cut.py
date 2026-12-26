"""Times and camera of the shot `assembly` from the plan of tools/robot_build.py, written into the film's list of shots: run it again when the plan is new.

    ROBOT=<folder with robot_build.json> python3 tools/robot_cut.py [tools/film_robot.json] [shot]      prints seconds, pace and how near the parts come to the camera

The plan runs in its own seconds r (before the end); WAY ties its moments to seconds of the film: quick while the units build themselves over the floor, slow when the hemispheres close.
The camera is one glide through the points WAY, each tied to a moment of the plan; between them it runs on a smooth curve (no stop at a point)."""
import json
import os
import re
import sys

import numpy as np
from scipy.interpolate import PchipInterpolator

HERE = os.path.dirname(os.path.abspath(__file__)); FILM = os.path.dirname(HERE); sys.path[:0] = [FILM, HERE]
import filmspec as FS  # noqa: E402
import robot_build as RB  # noqa: E402

STAND = .45                                                       # s of the recording at the end
# moment of the plan -> (s of the shot, camera from the middle of the workshop, looks at, lens mm). The rhythm is the one the owner has approved on 23 December: a new plan keeps these seconds
WAY = [
    ("end", .10, (-.05, 0, 3.75), (0, 0, 0), 29.5),
    ("units", 2.10, (-1.05, -1.35, 2.75), (0, 0, .55), 29),
    ("middle", 3.14, (-1.45, -1.70, 1.95), (0, 0, 1.03), 34),
    ("left", 4.70, (-1.55, -1.75, 1.45), (0, -.03, 1.16), 42),
    ("last", 7.64, (-1.45, -1.75, 1.30), (0, 0, 1.15), 47),
    ("touch", 8.54, (-1.45, -1.75, 1.30), (0, 0, 1.15), 47),
    ("stand", 9.0, (-1.45, -1.75, 1.30), (0, 0, 1.15), 47)]
DOWN = .68, .82                                                   # m, how far camera and aim go down with the robot


def check_stages(shots, sequence):
    """Catch obsolete or premature assembly steps before sending shots to Blender."""
    steps = sequence["units"]["robot"]
    for shot in shots:
        show = shot.get("show", {})
        if "until" not in show:
            continue
        indices = [i for i, step in enumerate(steps) if step["what"] == show["until"]]
        if len(indices) != 1:
            raise ValueError(f"{shot['id']} needs one assembly step named {show['until']!r}, found {len(indices)}")
        if shot["id"] == "r_arm":
            # The close-up moves the front arm. Fitting the left plate alone leaves its bearing loose.
            stop = indices[0] + (0 if show.get("bare") else 1)
            fitted = {part for step in steps[:stop] for part in step.get("parts") or [step["what"]]
                      if not any(re.fullmatch(pattern, part) for pattern in show.get("hide", ()))}
            required = {"plate_L", "plate_R", "arm_act_F", "arm_hub_F", "arm_tube_F", "arm_tip_F",
                        "arm_trunnion_F", "arm_journal_F", "arm_journal_screw_F",
                        "arm_detent_plunger_F0", "arm_detent_plunger_F1"}
            if required - fitted:
                raise ValueError(f"r_arm needs the fitted front arm, missing {sorted(required - fitted)}")


def cut(plan, n=97):
    """-> seconds, keys of the plan, of the camera's place, of its aim, of its lens over the shot (0 .. 1)"""
    wide = 2.46 / json.load(open(os.path.join(FS.ROBOT, "robot_layout.json")))["size"][0]; way = [(*w[:4], w[4] * (wide if w[0] == "end" else 1)) for w in WAY]      # more parts than on 23 December: the lens opens by as much as the picture on the floor has grown
    U = plan["units"]; first = min(x["t"] for x in plan["pieces"].values() if "t" in x); at = dict(end=plan["end"], units=plan["units_from"], left=U["hemisphere L"]["t"] + .5, last=first, touch=0, stand=-STAND); at["middle"] = (at["units"] + at["left"]) / 2; R = np.array([at[w[0]] for w in way]); tw = np.array([w[1] for w in way]); T = tw[-1]
    t = np.linspace(tw[0], T, 2001); r = PchipInterpolator(tw, R)(t); r = np.where(t > tw[-2], -(t - tw[-2]) * STAND / (T - tw[-2]), r); tw = np.r_[0, tw[1:]]      # smooth from moment to moment, never back; after the touch the recording runs at its own speed
    x = np.linspace(0, T, n); o = np.array([np.subtract(w[2], w[3]) for w in way]); ball = np.c_[np.arctan2(o[:, 0], -o[:, 1]), np.arctan2(o[:, 2], np.hypot(o[:, 0], o[:, 1])), np.linalg.norm(o, axis=1)]      # round the place it looks at: angle, height, distance; so it turns evenly when it leaves the place straight above
    V = np.c_[ball, np.array([[*w[3], w[4]] for w in way])]; C = PchipInterpolator([tw[0] - .5, *tw, tw[-1] + .5], np.r_[V[:1], V, V[-1:]])(x);      # never beyond the points; at rest at both ends
    C[:, :3] = C[:, 3:6] + C[:, 2:3] * np.c_[np.sin(C[:, 0]) * np.cos(C[:, 1]), -np.cos(C[:, 0]) * np.cos(C[:, 1]), np.sin(C[:, 1])]; q = np.interp(x, t, r)[:, None] + np.linspace(-.1, .1, 9); down = 1 - ((RB.frame(plan, "robot", q.ravel())[:, 2] - plan["z0"]) / (RB.LIFT - plan["z0"])).reshape(q.shape).mean(1); C[:, 2] -= DOWN[0] * down; C[:, 5] -= DOWN[1] * down      # it goes down with the robot
    C[:, :2] += FS.STUDIO[:2]; C[:, 3:5] += FS.STUDIO[:2]; key = lambda v: dict(k=[[round(float(a / T), 5), np.round(b, 4).tolist()] for a, b in zip(x, v)], ease=False); far = np.linalg.norm(C[:, :3] - C[:, 3:6], axis=1)
    y = np.linspace(0, T, 121); return T, dict(k=[[round(float(a / T), 5), round(float(b), 4)] for a, b in zip(y, np.interp(y, [0, *t], [r[0], *r]))], ease=False), key(C[:, :3]), key(C[:, 3:6]), key(C[:, 6]), key(far)


def near(plan, T, build, pos):
    """The nearest that a piece comes to the camera (m, by its surrounding ball), when, which."""
    import robot_layout as RL
    L = json.load(open(os.path.join(FS.ROBOT, "robot_layout.json"))); best = (9, 0, ""); t = np.arange(0, T, 1 / 24); r = np.array([float(FS.val(build, a / T)) for a in t]); c = np.array([FS.val(pos, a / T) for a in t]) - FS.STUDIO; P = json.load(open(os.path.join(FS.ROBOT, "parts.json")))["parts"]; low = []
    for n, x in L["pieces"].items():
        b = np.array([P[p.split("#")[0]][5] for p in x["parts"]]); rad = float(np.linalg.norm(b[:, 3:].max(0) - b[:, :3].min(0)) / 2) if not any("#" in p for p in x["parts"]) else .04; p, q, _ = RB.pose(plan, n, np.maximum(r, 0)); m = p + RB.qrot(q, np.tile(plan["pieces"][n]["mid"], (len(r), 1))); d = np.linalg.norm(m * [-1, -1, 1] - c, axis=1) - rad; k = int(d.argmin()); low.append((float(d[k]), round(float(t[k]), 2), n))
    return sorted(low)[:4]


if __name__ == "__main__":
    a = [x for x in sys.argv[1:]]; f = a[0] if a else os.path.join(HERE, "film_robot.json"); name = a[1] if len(a) > 1 else "r_assembly"; F = json.load(open(f)); s = next(x for x in F["shots"] if x["id"] == name); plan = json.load(open(os.path.join(FS.ROBOT, RB.OUT))); T, build, pos, aim, lens, far = cut(plan)
    with open(os.path.join(FS.ROBOT, "sequence.json")) as source:
        check_stages(F["shots"], json.load(source))
    for x in F["shots"]:                                         # the shot before it ends where this one begins
        if x["id"] == "r_parts": x["camera"]["lens"] = {"k": [[0, WAY[0][4]], [1, FS.val(lens, 0).round(4).tolist()]]} if abs(FS.val(lens, 0) - WAY[0][4]) > 1e-3 else WAY[0][4]
    s["dur"] = T; s["speed"] = 0; s["show"]["build"] = build; s["camera"].update(pos=pos, aim=aim, lens=lens, focus=far); json.dump(F, open(f, "w"), indent=1); h = [20.25 / FS.val(lens, u) * FS.val(far, u) for u in (.8, .9, 1.0)]
    print(f"{T:.2f} s for {plan['end']:.2f} s of plan; ball {[round(.594 / float(x), 2) for x in h]} of the picture's height at 80, 90, 100 %; nearest to the camera: {near(plan, T, build, pos)}")
