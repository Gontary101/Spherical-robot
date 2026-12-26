"""
Proof of the service jobs: with the robot complete, undo only the screws named here and slide the named pieces out.

    python mk3/cad/service.py [words]    # table and mk3/out/service.json (only jobs whose name holds one of the words); exits non-zero if a job is not possible as written

Same rules as sequence.py: a key must reach every screw (here with KEY mm of straight shank, so that the hand stays outside the robot), nothing
that is still in place may be touched, and no remaining screw may hold the piece. Jobs start from the complete robot; the steps of a job
build on each other. What is glued, riveted or pressed to a piece, and its press nuts and inserts, leave with it. What opens by hand (quarter-turn latches, plugs) is a step without screws. The jobs on the arms are done with the arms unfolded (POSED).
A bond may only be undone where the job says how (fifth entry of a step). BENCH: a job on a piece that has left the robot; it starts with that piece alone.
NOTES: what the proof does not see (cables, heat) and what one has to know to put it back.
"""
from dataclasses import dataclass
import importlib
import json
import re
import sys
import time

import numpy as np

import body as B
from assemble import MODULES, build
from base import *
from sequence import ARMS, AX, HALVES, WINDOW, World, posed, unlatch, way_out
from stamp import commit

KEY = 180.0
X_, Y_, Z_ = (1, 0, 0), (0, 1, 0), (0, 0, 1)
neg = lambda d: tuple(-x for x in d)

_hemi = r"(disc|star|edge_ring|web\d|shell\d|side_pad\d|crown_pad\d|stop_strip\d)_L|(edge|rim)_L\d+"
_hub = r"(snout|shaft|hub|bearing\d|shim\d|circlip|vring)_L|hub_L\d+"
_open = [("cap with the white ring", r"cap_L\d", r"cap_L|white_ring\d_L", Y_), ("foam plug", None, r"plug_L", Y_)]
_wheel_off = _open + [("hemisphere", r"(disc|hub)_L\d", _hemi, Y_)]                                   # hub, shaft and snout stay on the plate
_computer = [("cover of the computer", r"(cover_screw|comp_bolt)\d", "UNIT:computer lid", Y_), ("computer", r"comp_screw\d", "UNIT:computer", Y_)]
_other = [(p, j and j.replace("_L", "_R"), q.replace("_L", "_R"), neg(d)) for p, j, q, d in _wheel_off]
_unit = lambda t: rf"arm_(hub|tube|tip|ring|act|detent_plunger)_{t}\d?|(tip|skate|omni)_\w+_{t}\d?"


BELT_UNDO = ("Support the panel. With the drawer out, pull the embedded wire through the sacrificial PU bond on the fixed stator. "
             "Keep the camera pads on the panel. Strip both seats, inspect and renew per BELT.md before loading the robot.")


def _arm(t, near, d, drawer):
    """Arm t between the plates; `near` is the wheel on the side of its trunnion, d the way out"""
    off, y = (_wheel_off, _other) if near == "L" else (_other, _wheel_off), Y_ if near == "L" else neg(Y_)
    return [(f"{side} wheel: {q[0]}", *q[1:]) for side, w in zip(("near", "far"), off) for q in w] + [
        ("battery plug, lifted out of its cradle", None, f"sbs_(body|pack)_{'R' if near == 'L' else 'L'}", neg(y)), ("drawer", None, f"UNIT:{drawer} drawer", d), ("belt panel", rf"panel_screw_{t}\d", f"UNIT:belt panel {t}", d), ("journal", f"arm_journal_screw_{t}", f"arm_journal_{t}", y),
        ("arm with its actuator and ring", rf"arm_act_screw_{t}\d", _unit(t), d), ("only if it is worn: trunnion bearing", None, f"arm_trunnion_{t}", y, PRESS)]


@dataclass(frozen=True)
class Withdrawal:
    """Rigid translation to clear the pins, followed by a straight exit."""
    first: tuple
    mm: float
    exit: tuple

    def __post_init__(self):
        if not (math.isfinite(self.mm) and self.mm > 0):
            raise ValueError("positive finite withdrawal travel required")
        for axis in (self.first, self.exit):
            if len(axis) != 3 or not math.isclose(math.hypot(*axis), 1.):
                raise ValueError("withdrawal requires unit directions")


def path_free(world, names, left, direction):
    if not isinstance(direction, Withdrawal):
        return world.free(names, left, direction)
    ok, block = world.free(names, left, direction.first, far=direction.mm)
    if not ok:
        return False, f"{block} during pin withdrawal"
    shift = tuple(x * direction.mm for x in direction.first)
    return world.free(names, left, direction.exit, off=shift)


def motion(piece, direction, parts):
    row = dict(piece=piece, parts=parts)
    if isinstance(direction, Withdrawal):
        row["first"] = dict(direction=list(direction.first), mm=direction.mm)
        direction = direction.exit
    row["direction"] = [float(x) for x in direction]
    return row


def _rim_screws(i):
    return [j for j, a in enumerate((*B.RIM_AT_ARCH, *B.RIM_AT_PLATE)) if sum(a > c for c in B.RIM_CUTS) == i]


LEFT_RIM = "change the printed rim, all five pieces"
RIGHT_RIM = "change the right printed rim, all five pieces"


def rim_service(side):
    """The feedthrough pins have to clear the plate before the harness can leave."""
    left = side == "L"
    y = Y_ if left else neg(Y_)
    steps = list(_wheel_off if left else _other)
    if left:
        steps.append(("relay tray with its boards", r"shoulder_screw_L\d", r"tray_shoulder_L|rc_rx|(relay_pre|relay_coil|rc_relay)(_p\d+)?", y))
    steps.append(("light socket", None, "led_plug_" + side, y))
    steps.append(("drawer", None, "UNIT:rear drawer" if left else "UNIT:front drawer", neg(X_) if left else X_))
    panel = "R" if left else "F"
    steps.append(("belt panel", rf"panel_screw_{panel}\d", "UNIT:belt panel " + panel, neg(X_) if left else X_))
    # Keep the slider captured. The socket and the pins part, but the
    # insulation sleeves remain in the plate. Take off the right saddle
    # with the guide, preserving their bond and their relative pose.
    feed = r"(flex_(clamp|cover|guide|guide_cap|return\d|saddle)|led_lead)_" + side
    steps.append(("light cartridge, guide and ribbon", None, feed, Withdrawal(neg(y), 12., X_),
                  "Cut the bond to the plate and release the guide from the rim. On the right separate the saddle from the print. Replace the feed assembly."))
    for i in (2, 0, 4, 1, 3):
        a = math.radians(B.RIM_OFF[i])
        screws = "|".join(f"rim_screw_{side}{j}" for j in _rim_screws(i))
        steps.append((f"piece {i}", screws, f"UNIT:rim piece {side}{i}", ((1 if left else -1)*math.cos(a), 0, math.sin(a))))
    return steps


PRESS = "medium-strength retaining compound (e.g. Loctite 641: 12 MPa on steel): press out, up to 21 kN for each bearing 35 x 16, 6 kN for the trunnion's; a complete spare arm avoids it"
# job: [(piece, screws to undo, parts that leave together, direction or None = any axis[, how a bond is undone])]; regular expressions on part names
JOBS = {
    "wheel off": _wheel_off,
    "wheel off with its hub, for the drive actuator": _open + [("wheel, hub, shaft and snout", r"(shaft|snout)_L\d", _hemi + "|" + _hub + r"|disc_L\d", Y_)],
    "right battery pack out": _other + [("pack", r"pack_(m4|top)_R\d+", "UNIT:battery pack R", neg(Y_))],
    "battery pack out": _wheel_off + [("pack", r"pack_(m4|top)_L\d+", "UNIT:battery pack L", Y_)],
    "front tip: change both skate wheels": [("outer wheel", r"tip_end_screw_F0", r"skate_(cap|core|tread)_F0", Y_), ("inner wheel", r"tip_end_screw_F1", r"skate_(cap|core|tread)_F1", neg(Y_))],
    "rear tip: change both omni-wheels": [("outer wheel", r"tip_end_screw_R0|omni_screw_R0\d", r"omni_(plates|rollers)_R0", neg(Y_)),
                                          ("inner wheel", r"tip_end_screw_R1|omni_screw_R1\d", r"omni_(plates|rollers)_R1", Y_)],
    "computer out": _wheel_off + _computer,
    LEFT_RIM: rim_service("L"),
    RIGHT_RIM: rim_service("R"),
    "front drawer out": [("drawer", None, "UNIT:front drawer", X_)],
    "rear drawer out": [("drawer", None, "UNIT:rear drawer", neg(X_))],
    "change the rubber of the front arm's rest": _wheel_off + _computer + [("post with its cup, up between plate and mast box, arm swung out", r"arm_stop_screw_F0", r"arm_stop_(post|cup)_F0", Z_)],
    "change the front arm": _arm("F", "L", X_, "front"),
    "change the rear arm": _arm("R", "R", neg(X_), "rear"),
    "front arm on the bench: new link": [
        ("actuator with its ring", r"arm_hub_screw_F\d", r"arm_(act|ring)_F", neg(Y_)), ("outer wheel", r"tip_end_screw_F0", r"skate_(cap|core|tread)_F0", Y_),
        ("inner wheel", r"tip_end_screw_F1", r"skate_(cap|core|tread)_F1", neg(Y_)), ("shaft with clutches and inner boss", None, r"tip_shaft_F|skate_boss_F1|tip_clutch_F\d", None, PRESS), ("detent plungers", None, r"arm_detent_plunger_F\d", None)],
    "rear arm on the bench: new link": [
        ("actuator with its ring", r"arm_hub_screw_R\d", r"arm_(act|ring)_R", Y_), ("outer wheel", r"tip_end_screw_R0|omni_screw_R0\d", r"omni_(plates|rollers)_R0", neg(Y_)),
        ("inner wheel", r"tip_end_screw_R1|omni_screw_R1\d", r"omni_(plates|rollers)_R1", Y_), ("outer boss", None, r"omni_boss_R0", neg(Y_)), ("inner boss", None, r"omni_boss_R1", Y_),
        ("shaft with its bearings", None, r"tip_shaft_R|tip_(bearing|spacer)_R\d?", None, PRESS), ("detent plungers", None, r"arm_detent_plunger_R\d", None)],
}
JOBS["drive actuators out, the left half is off"] = [("deck", r"deck_screw_R\d", r"deck", X_), ("axle: drives, ring, mast box with mast and both bays", r"act_R\d", "UNIT:axle with mast and bays", Y_)]
JOBS["axle on the bench: mast and bays off"] = [
    ("front bay", r"bay_screw_F\d", "UNIT:front bay", X_), ("rear bay", r"bay_screw_R\d", r"bay_R", neg(X_)), ("front pins, pulled with an M5 screw in their thread", None, r"mast_pin_F\d", X_),
    ("rear pins", None, r"mast_pin_R\d", neg(X_)), ("mast with its box, up off the ring", r"mast_screw_[FR]\d", "UNIT:mast", Z_)]
JOBS["axle on the bench: change one drive"] = [("left drive", r"ring_screw_L\d", r"drive_L|ring_shim", Y_)]
POSED = {k: ARMS for k in JOBS if " tip" in k or " arm" in k or "left half is off" in k}
LATCH = {k: ("latch_F", 1) if "front" in k else ("latch_R", -1) for k in JOBS if "drawer" in k or "change the" in k and "arm" in k}      # a quarter turn by hand opens it
LATCH.update({LEFT_RIM: ("latch_R", -1), RIGHT_RIM: ("latch_F", 1)})
BENCH = {k: _unit("F" if "front" in k else "R") for k in JOBS if "arm on the bench" in k} | {"drive actuators out, the left half is off": "UNIT:robot without its left half", "axle on the bench: mast and bays off": "UNIT:axle with mast and bays", "axle on the bench: change one drive": r"drive_[LR]|drive_ring|ring_shim"}
NOTES = {k: "Both wheels have to come off: the journal's screw is behind the near one, the actuator's ten screws are behind the far one. Robot on a stand, both batteries unplugged. Unplug the actuator, the belt panel's camera and lights. "
            "Glue a new trunnion bearing in with the arm in place, as at the first assembly." for k in JOBS if k.startswith("change the") and k.endswith("arm")} | \
        {k: "Hub, tube and tip housing are bonded to one another: the link is one spare part, the tube alone cannot be changed. "
            "The trunnion bearing sits in the robot's plate, not on the arm: see the job before." for k in BENCH if "arm on" in k} | \
        {k: "Lift the cover just enough to unplug the fan lead, then remove the cover with the fan and disconnect the other leads: pull the plugs of cameras, Ethernet, USB-C and 12 V, take the CAN pairs out of their terminals, unscrew the antennas' plugs. "
            "Lift the antennas' lead with its grommet out of the slot in the housing's wall. Push the two loom grommets out (they are slit) and draw the plugs through the windows one by one, "
            "a string tied to each: it pulls them in again." for k in ("computer out", "change the rubber of the front arm's rest")} | \
        {key: "Isolate both packs and support the robot. Open the opposite drawer latch. Disconnect the leads to the belt panel and, on the left, the relay tray. "
            "Peel the sacrificial light line and carbon tape. Withdraw the socket, then release the feed bonds. Move the entire harness 12 mm towards the mid-plane before taking it out towards the front. "
            "Renew the mounting tape and feed. Inspect polarity, sliding force and insulation per LED_FLEX.md. Cable slack, adhesive separation and rework need a physical trial." for key in (LEFT_RIM, RIGHT_RIM)} | \
        {k: "Isolate both packs and disconnect the leads. The four lug screws per pack are M4 × 12 class 10.9 with 0.8 mm washers on metal. "
            "Inspect the integral plate threads after removal. Inspect the floor, insulation and bonds. Qualify 2.7 N m by preload tests per BATTERY.md. Require 2.90 to 3.80 kN throughout service. Keep the two separate top screws at 0.8 N m."
            for k in JOBS if "battery pack out" in k} | \
        {"drive actuators out, the left half is off": "Before it: both wheels with their hubs, then the left half with all that is on it, the assembly order backwards; pan and front arm stay, the arm swung out. "
            "In the front bay unplug the harness from the Ethernet switch and the servo adapter, and the LiDAR's cable, before the axle moves. Unplug both drives through the windows of the ring. A new drive means new shims: measure both lengths again (assembly step A)."}


for _job, _steps in JOBS.items():
    if any(step[0] == "belt panel" for step in _steps):
        NOTES[_job] = NOTES.get(_job, "") + " " + BELT_UNDO


def units():
    U = {u: f for m in MODULES for u, f in getattr(importlib.import_module(m), "UNITS", [])}
    H, frame = dict(HALVES), re.compile(r"belly_pan|deck").fullmatch
    return U | {n: H[n] for n in ("front bay", "axle with mast and bays")} | {"robot without its left half": lambda n: any(f(n) for f in (H["right half"], H["axle with mast and bays"], frame))}


def match(rx, names, U):
    if rx is None:
        return set()
    f = U[rx[5:]] if rx.startswith("UNIT:") else re.compile(rx).fullmatch
    return {n for n in names if f(n)}


def job(W, steps, U, start=None):
    """-> (screws undone, [problems], [(piece, direction, number of parts)], {key: screws})"""
    left, bad, done, n, keys = set(W.P) if start is None else set(start), [], [], 0, {}
    left |= {q for q in W.P if start is not None and W.own.get(q) and (set(W.J[W.own[q]].info["members"]) <= left or W.sits.get(q) in left)}
    for piece, screws, parts, d, *undo in steps:
        for j in sorted(match(screws, [j for j in W.J if j in left], U)):
            W.J[j].tool_len = max(W.J[j].tool_len, KEY) if not WINDOW(j) else W.J[j].tool_len           # WINDOW: on the bench, with a hex key whose short leg is cut to 18 mm
            ok, o = W.tool(j, left)
            if not ok:
                bad.append(f"{piece}: no straight key to {j}: {o}")
            own = [q for q in (j, j + "_washer") if q in left]
            ok, o = way_out(W, j, left)
            if not ok:
                bad.append(f"{piece}: {j} cannot leave: {o}")
            left -= {*own, j + "_nut", j + "_nwasher"}
            n += 1
            k = f"{ {'SHCS': kernel.SHCS, 'BHCS': kernel.BHCS, 'FHCS': kernel.FHCS}[W.J[j].head][W.J[j].d][2]:g} mm".strip()
            keys[k] = keys.get(k, 0) + 1
        S_ = match(parts, left, U)
        S_ |= {q for q in left if W.own.get(q) and q != W.own[q] and W.own[q] not in left and W.J[W.own[q]].info["members"][-1] in S_}      # inserts, press nuts
        if not S_:
            bad.append(f"{piece}: no part matches {parts}")
            continue
        S_ |= {q for q in left if W.own.get(q) and set(W.J[W.own[q]].info["members"]) <= S_}                 # screws within the piece stay in it
        S_ |= {q for q in left if W.own.get(q) and W.own[q] in S_}
        held = sorted({h for q in S_ for h in W.hold.get(q, ()) if h in left and h not in S_})
        if held:
            bad.append(f"{piece}: still held by {held[:6]}")
        glue = sorted(tuple(sorted(q)) for q in W.bond | W.firm if len(q & S_) == 1 and q <= left)
        if glue and not undo:
            bad.append(f"{piece}: glued or pressed to what stays: {glue[:6]}")
        why = {}
        for e in ([d] if d else AX):
            ok, o = path_free(W, sorted(S_), left, e)
            if ok:
                done.append((piece, e, len(S_)))
                break
            why[str(e)] = o
        else:
            bad.append(f"{piece}: blocked by {why}")
        left -= S_
    return n, bad, done, keys


def main():
    t = time.time()
    parts, joints, links = build(verbose=False)
    parts = [p for p in parts if p.kind != "consumable" or p.name.startswith("drawer_runner")]          # tapes and labels give way; the runners once ran into press nuts unnoticed
    U, out, nbad, last, W = units(), {}, 0, None, None
    only = sys.argv[1:]
    for k, steps in sorted(((k, s) for k, s in JOBS.items() if not only or any(o in k for o in only)), key=lambda q: q[0] in POSED):
        q = POSED.get(k)
        if W is None or q != last:
            W, last = World(*(posed(parts, joints, q) if q else (parts, joints)), links), q
        first = unlatch(W, *LATCH[k]) if k in LATCH else []
        n, bad, done, keys = job(W, steps, U, match(BENCH[k], W.P, U) if k in BENCH else None)
        bad = first + bad
        W = None if first == [] and k in LATCH else W                    # the next job starts with the latch shut
        nbad += len(bad)
        out[k] = dict(screws=n, keys=keys, note=NOTES.get(k, ""), undo={q[0]: q[4] for q in steps if len(q) > 4}, steps=[motion(p, d, q) for p, d, q in done], problems=bad)
        print(f"{k}: {n} screws" + (f" (keys {', '.join(f'{a}: {b}' for a, b in sorted(keys.items()))})" if keys else "") + ", " + (", then ".join(f"{p} ({q} parts) along {d}" for p, d, q in done) if not bad else "NOT POSSIBLE\n   " + "\n   ".join(bad)), flush=True)
    os.makedirs(OUT, exist_ok=True)
    json.dump(dict(commit=commit(), jobs=out), open(os.path.join(OUT, "service.json"), "w"), indent=1)
    print(f"{len(out)} jobs, {nbad} problems, {time.time() - t:.0f} s")
    return nbad


if __name__ == "__main__":
    sys.exit(1 if main() else 0)
