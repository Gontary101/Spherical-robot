"""
Mk3 build assembly. Each module (wheel.py, body.py, arm.py) exports
    build() -> dict(parts=[Part], joints=[Joint], links=[(a, b, how)], cutouts={part name: [solid, ...]})
Cutouts are applied first, then every joint drills its holes and places its fasteners.

    python mk3/cad/assemble.py [module ...]     # default: all; writes mk3/out/{parts,joints,mass_properties}.json
"""
import importlib
import json
import sys
import time

from base import *

MODULES = ("wheel", "body", "arm")
PEM = {3: (6.35, 1.5), 4: (7.87, 2.0), 5: (8.64, 2.0)}          # self-clinching nut: outer diameter, height behind the sheet (product pages of pemnet.com for M4 and M5)
BODIES = ("base", "wheelL", "wheelR", "armF", "armR", "tipF", "tipR", "mast")


def build(mods=MODULES, verbose=True):
    t0 = time.time()
    parts, joints, links, cut = [], [], [], {}
    for m in mods:
        o = importlib.import_module(m).build()
        for p in o["parts"]:
            p.spec.setdefault("sub", m)
            assert p.body in BODIES, (p.name, p.body)
        parts += o["parts"]
        for j in o["joints"]:
            j.sub = m
        joints += o["joints"]
        links += o.get("links", [])
        for k, v in o.get("cutouts", {}).items():
            cut.setdefault(k, []).extend(v)
        if verbose:
            print(f"  {m}: {len(o['parts'])} parts, {len(o['joints'])} joints ({time.time() - t0:.0f} s)", flush=True)
    names = [p.name for p in parts]
    dup = sorted({n for n in names if names.count(n) > 1})
    if dup:
        raise RuntimeError(f"duplicate part names {dup}")
    D = {p.name: p for p in parts}
    for k, v in cut.items():
        if k in D:
            D[k].shape = D[k].shape.cut(*v)
        elif verbose:
            print(f"  (cutout for {k}: that part is not in this build)")
    todo = [j for j in joints if all(m in D for m in j.members)]
    skipped = [j.name for j in joints if j not in todo]
    fast = kernel.apply_joints(D, todo)
    # A purchased fan has wider through holes than the screws' clearance
    # holes in its cover. Measure the stack on solid stock before opening
    # the fan to its own clearance. Preserve the contact under both washers.
    if "comp_fan" in D:
        holes = [j for j in todo if j.members == ["comp_cover", "comp_fan"]]
        if len(holes) != 4 or any(j.info["grip"] != 12.5 for j in holes):
            raise ValueError("unexpected fan fastening stack")
        fan = D["comp_fan"]
        fan.shape = fan.shape.cut(*[cyl(2.15, Vector(*j.seat), Vector(*j.seat)+unit(j.n)*13.) for j in holes])
        for item in fast:
            if item.name in {j.name for j in holes}:
                item.spec["threadlocker"] = None  # lock nuts, no liquid near PC
    for j in todo:                                                  # the kernel draws a press nut only inside the sheet
        if j.end == "pem":
            (D_, h), n = PEM[j.info["d"]], unit(j.n)
            q = Vector(*j.seat) + n * (j.info["grip"] + j.info["engagement"])
            nut = next(f for f in fast if f.name == j.name + "_pem")
            nut.shape = solid(nut.shape.fuse(tube(j.d / 2, D_ / 2, q, q + n * h)).clean())
        if j.washer:                                                # it draws a screw with washer longer by the washer, but names it without
            L = round(j.info["L"] + kernel.WASHER[j.d][2], 3)
            if L not in kernel.LEN[j.head]:
                raise RuntimeError(f"joint {j.name}: {j.head} M{j.d:g} x {L:g} with its washer is no stock length; L counts from under the washer")
            j.info["L"] = next(f for f in fast if f.name == j.name).spec["L"] = int(L)
    sub = {j.name: j.sub for j in todo}
    for f in fast:
        f.spec["sub"] = sub.get(f.spec.get("joint"), "?")
    if verbose and skipped:
        print(f"  {len(skipped)} joints skipped, a member is in a module that was not built: {skipped[:6]} ...")
    return parts + fast, todo, links


def masses(parts):
    mp = {p.name: {**mass_props(p), "group": p.body} for p in parts}
    bodies = {b: combine([mp[p.name] for p in parts if p.body == b]) for b in BODIES if any(p.body == b for p in parts)}
    return mp, bodies, combine(list(mp.values()))


def write(parts, joints, links):
    os.makedirs(OUT, exist_ok=True)
    mp, bodies, robot = masses(parts)
    json.dump(dict(robot=robot, bodies=bodies, parts=mp), open(os.path.join(OUT, "cad_masses.json"), "w"), indent=1)
    json.dump([dict(name=j.name, step=j.step, grade=j.grade, sub=j.sub, **j.info) for j in joints], open(os.path.join(OUT, "joints.json"), "w"), indent=1)
    json.dump([dict(name=p.name, body=p.body, kind=p.kind, mass=round(mp[p.name]["mass"], 5), **p.spec) for p in parts],
              open(os.path.join(OUT, "parts.json"), "w"), indent=1, default=str)
    return bodies, robot


if __name__ == "__main__":
    mods = [a for a in sys.argv[1:] if not a.startswith("-")] or MODULES
    parts, joints, links = build(mods)
    if tuple(mods) == MODULES:
        write(parts, joints, links)
    _, bodies, robot = masses(parts)
    for b, v in bodies.items():
        print(f"  {b:7s} {v['mass']:6.2f} kg  com {[round(c, 1) for c in v['com_mm']]}")
    kinds = {k: sum(p.kind == k for p in parts) for k in ("custom", "cots", "fastener", "consumable")}
    print(f"  TOTAL   {robot['mass']:6.2f} kg  com {[round(c, 1) for c in robot['com_mm']]}  {kinds}  {len(joints)} joints")
