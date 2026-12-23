"""Does anything in the workshop run into another thing, hover, or stand in the robot's way?     <bpy python> check_workshop.py [out/workshop.blend]

Every pair of objects is tested triangle against triangle and for one hidden in the other; everything must touch something (gap below 1 mm);
nothing but the floor may be nearer than 1.5 m to the place S of the robot. The tests are those of check_overlap.py (needs fcl, so they run in python3).
RESULT PASS / FAIL.
"""
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
S = (60.0, 0.0)                                              # studio.S
FIXED = ("studio_floor", "studio_line", "studio_shell")
FIT = [("studio_floor", "studio_shell"), ("wheel_ready", "wheel_ready_cap")] + [(f"wheel_pallet{i}", f"wheel_pallet_cap{i}") for i in range(2)]      # caps screwed into their wheels, as in the CAD


def export(blend, out):
    import bpy
    import bl
    import export_visible as X
    bpy.ops.wm.open_mainfile(filepath=os.path.abspath(blend), use_scripts=False)
    bpy.context.view_layer.update()
    D, names = {}, []
    for o in bpy.data.collections["studio"].all_objects:
        if o.type != "MESH":
            continue
        M = np.array(o.matrix_basis)
        v, t = bl.arrays(o.data)
        a, b = X.weld(v.astype(float) @ M[:3, :3].T + M[:3, 3], t)
        D[o.name + "|v"], D[o.name + "|f"] = a.astype(np.float64), b.astype(np.int32)
        names.append(o.name)
    np.savez(out, names=np.array(names), dyn=np.array([], str), soft=np.array([], str), **D)


def test(path):
    import check_overlap as K
    names, M, _, _ = K.load(path)
    W = K.World(M)
    names = [n for n in names if n in W.box]
    K.ROOMS, K.GROUNDLIKE = ("studio_shell",), FIXED
    bad, seen, _ = K.overlaps(W, names)
    bad = [q for q in bad if (q[0], q[1].replace("inside ", "")) not in FIT and (q[1].replace("inside ", ""), q[0]) not in FIT]
    print(f"1 overlap   {len(names)} objects, {seen} pairs tested, {len(bad)} overlaps")
    for a, b, k, p, e in bad:
        print(f"    {a} x {b}: {k} triangles at {p}, extent mm {e}")
    q = K.support(W, names, [])
    loose = [(g, n) for g, n in q if g > 1e-3]
    print(f"2 support   {len(q)} things, {len(loose)} with a gap above 1 mm")
    for g, n in loose:
        print(f"    {n}: {1e3 * g:.1f} mm")
    d = sorted((float(np.hypot(M[n][0][:, 0] - S[0], M[n][0][:, 1] - S[1]).min()), n) for n in names if n not in FIXED)
    print(f"3 way       nearest thing to the robot's place: {d[0][1]} at {d[0][0]:.2f} m")
    fail = bool(bad or loose or d[0][0] < 1.5)
    print("RESULT", "FAIL" if fail else "PASS")
    return fail


if __name__ == "__main__":
    if sys.argv[1:2] == ["--test"]:
        sys.exit(test(sys.argv[2]))
    p = os.path.join(HERE, "out", "workshop_check.npz")
    export(sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "out", "workshop.blend"), p)
    env = {k: v for k, v in os.environ.items() if not k.startswith("PYTHON")}
    r = subprocess.run(["python3", os.path.abspath(__file__), "--test", p], env=env).returncode
    os.remove(p)
    sys.exit(r)
