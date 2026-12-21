"""
Manufacturing release -> mk3/release/
    gyra_mk3.step              whole robot, every part named and coloured
    parts/<name>.step          each made part;  dxf/<name>.dxf  every laser / waterjet plate;  stl/<name>.stl  every printed part
    drawings.pdf               one A3 sheet per made part: views, material, process, mass, quantity, hole table

    python mk3/cad/release.py [--no-step]
"""
import re
import sys

import matplotlib

matplotlib.use("Agg")
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402

from assemble import build  # noqa: E402
from base import *  # noqa: E402

REL = os.path.join(HERE, "..", "release")


def mk2_exporter():
    """The drawing code of Mk2 (hidden-line views, hole tables) works on any Part; its module-level imports are Mk2's own."""
    import types
    fake = {"assemble": types.SimpleNamespace(OUT=REL, build_all=None), "bom": types.SimpleNamespace(base_name=None), "lib": kernel}
    keep = {k: sys.modules.get(k) for k in fake}
    sys.modules.update(fake)
    try:
        return _load_exporter()
    finally:
        for k, v in keep.items():
            if v is None and k != "lib":
                sys.modules.pop(k, None)
            elif v is not None:
                sys.modules[k] = v


def _load_exporter():
    import importlib.util
    sp = importlib.util.spec_from_file_location("mk2_export", os.path.join(ROOT, "cad", "build", "export.py"))
    m = importlib.util.module_from_spec(sp)
    sp.loader.exec_module(m)
    return m


def stem(n):
    return re.sub(r"(_(L|R|F|FL|FR|RL|RR|\d+))+$", "", n)


def main():
    X = mk2_exporter()
    X.REL = REL
    os.environ["GYRA_SINGLE_PDF"] = "0"
    for d in ("parts", "stl", "dxf"):
        os.makedirs(os.path.join(REL, d), exist_ok=True)
    parts, joints, _ = build(verbose=False)
    if "--no-step" not in sys.argv:
        from mesh import LOOK
        asm = cq.Assembly(name="GYRA_Mk3")
        for p in parts:
            c = LOOK.get(p.render, ((.6, .6, .6, 1),))[0]
            asm.add(p.shape, name=p.name, color=cq.Color(*c[:3], max(c[3], .3)))
        asm.save(os.path.join(REL, "gyra_mk3.step"), exportType="STEP")
    holes = X.hole_features([dict(name=j.name, **j.info) for j in joints])
    G = {}
    for p in parts:
        if p.kind == "custom":
            G.setdefault(stem(p.name), []).append(p)
    n = dict(step=0, dxf=0, stl=0)
    with PdfPages(os.path.join(REL, "drawings.pdf")) as pdf:
        for name, ps in sorted(G.items()):
            # copies that are not the same solid (handed, or drilled differently) get their own drawing
            sets = []
            for p in ps:
                k = (round(p.shape.Volume(), 0), round(p.shape.Area(), 0))
                for s in sets:
                    if abs(s[0][0] - k[0]) < 2 and abs(s[0][1] - k[1]) < 2:
                        s[1].append(p)
                        break
                else:
                    sets.append((k, [p]))
            for i, (_, q) in enumerate(sets):
                nm, p = name + (f"_{'ABCDEF'[i]}" if len(sets) > 1 else ""), q[0]
                pr = str(p.spec.get("process", "")).lower()
                cq.exporters.export(cq.Workplane(obj=p.shape), os.path.join(REL, "parts", nm + ".step"))
                n["step"] += 1
                if any(w in pr for w in ("print", "sls", "mjf", "fdm")):
                    p.shape.exportStl(os.path.join(REL, "stl", nm + ".stl"), tolerance=.05, angularTolerance=.1)
                    n["stl"] += 1
                if any(w in pr for w in ("laser", "waterjet")):
                    try:
                        X.plate_dxf(p, os.path.join(REL, "dxf", nm + ".dxf"))
                        n["dxf"] += 1
                    except Exception as e:
                        print("  no dxf for", nm, e)
                X.drawing_sheet(pdf, nm, p, len(q), holes)
    print(f"{n['step']} drawings and STEP files, {n['dxf']} DXF, {n['stl']} STL -> {REL}")


if __name__ == "__main__":
    main()
