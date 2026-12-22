"""
Fetches the scans the world is built from (all CC0: ambientCG and Poly Haven) into assets/, and writes ASSETS.md. What is needed is read
from the building scripts themselves, so list and scene cannot disagree.

    python3 assets.py          download what is missing, then: python3 prep.py; <bpy python> units.py; python3 shapes.py; python3 ../campus.py;
                               <bpy python> build_scene.py; <bpy python> export_visible.py; python3 check_overlap.py
    python3 assets.py --list   only rewrite ASSETS.md
    python3 assets.py --fronts also fetch the three panoramas of 16k (1.2 GB) from which facades.py measures the house fronts; its result is in
                               the repository (fronts/), so this is needed only to make it again
"""
import glob
import json
import os
import re
import subprocess
import sys
import zipfile
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
A = os.path.join(HERE, "assets")


def needed():
    src = "\n".join(open(p).read() for p in sorted(glob.glob(os.path.join(HERE, "*.py"))) if os.path.basename(p) != "assets.py")
    acg = set(re.findall(r'"acg/(\w+?_[124]K)"', src)) | {f"{n}_2K" for n in re.findall(r'"((?:LeafSet|Foliage)\d+)"', src)} | {f"{n}_2K" for n in re.findall(r"/(PavingStones\d+)_2K/", src)}
    ph = set(re.findall(r'"ph/(\w+?_[124]k)"', src))
    model = {f"{n}_{r or '1k'}" for n, r in re.findall(r'gltf\("(\w+)"(?:, "(\dk)")?\)', src)} | {f"{n}_1k" for n in re.findall(r'(?:add|lean)\("(\w+)", (?:None|\(|")', src)}
    hdri = set(re.findall(r'"hdri", "(\w+?_(?:16|[1248])k)\.hdr"', src)) | set(re.findall(r'=\("(\w+?_8k)", ', src))
    return sorted(acg), sorted(ph), sorted(model), sorted(hdri)


def curl(url, path):
    if os.path.exists(path) and os.path.getsize(path) > 0:
        return path
    os.makedirs(os.path.dirname(path), exist_ok=True)
    subprocess.run(["curl", "-sSL", "--fail", "--retry", "3", "-m", "600", "-o", path + ".part", url], check=True)
    os.replace(path + ".part", path)
    return path


def get_acg(name):
    d = os.path.join(A, "acg", name)
    if os.path.isdir(d):
        return
    z = curl(f"https://ambientcg.com/get?file={name}-JPG.zip", os.path.join(A, "zip", name + ".zip"))
    os.makedirs(d)
    with zipfile.ZipFile(z) as f:
        for n in f.namelist():                               # pictures only, flat names
            b = os.path.basename(n)
            if b.lower().endswith((".jpg", ".png")) and "NormalDX" not in b:
                open(os.path.join(d, b), "wb").write(f.read(n))
    os.remove(z)


def index(name):
    return json.load(open(curl(f"https://api.polyhaven.com/files/{name}", os.path.join(A, "api", name + ".json"))))


def get_ph(key):
    name, res = key.rsplit("_", 1)
    f = index(name)
    for m in ("Diffuse", "nor_gl", "Rough", "Displacement", "AO"):
        if m in f and res in f[m]:
            curl((f[m][res].get("jpg") or f[m][res]["png"])["url"], os.path.join(A, "ph", key, m + ".jpg"))


def get_hdri(key):
    name, res = key.rsplit("_", 1)
    curl(index(name)["hdri"][res]["hdr"]["url"], os.path.join(A, "hdri", key + ".hdr"))


def get_model(key):
    name, res = key.rsplit("_", 1)
    g = index(name)["gltf"][res]["gltf"]
    d = os.path.join(A, "models", key)
    curl(g["url"], os.path.join(d, name + ".gltf"))
    for k, v in g.get("include", {}).items():
        if ".." not in k and not k.startswith("/"):
            curl(v["url"], os.path.join(d, k))


def write():
    acg, ph, model, hdri = needed()
    t = ["# Assets of the demo world", "", "Written by `assets.py`. Everything is CC0 1.0 (public domain dedication): free for any use, no attribution required.",
         "Licence pages: <https://docs.ambientcg.com/license/> and <https://polyhaven.com/license>. The files are not in the repository; `python3 assets.py` fetches them.",
         "Fonts: Poppins on signs (`render/fonts`), Reenie Beanie for handwriting (Google Fonts, fetched by `props_art.py`), both SIL Open Font License 1.1. All other geometry is made by the scripts in this folder.", ""]
    for head, names, url in (("Sky (Poly Haven)", hdri, lambda n: "https://polyhaven.com/a/" + n.rsplit("_", 1)[0]), ("Surfaces (Poly Haven)", ph, lambda n: "https://polyhaven.com/a/" + n.rsplit("_", 1)[0]),
                             ("Surfaces, leaves (ambientCG)", acg, lambda n: "https://ambientcg.com/a/" + n.rsplit("_", 1)[0]), ("Objects (Poly Haven)", model, lambda n: "https://polyhaven.com/a/" + n.rsplit("_", 1)[0])):
        t += [f"## {head}", "", "| asset | page | licence |", "|---|---|---|"] + [f"| {n} | <{url(n)}> | CC0 1.0 |" for n in names] + [""]
    import facades
    t += ["## Panoramas of the house fronts", "", "Sources of `fronts/` (in the repository, 7 MB), fetched only by `assets.py --fronts` and checked by `facades.py`.", "", "| file | address | SHA-256 |", "|---|---|---|"]
    t += [f"| {n}.hdr | <{index(n.rsplit('_', 1)[0])['hdri'][n.rsplit('_', 1)[1]]['hdr']['url']}> | `{h}` |" for n, h in sorted(facades.SHA256.items())] + [""]
    open(os.path.join(HERE, "ASSETS.md"), "w").write("\n".join(t))
    print("ASSETS.md:", len(hdri), "sky,", len(ph) + len(acg), "surfaces,", len(model), "objects")


if __name__ == "__main__":
    if "--list" not in sys.argv:
        acg, ph, model, hdri = needed()
        if "--fronts" not in sys.argv:
            hdri = [n for n in hdri if not n.endswith("_16k")]
        with ThreadPoolExecutor(6) as ex:
            for f, names in ((get_acg, acg), (get_ph, ph), (get_model, model), (get_hdri, hdri)):
                list(ex.map(f, names))
    write()
