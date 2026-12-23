"""Blind test: fetch the panoramic photographs (Poly Haven, CC0) into the folder given"""
import json, sys, urllib.request, os, time
from concurrent.futures import ThreadPoolExecutor
H = {"User-Agent": "image-compare-script/1.0"}
N = "german_town_street furstenstein stone_alley stone_alley_02 stone_alley_03 palermo_sidewalk piazza_bologni quattro_canti dresden_square cambridge small_workshop carpentry_shop_01 machine_shop_01 vintage_measuring_lab reading_room combination_room".split()
def one(n):
    try:
        f = json.load(urllib.request.urlopen(urllib.request.Request("https://api.polyhaven.com/files/" + n, headers=H), timeout=30))
        t = f["tonemapped"]; p = sys.argv[1] + "/" + n + ".jpg"
        b = urllib.request.urlopen(urllib.request.Request(t["url"], headers=H), timeout=100).read()
        open(p, "wb").write(b); return n, round(len(b) / 1e6, 1)
    except Exception as e: return n, repr(e)[:90]
with ThreadPoolExecutor(3) as x:
    for r in x.map(one, N): print(*r, flush=True)
