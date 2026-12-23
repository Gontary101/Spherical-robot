"""Blind test: mix our pictures with cuts from photographs under neutral names; the key goes into <work>/key.json. See mk3/handoff/blind_test.md"""
import sys, os, json, random, cv2
B, O, E = sys.argv[1:4]          # work folder, picture folder, folder with our pictures and nothing else; "first" as a 4th word: the photographs of the first test
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from crop import view
FIRST = [("cambridge",270),("furstenstein",180),("furstenstein",90),("palermo_sidewalk",0),("palermo_sidewalk",180),("piazza_bologni",180),("stone_alley_03",0),("stone_alley_03",180),("quattro_canti",90),("reading_room",0),("reading_room",180),("small_workshop",180)]
SECOND = [("cambridge",135),("cambridge",315),("dresden_square",180),("furstenstein",225),("german_town_street",45),("palermo_sidewalk",45),("palermo_sidewalk",315),("piazza_bologni",90),("piazza_bologni",315),("quattro_canti",45),("stone_alley_02",0),("stone_alley_03",225),("reading_room",45),("reading_room",225)]
R = FIRST if sys.argv[4:] == ["first"] else SECOND
L = [("photo", f"{n}@{y}", lambda n=n, y=y: view(n, y, -5, 62)) for n, y in R]
for f in sorted(os.listdir(E)):
    if f.endswith((".jpg", ".png")): L.append(("ours", f, lambda f=f: cv2.imread(E + "/" + f)))
random.Random(os.urandom(8)).shuffle(L); key = {}
for i, (k, n, g) in enumerate(L, 1):
    im = g(); s = im.shape; im = cv2.resize(im, (1280, 720), interpolation=cv2.INTER_AREA)
    cv2.imwrite(f"{O}/p{i:02d}.jpg", im, [cv2.IMWRITE_JPEG_QUALITY, 92]); key[f"p{i:02d}"] = [k, n, list(s[:2])]
json.dump(key, open(B + "/key.json", "w"), indent=0)
print(len(L), sorted({tuple(v[2]) for v in key.values() if v[0] == "ours"}))
