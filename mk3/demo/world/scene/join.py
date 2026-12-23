"""Puts the town together again: python3 join.py [folder for the result]   (needs 1.8 GB, nothing but Python 3; half a minute)"""
import glob, hashlib, lzma, os, sys

SHA1 = "633e73a12f1c0dca49629495ea3da5762291a80c"
here = os.path.dirname(os.path.abspath(__file__))
parts = sorted(glob.glob(os.path.join(here, "town_j7.blend.xz.*")))
out = os.path.join(sys.argv[1] if len(sys.argv) > 1 else here, "town_j7.blend")
want = int(open(os.path.join(here, "PARTS")).read())
if len(parts) != want:
    sys.exit(f"{len(parts)} of {want} parts are here: download the whole folder")
h, z = hashlib.sha1(), lzma.LZMADecompressor()
with open(out + ".tmp", "wb") as f:
    for p in parts:
        with open(p, "rb") as g:
            while d := g.read(1 << 22):
                x = z.decompress(d); f.write(x); h.update(x)
if not z.eof or h.hexdigest() != SHA1:
    os.remove(out + ".tmp"); sys.exit("a part is damaged: download it again")
os.replace(out + ".tmp", out); print("complete:", out)
