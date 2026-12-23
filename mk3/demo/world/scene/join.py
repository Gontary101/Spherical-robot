"""Puts the town together again: python3 join.py [folder for the result]   (needs 3.8 GB while it works, 2.0 GB after; nothing but Python 3; about a minute)
The parts town_j7 are the town before its last corrections, town_j8 is what changed: a list of pieces to copy from it, and the new bytes between them."""
import array, glob, hashlib, lzma, os, sys

SHA1 = "5b304bad76e7aa3b4e5448131c4190e0e158dc34"
here = os.path.dirname(os.path.abspath(__file__))
out = os.path.join(sys.argv[1] if len(sys.argv) > 1 else here, "town_j8.blend")


def parts(name, want):
    p = sorted(glob.glob(os.path.join(here, name + ".xz.*")))
    if len(p) != want:
        sys.exit(f"{name}: {len(p)} of {want} parts are here: download the whole folder")
    return p


def stream(files):
    z = lzma.LZMADecompressor()
    for p in files:
        with open(p, "rb") as g:
            while d := g.read(1 << 22):
                yield z.decompress(d)
    if not z.eof:
        raise EOFError


class Reader:
    def __init__(self, files):
        self.s, self.b = stream(files), b""

    def take(self, n):
        while n:
            if not self.b:
                self.b = memoryview(next(self.s))
            d, self.b = self.b[:n], self.b[n:]; n -= len(d)
            yield d


n = [int(q) for q in open(os.path.join(here, "PARTS")).read().split()]
old, new, tmp = parts("town_j7.blend", n[0]), parts("town_j8.new", n[1]), [out + ".old", out + ".tmp"]
table = array.array("q", lzma.open(os.path.join(here, "town_j8.pieces.xz")).read())
if sys.byteorder == "big":
    table.byteswap()
h, k = hashlib.sha1(), len(table) // 3
try:
    with open(tmp[0], "wb") as f:
        for d in stream(old):
            f.write(d)
    r = Reader(new)
    with open(tmp[0], "rb") as a, open(tmp[1], "wb") as f:
        for fresh, place, length in zip(table[:k], table[k:2 * k], table[2 * k:]):   # so many new bytes, then so many from this place
            for d in r.take(fresh):
                f.write(d); h.update(d)
            a.seek(place)
            while length:
                d = a.read(min(length, 1 << 22)); length -= len(d)
                if not d:
                    raise EOFError
                f.write(d); h.update(d)
    good = h.hexdigest() == SHA1
except (EOFError, StopIteration, lzma.LZMAError):
    good = False
if good:
    os.replace(tmp[1], out)
for p in tmp:
    if os.path.exists(p):
        os.remove(p)
sys.exit(None if good and not print("complete:", out) else "a part is damaged: download it again")
