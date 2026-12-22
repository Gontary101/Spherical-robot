"""
Build guide, generated from the proof that the robot can be put together (sequence.py, read backwards) -> mk3/out/build_guide.pdf

    python mk3/cad/guide.py [module ...]            # runs the proof again, writes sequence.json, steps.json and the guide

One page per bench unit, then the robot, stage by stage: pieces are pulled apart along the way they really go in, numbered in the order of assembly;
what is already there is grey. Screws, keys and torques come from the joints of the CAD, glue and fits from its declared links.
"""
import io
import re
import sys

import numpy as np
from reportlab.lib.colors import HexColor
from reportlab.lib.pagesizes import A4, landscape
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.utils import ImageReader
from reportlab.pdfgen.canvas import Canvas
from reportlab.platypus import Paragraph, Table, TableStyle
from PIL import Image

import sequence as Q
from assemble import MODULES, masses
from base import *
from draw import COLOUR, view
from stamp import commit

W_, H_ = landscape(A4)
INK, GREY, LINE, MARK = HexColor("#1b1f24"), HexColor("#6a727c"), HexColor("#c9ced4"), HexColor("#c2410c")
TX = ParagraphStyle("t", fontName="Helvetica", fontSize=7.6, leading=9.2, textColor=INK)
STAGE = ["The right half", "Frame", "Bays and mast", "The left half closes the frame", "Arm journals", "Power electronics", "Battery packs", "Hub cores", "Drive shafts", "Hemispheres",
         "Belt, lights, console, drawers", "Foam plugs", "Caps"]
GLUE = re.compile(r"bond|press|compound|adhesive|acryl|epoxy|glue|fit|snap|weld|solder|thread|stretch|clip|tongue|dovetail|hook|magnet", re.I)


def words(n):
    return n.replace("_", " ")


def names(ns):
    """bolt_L0, bolt_L1 ... -> bolt L (2)"""
    c = {}
    for n in ns:
        k = re.sub(r"(?<=[A-Za-z_])\d+$", "", n)
        c.setdefault(k, []).append(n)
    return ", ".join(words(k.rstrip("_")) + f" ({len(v)})" if len(v) > 1 else words(v[0]) for k, v in c.items())


def screw_text(W, j):
    J = W.J[j]
    key = {"SHCS": kernel.SHCS, "BHCS": kernel.BHCS, "FHCS": kernel.FHCS}[J.head][J.d][2]
    t = "hand-tight, short end of the key (insert in a print)" if J.end == "insert" else f"<b>{kernel.TORQUE[J.grade][J.d]:g} N m</b>"
    reach = f", reach {J.tool_len:.0f} mm" if J.tool_len > 80 else ""
    return f"M{J.d:g} x {J.info.get('L')} {J.head} {J.grade}, key {key:g} mm{reach}, {t}", key


class Unit:
    """One page: rows = [dict(names, parts, dir, screws, links)], in the order of assembly."""

    def __init__(self, W, title, moves, before=(), sub=""):
        self.W, self.title, self.sub, self.rows, self.before = W, title, sub, [], set(before)
        there = set(before)
        for e in moves:                                           # in the order of assembly
            if e["how"] == "slide":
                S_, links = set(e["parts"]), {}
                for pair, text in W.text.items():
                    if len(pair & S_) == 1 and pair & there and GLUE.search(text):
                        links.setdefault(text, set()).add(next(iter(pair & there)))
                d = -np.array(e["dir"])
                r = dict(names=[e["what"]], parts=[S_], dir=d, screws={}, links=links)
                p = self.rows[-1] if self.rows else None
                if p and not p["screws"] and not p["links"] and not links and np.allclose(p["dir"], d) and len(p["names"]) < 8 and len(S_) < 12 and len(p["parts"][-1]) < 12:
                    p["names"].append(e["what"])
                    p["parts"].append(S_)
                else:
                    self.rows.append(r)
                there |= S_
            else:
                own = {n for n in (e["what"], e["what"] + "_washer", e["what"] + "_nut", e["what"] + "_nwasher") if n in W.P}
                self.rows[-1]["screws"].setdefault(e["what"], (own, np.array(e["dir"])))
                there |= own
        self.after = there

    def same_as(self, o):
        """The mirrored or repeated unit needs no page of its own."""
        plain = lambda n: re.sub(r"(?<=_)[LRF]+\d*(?=_|$)|\d+$", "", n)
        k = lambda u: [(sorted(map(plain, r["names"])), len(r["screws"])) for r in u.rows]
        return sorted(map(str, k(self))) == sorted(map(str, k(o)))

    def picture(self, eye):
        W, place, items, marks = self.W, {}, [], []
        boxes = [W.bb[n] for n in self.before]
        for k, r in enumerate(self.rows, 1):
            for S_ in r["parts"]:
                t = self._clear(S_, -r["dir"], boxes)
                self._put(S_, -r["dir"] * t, place, boxes)
                c = np.mean([(W.bb[n][0] + W.bb[n][1]) / 2 for n in S_], 0) if len(S_) > 1 else W.M[next(iter(S_))][0].mean(0)
                marks.append((k, c - r["dir"] * t, c))
            for own, d in r["screws"].values():
                self._put(own, d * self._clear(own, d, boxes, 6.0), place, boxes)
        for n in self.before:
            items.append((*W.M[n], None))
        for n, o in place.items():
            items.append((W.M[n][0] + o, W.M[n][1], COLOUR.get(W.P[n].render, (.6, .62, .66))))
        focus = np.concatenate([W.M[n][0][:: max(1, len(W.M[n][0]) // 400)] + o for n, o in place.items()])
        im, at = view(items, eye, focus=focus)
        return im, [(k, at(a)[0], at(b)[0]) for k, a, b in marks]

    def _clear(self, S_, d, boxes, gap=14.0):
        """Shortest way along d that takes the box of S_ out of all boxes that are in place."""
        lo, hi = np.min([self.W.bb[n][0] for n in S_], 0), np.max([self.W.bb[n][1] for n in S_], 0)
        iv = []
        for a, b in boxes:
            t0, t1 = -1e9, 1e9
            for i in range(3):
                if abs(d[i]) < 1e-6:
                    if hi[i] <= a[i] + .3 or lo[i] >= b[i] - .3:
                        t0, t1 = 1, 0
                else:
                    u, v = sorted(((a[i] - hi[i]) / d[i], (b[i] - lo[i]) / d[i]))
                    t0, t1 = max(t0, u), min(t1, v)
            if t1 > t0 and t1 > 0:
                iv.append((t0, t1))
        t = 0.0
        for a, b in sorted(iv):
            if a <= t + gap:
                t = max(t, b + gap)
        return t

    def _put(self, S_, o, place, boxes):
        for n in S_:
            place[n] = o
            boxes.append((self.W.bb[n][0] + o, self.W.bb[n][1] + o))


def spread(P, d, box_, n=200):
    """Pushes number tags apart until they do not overlap."""
    P = np.array(P, float)
    for _ in range(n):
        for i in range(len(P)):
            v = P[i] - P
            r = np.hypot(*v.T)
            m = (r < d) & (np.arange(len(P)) != i)
            if m.any():
                w = np.where(r[m, None] > 1e-6, v[m] / np.maximum(r[m, None], 1e-6), [[.7, .7]])
                P[i] += (w * (d - r[m, None])).sum(0) * .3
        P = np.clip(P, (d / 2, d / 2), np.array(box_) - d / 2)
    return P


def page(c, u, no, note=""):
    c.setFillColor(INK)
    c.setFont("Helvetica-Bold", 15)
    c.drawString(28, H_ - 34, u.title)
    c.setFont("Helvetica", 8.5)
    c.setFillColor(GREY)
    c.drawString(28, H_ - 47, u.sub)
    c.setStrokeColor(LINE)
    c.line(28, H_ - 54, W_ - 28, H_ - 54)
    d = np.sum([r["dir"] * len(r["names"]) for r in u.rows], 0)
    side = -1 if d[1] > .1 else 1                                 # look at the side from which the pieces come
    im, marks = u.picture((.75, side * 1.0, .62))
    pw, ph = 500.0, 360.0
    x0, y0 = 24.0, 60.0 + (H_ - 54 - 60 - ph) / 2 - 8
    c.drawImage(ImageReader(Image.fromarray(im)), x0, y0, pw, ph)
    k = pw / im.shape[1]
    first, seen = [], set()
    for m in marks:
        if m[0] not in seen:
            seen.add(m[0])
            first.append(m)
    P = spread([m[1] for m in first], 15 / k, (im.shape[1], im.shape[0]))
    X = lambda q: (x0 + q[0] * k, y0 + ph - q[1] * k)
    c.setLineWidth(.5)
    for (n, a, b), p in zip(first, P):
        c.setStrokeColor(MARK)
        c.line(*X(p), *X(a))
        c.setFillColor(HexColor("#ffffff"))
        c.circle(*X(p), 6.6, fill=1)
        c.setFillColor(MARK)
        c.setFont("Helvetica-Bold", 7.6)
        c.drawCentredString(X(p)[0], X(p)[1] - 2.7, str(n))
    rows, keys = [], {}
    for n, r in enumerate(u.rows, 1):
        t = f"<b>{names(r['names'])}</b>"
        if r["links"]:
            t += "<br/><font color='#6a727c'>" + "; ".join(f"{x} ({names(sorted(y)[:3])})" for x, y in list(r["links"].items())[:3]) + "</font>"
        g = {}
        for j in r["screws"]:
            s, key = screw_text(u.W, j)
            g[s] = g.get(s, 0) + 1
            keys[key] = max(keys.get(key, 0), u.W.J[j].tool_len)
        if g:
            t += "".join(f"<br/>{m} x {s}" for s, m in g.items())
        rows.append([Paragraph(f"<b>{n}</b>", TX), Paragraph(t, TX)])
    size, tw = 7.6, W_ - 28 - (x0 + pw + 12)
    while True:
        tb = Table(rows, colWidths=[18, tw - 18])
        tb.setStyle(TableStyle([("VALIGN", (0, 0), (-1, -1), "TOP"), ("LINEBELOW", (0, 0), (-1, -1), .4, LINE), ("TOPPADDING", (0, 0), (-1, -1), 1.8), ("BOTTOMPADDING", (0, 0), (-1, -1), 2.2),
                                ("LEFTPADDING", (0, 0), (-1, -1), 1), ("RIGHTPADDING", (0, 0), (-1, -1), 1)]))
        _, h = tb.wrap(tw, 2000)
        if h < H_ - 54 - 44 or size < 4.5:
            break
        size *= .94
        st = ParagraphStyle("s", parent=TX, fontSize=size, leading=size * 1.2)
        rows = [[Paragraph(p.text, st) for p in r] for r in rows]
    tb.drawOn(c, x0 + pw + 12, H_ - 60 - h)
    c.setFont("Helvetica", 7.5)
    c.setFillColor(GREY)
    kt = "Hex keys: " + ", ".join(f"{a:g} mm" + (f" ({b:.0f} mm long)" if b > 80 else "") for a, b in sorted(keys.items())) if keys else "No screws"
    c.drawString(28, 34, kt + ("   |   " + note if note else ""))
    foot(c, no)


def foot(c, no):
    c.setFont("Helvetica", 7)
    c.setFillColor(GREY)
    c.drawString(28, 20, f"GYRA Mk3 build guide, generated from the CAD at {commit()}")
    c.drawRightString(W_ - 28, 20, str(no))
    c.showPage()


def text_page(c, title, paras, no):
    c.setFillColor(INK)
    c.setFont("Helvetica-Bold", 20)
    c.drawString(28, H_ - 44, title)
    y, st = H_ - 62, ParagraphStyle("b", fontName="Helvetica", fontSize=9.6, leading=13, textColor=INK)
    for p in paras:
        q = Paragraph(p, st)
        _, h = q.wrap(W_ - 200, 1000)
        q.drawOn(c, 28, y - h)
        y -= h + 7
    foot(c, no)


def units_of(W, U):
    pages = []
    small = {u for u, _ in Q.bought_together(W)}
    for u, (S_, inner, moves, _) in U.items():
        if u == "robot" or u in small:
            continue
        x = Unit(W, u[0].upper() + u[1:], moves[::-1])
        y = next((p for p in pages if p.same_as(x)), None)
        if y:
            y.sub = y.sub.replace("On the bench.", "On the bench.") + f" The same again for the {u}."
        else:
            fast = len([n for n in S_ if n in W.own])
            x.sub = f"On the bench. {len(S_) - fast} parts and {fast} fasteners." + (f" Made before: {names(q for q, _ in inner if q not in small)}." if any(q not in small for q, _ in inner) else "")
            pages.append(x)
    moves, there, k = U["robot"][2][::-1], set(), 0
    groups = []
    for e in moves:                                               # a stage runs until a piece of another stage comes
        s = Q.stage(e["what"]) if e["how"] == "slide" else groups[-1][0]
        y = -np.sign(round(e["dir"][1], 2)) if s in (4, 5, 6, 7, 8, 9, 11, 12) and e["how"] == "slide" else groups[-1][1] if groups and e["how"] == "screw" else 0
        if not groups or (s, y) != groups[-1][:2]:
            groups.append((s, y, []))
        groups[-1][2].append(e)
    for s, y, g in groups:
        side = {1: ", right side", -1: ", left side"}.get(int(y), "")
        x = Unit(W, f"Robot, stage {s + 1}: {STAGE[s]}{side}", g, there)
        there = x.after
        if len(x.rows) > 24:                                      # too many for one page
            cut_, b = len(g), x
            n = -(-len(x.rows) // 20)
            seen, parts_, cur, lim = 0, [], [], -(-len(x.rows) // n)
            for e in g:
                if e["how"] == "slide":
                    seen += 1
                    if seen > lim * 1.6 and cur:
                        parts_.append(cur)
                        cur, seen = [], 1
                cur.append(e)
            parts_.append(cur)
            b4 = set(x.before)
            for i, q in enumerate(parts_, 1):
                z = Unit(W, f"{x.title} ({i} of {len(parts_)})", q, b4)
                z.sub, b4 = "Grey: already there.", z.after
                pages.append(z)
        else:
            x.sub = "Grey: already there." if x.before else "Start with this unit; the frame is built on it."
            pages.append(x)
    return pages


def main(mods):
    W, U = Q.prove(mods)
    bad = Q.write(W, U)
    P = list(W.P.values())
    robot = masses(P)[2]
    pages = units_of(W, U)
    f = os.path.join(OUT, "build_guide.pdf")
    c = Canvas(f, pagesize=(W_, H_))
    c.setTitle("GYRA Mk3 build guide")
    fast = [n for n in W.P if n in W.own]
    keys = {}
    for j in W.J.values():
        k = {"SHCS": kernel.SHCS, "BHCS": kernel.BHCS, "FHCS": kernel.FHCS}[j.head][j.d][2]
        keys[k] = max(keys.get(k, 0), j.tool_len)
    loose = sorted(p.name for p in W.loose)
    text_page(c, "GYRA Mk3: build guide", [
        f"{len(P) - len(fast)} parts and {len(fast)} fasteners, {robot['mass']:.1f} kg. {len(pages)} pages of drawings: first the units that one person builds on the bench, then the robot in {len(STAGE)} stages.",
        "<b>How the order was found.</b> A program took the finished CAD apart piece by piece: a piece may leave only along a straight line, without touching anything that is still there, "
        "and a screw only if a straight key reaches it. This guide is that list read backwards, so every step is known to be possible. " + ("Everything came apart." if not bad else f"<b>{bad} pieces did not come apart yet: the guide is incomplete.</b>"),
        "<b>Reading a page.</b> The numbers are the order of assembly. Each piece is drawn pulled out along the way it goes in; grey parts are already in place. Under a piece: how it is held (glue, fit), then its screws with key and torque.",
        f"<b>Arms at {Q.ARMS[0]:.1f} deg.</b> Put the arms together with the plates at {Q.ARMS[0]:.1f} deg above the horizontal and leave them there until the last stage. Stowed ({S.STOW_DEG:.1f} deg), their tips lie over the mast and the "
        "console and cover the screws. The angle is exactly 120 deg from stowed because the three dowels and nine screws of the actuator repeat every 120 deg; so the same holes line up again.",
        f"<b>Tools.</b> Hex keys " + ", ".join(f"{a:g} mm" + (f" (straight reach {b:.0f} mm)" if b > 80 else "") for a, b in sorted(keys.items())) + "; torque wrench 1 to 32 N m; soldering iron with tips for heat-set inserts; arbor press or vice for bearings.",
        "<b>Torques</b> are those of the screw's grade (nut factor 0.2) in metal. Screws into brass inserts in printed parts: by hand with the short end of the key, no torque wrench.",
        "<b>Not in the proof:</b> cables, tapes and other flexible parts. They follow the wiring table (wiring.py)." + (f" In the CAD: {names(loose)}." if loose else ""),
    ], 1)
    for n, u in enumerate(pages, 2):
        page(c, u, n)
        print(f"page {n}: {u.title}, {len(u.rows)} steps", flush=True)
    c.save()
    print(f"{len(pages) + 1} pages -> {os.path.normpath(f)}" + (f"; {bad} pieces stuck" if bad else ""))
    return bad


if __name__ == "__main__":
    sys.exit(1 if main([a for a in sys.argv[1:] if not a.startswith("-")] or MODULES) else 0)
