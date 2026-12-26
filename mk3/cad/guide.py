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
from body import CARGO, pack_clamp_note
from base import *
from draw import COLOUR, view
from stamp import commit

W_, H_ = landscape(A4)
INK, GREY, LINE, MARK = HexColor("#1b1f24"), HexColor("#6a727c"), HexColor("#c9ced4"), HexColor("#c2410c")
TX = ParagraphStyle("t", fontName="Helvetica", fontSize=7.6, leading=9.2, textColor=INK)
STAGE = ["The right half", "Drives with mast and bays", "Pan and deck", "The left half closes the frame", "Arm journals", "Power electronics", "Battery packs", "Hub cores", "Drive shafts", "Hemispheres",
         "Belt, lights, console, drawers", "Foam plugs", "Caps"]
SIDED = {*STAGE[4:10], *STAGE[11:]}                                # done on one side after the other
GLUE = re.compile(r"bond|press|compound|adhesive|acryl|epoxy|glue|fit|snap|weld|solder|thread|stretch|clip|tongue|dovetail|hook|magnet|ream", re.I)


def words(n):
    return n.replace("_", " ")


def plain(n):
    """Name without side and number"""
    return re.sub(r"(?<=_)[LRF]+\d*(?=_|$)|\d+(?=_|$)|(?<= )[LRF]$", "", n)


def names(ns):
    """bolt_L0, bolt_L1 ... -> bolt L (2)"""
    c = {}
    for n in ns:
        k = re.sub(r"(?<=[A-Za-z_])\d+(?=(_[LRF])?$)", "", n)
        c.setdefault(k, []).append(n)
    return ", ".join(words(k.rstrip("_")) + f" ({len(v)})" if len(v) > 1 else words(v[0]) for k, v in c.items())


def screw_text(W, j):
    J = W.J[j]
    key = {"SHCS": kernel.SHCS, "BHCS": kernel.BHCS, "FHCS": kernel.FHCS}[J.head][J.d][2]
    T = Q.torque(W, J)
    t = "hand-tight, short end of the key (insert in a print)" if T is None else f"<b>{T:g} N m</b>" + (", thread locker" if T < .9 * kernel.TORQUE[J.grade][J.d] else "")
    if J.name.startswith("pack_m4_"):
        t = pack_clamp_note() + ", thread locker"
    reach = f", reach {J.tool_len:.0f} mm" if J.tool_len > 80 else ""
    return f"M{J.d:g} x {W.P[j].spec['L']:g} {J.head} {J.grade}{' with washer' if J.washer else ''}, key {key:g} mm{reach}, {t}", key


class Unit:
    """Pages of one unit: rows = [dict(names, parts, dirs, screws, links, then)], in the order of assembly."""

    def __init__(self, W, title, moves, before=(), sub=""):
        self.W, self.title, self.sub, self.rows, self.before, self.first = W, title, sub, [], set(before), 1
        there = set(before)
        for e in moves:                                           # in the order of assembly
            if e["how"] == "slide":
                S_, links = set(e["parts"]), {}
                for pair, text in W.text.items():
                    if len(pair & S_) == 1 and pair & there and GLUE.search(text):
                        links.setdefault(text, set()).add(next(iter(pair & there)))
                d = -np.array(e["dir"])
                r = dict(names=[e["what"]], parts=[S_], dirs=[d], screws={}, links=links, then=e.get("first"))
                p = self.rows[-1] if self.rows else None
                kind = bool(p) and set(map(plain, p["names"])) == {plain(e["what"])} and set(p["links"]) == set(links) and p["then"] == r["then"]      # ten equal webs: one step
                if p and (kind or not (p["screws"] or p["links"] or links or p["then"] or r["then"]) and np.allclose(p["dirs"][-1], d) and len(p["names"]) < 8 and len(S_) < 12 and len(p["parts"][-1]) < 12):
                    p["names"].append(e["what"])
                    p["parts"].append(S_)
                    p["dirs"].append(d)
                    for t, y in links.items():
                        p["links"][t] |= y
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
        k = lambda u: (sorted(plain(n) for r in u.rows for n in r["names"]), sorted(plain(n) for r in u.rows for n in r["screws"]))
        return k(self) == k(o)

    def split(self, n):
        """Pages of at most n steps"""
        if len(self.rows) <= n:
            return [self]
        k = -(-len(self.rows) // n)
        cut, out, there = np.linspace(0, len(self.rows), k + 1).round().astype(int), [], set(self.before)
        for i in range(k):
            u = Unit(self.W, f"{self.title} ({i + 1} of {k})", [], there, self.sub if i == 0 else "Grey: already there.")
            u.rows, u.first = self.rows[cut[i]:cut[i + 1]], int(cut[i]) + 1
            there |= {n for r in u.rows for S_ in r["parts"] for n in S_} | {n for r in u.rows for own, _ in r["screws"].values() for n in own}
            u.after = set(there)
            out.append(u)
        return out

    def picture(self, eye):
        W, place, items, marks = self.W, {}, [], []
        boxes = [W.bb[n] for n in self.before]
        for k, r in enumerate(self.rows, self.first):
            for S_, d in zip(r["parts"], r["dirs"]):
                t = self._clear(S_, -d, boxes)
                self._put(S_, -d * t, place, boxes)
                c = np.mean([(W.bb[n][0] + W.bb[n][1]) / 2 for n in S_], 0) if len(S_) > 1 else W.M[next(iter(S_))][0].mean(0)
                marks.append((k, c - d * t, c))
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
    d = np.sum([d for r in u.rows for d in r["dirs"]], 0)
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
    for n, r in enumerate(u.rows, u.first):
        t = f"<b>{names(r['names'])}</b>"
        if r["links"]:
            t += "<br/><font color='#6a727c'>" + "; ".join(f"{x} ({names(sorted(y)[:3])})" for x, y in list(r["links"].items())[:3]) + "</font>"
        if r["then"]:
            t += f"<br/>In two moves: in beside its place, then the last {r['then'][1]:.0f} mm " + ("along the axle" if abs(r["then"][0][1]) > .9 else "towards its seat")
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


def cable_pages(c, no):
    import wiring
    head = ["", "from", "to", "wires", "length", "ends", "", "fuse"]
    st = ParagraphStyle("w", parent=TX, fontSize=6.6, leading=7.8)
    rows = [[Paragraph(str(x), st) for x in (k, a, b, f"{n} x AWG {g}", f"{100 * m:.0f} cm", con, f"{u:g} V, {ip:g} A", fuse)] for k, (a, b, g, n, m, con, u, i, ip, fuse) in enumerate(wiring.W, 1)]
    wide = [16, 150, 190, 58, 40, 168, 62, 102]
    while rows:
        c.setFillColor(INK)
        c.setFont("Helvetica-Bold", 15)
        c.drawString(28, H_ - 34, "Cables")
        c.setFont("Helvetica", 8.5)
        c.setFillColor(GREY)
        c.drawString(28, H_ - 47, "From wiring.py, which checks every wire and fuse. Cables are not in the proof: lay them while the place is still open, before the hub cores go in. Amperes: peak.")
        n = len(rows)
        while True:
            tb = Table([[Paragraph(f"<b>{h}</b>", st) for h in head]] + rows[:n], colWidths=wide)
            tb.setStyle(TableStyle([("VALIGN", (0, 0), (-1, -1), "TOP"), ("LINEBELOW", (0, 0), (-1, -1), .4, LINE), ("TOPPADDING", (0, 0), (-1, -1), 1.2), ("BOTTOMPADDING", (0, 0), (-1, -1), 1.6),
                                    ("LEFTPADDING", (0, 0), (-1, -1), 1), ("RIGHTPADDING", (0, 0), (-1, -1), 4)]))
            h = tb.wrap(800, 2000)[1]
            if h < H_ - 56 - 34:
                break
            n -= 1
        tb.drawOn(c, 28, H_ - 56 - h)
        foot(c, no)
        rows, no = rows[n:], no + 1
    return no


def units_of(W, U):
    assert len(STAGE) == len(Q.STAGES), "a stage has no title"
    pages, small = [], {u for u, _ in Q.bought_together(W)}
    for u, (S_, inner, moves, _) in U.items():
        if u == "robot" or u in small:
            continue
        x = Unit(W, u[0].upper() + u[1:], moves[::-1])
        y = next((p for p in pages if p.same_as(x)), None)
        if y:
            y.sub += f" The same again for the {u}."
        else:
            fast, made = len([n for n in S_ if n in W.own]), [q for q, _ in inner if q not in small]
            x.sub = f"On the bench. {len(S_) - fast} parts and {fast} fasteners." + (f" Made before: {names(made)}." if made else "")
            pages.append(x)
    groups, there, out = [], set(), []
    for e in U["robot"][2][::-1]:                                 # a stage runs until a piece of another stage comes
        s, y = groups[-1][:2] if groups else (0, 0)
        if e["how"] == "slide":
            s = Q.stage(e["what"])
            y = int(-np.sign(round(e["dir"][1], 2))) if STAGE[s] in SIDED else 0
        if not groups or (s, y) != groups[-1][:2]:
            groups.append((s, y, []))
        groups[-1][2].append(e)
    for s, y, g in groups:
        x = Unit(W, STAGE[s], g, there, "Grey: already there." if there else "Start with this unit; the frame is built on it.")
        there, side = x.after, {1: "right", -1: "left"}.get(y, "")
        if out and side and out[-1][1] == s and out[-1][0].same_as(x):
            out[-1][0].sub += f" Then the same on the {side} side."
        else:
            x.title += f", {side} side" if side else ""
            out.append((x, s))
    for k, (x, _) in enumerate(out, 1):
        x.title = f"Robot, step {k} of {len(out)}: {x.title}"
    return [q for x in [*pages, *(x for x, _ in out)] for q in x.split(20)]


def main(mods):
    W, U = Q.prove(mods)
    bad = Q.write(W, U)
    P = list(W.P.values())
    robot = masses(P + list(W.loose))[2]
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
    snap = "; ".join(sorted({" in ".join(words(re.sub(r"\d+", "", n)) for n in sorted(q, key=lambda n: W.P[n].shape.Volume())) + f": {g:g} mm" for q, g in W.snap.items()}))
    text_page(c, "GYRA Mk3: build guide", [
        f"{len(P) - len(fast)} parts, {len(fast)} fasteners and {len(loose)} cables, tapes and labels: {robot['mass']:.1f} kg. {len(pages)} pages of drawings: first the units that one person builds on the bench, then the robot itself.",
        "<b>How the order was found.</b> A program took the finished CAD apart piece by piece: a piece may leave only along a straight line, without touching anything that is still there, "
        "and a screw only if a straight key reaches it. This guide is that list read backwards, so every step is known to be possible. " + ("Everything came apart, with the exceptions below." if not bad else f"<b>{bad} pieces did not come apart yet: the guide is incomplete.</b>"),
        "<b>Reading a page.</b> The numbers are the order of assembly. Each piece is drawn pulled out along the way it goes in; grey parts are already in place. Under a piece: how it is held (glue, fit), then its screws with key and torque.",
        f"<b>Arms at {Q.ARMS[0]:.1f} deg.</b> Put the arms together with the plates at {Q.ARMS[0]:.1f} deg above the horizontal and leave them there until the last stage. Stowed ({S.STOW_DEG:.1f} deg), their tips lie over the mast and the "
        "console and cover the screws. The angle is exactly 120 deg from stowed because the three dowels and nine screws of the actuator repeat every 120 deg; so the same holes line up again.",
        f"<b>Tools.</b> Hex keys " + ", ".join(f"{a:g} mm" + (f" (straight reach {b:.0f} mm)" if b > 80 else "") for a, b in sorted(keys.items())) + "; torque screwdriver 0.2 to 2 N m, torque wrench 2 to 32 N m; soldering iron with tips for heat-set inserts; arbor press or vice for bearings"
        + "".join(f"; {t}" for t in sorted({str(p.spec["tool"]) for p in P if p.spec.get("tool")})) + ".",
        "<b>Torques</b> are those of the screw's grade (nut factor 0.2) in metal. Where the head bears on a plastic part they are lower, so that it is pressed with 30 MPa at most; "
        "plastic creeps, so these screws need thread locker (medium strength, on the metal thread only: it attacks polycarbonate). "
        "<b>Tighten every screw that clamps plastic once more after a week,</b> then look at them at every service. Screws into brass inserts in printed parts: by hand with the short end of the key, no torque wrench.",
        "<b>Taken as given, not proven:</b> bought items of several parts come assembled" + (f"; {len(W.snap)} pairs snap over a few millimetres and must bend for it ({snap})" if W.snap else "") +
        ". How to glue, strap and check the wheel is described in mk3/cad/PRINTING.md, \"Putting it together\".",
        "<b>Not in the proof:</b> cables, tapes and other flexible parts. The cables are listed at the end." + (f" In the CAD: {names(loose)}." if loose else ""),
    ], 1)
    text_page(c, "What the calculations rest on: use and care", [
        f"<b>Do not lift, push or pull the robot by the rim of a wheel or by the printed rim of a side plate</b> (it carries the sign of the crossed-out hand): both give way. A hand's 50 N leave 0.4 mm between them, at about 60 N they rub. "
        "<b>Lifting takes two people and the two slings from the charger's box,</b> 35.7 kg. Robot switched off, emergency stop pressed, arms down in front and behind so that the top is open. At each side plate pull a sling through itself round the "
        "upright spoke in the middle, close under the square tube. One person stands in front, one behind, each with one hand in both slings; lift straight up, not outwards over the wheels. The wheels turn freely then: hands off them. "
        "Take the slings off before the robot is switched on, the arms sweep there. Calculated for 1.5 times the weight with 60 % of it on one sling.",
        "<b>Do not hold on to the rim beside a turning wheel, nor lean on it:</b> it gives way, the gap opens and the rim gets hot. Children keep their hands off while the robot drives. "
        "At rest the gap is 3 mm wide; a hand's 50 N open it to as much as 14 mm, and the rim presses a finger in it with at most 47 N (calculated, not measured).",
        "<b>Something in the gap between wheel and frame</b> (a strap, a branch, a sleeve): switch the robot off before you pull it out. While it stands, the wheel can still press with some 60 N at its edge, driving with more than twice as much. "
        "Then turn the wheel by hand the way that lets go and pull along the gap, not across it. The printed rim gives way and springs back; a segment that is cracked or stays bent is changed with a screwdriver, wheel off.",
        f"<b>Cargo:</b> {CARGO['all']:.0f} kg in the whole robot, of that at most {CARGO['drawer']:g} kg in each belly drawer and {CARGO['bay']:.0f} kg in the rear bay. In a hard landing it weighs 40 to 60 times as much. Line drawers and bay with 8 to 10 mm of closed foam "
        "(EPP) and fill the gaps with it: that saves the cargo, the calculation does not count on it.",
        "<b>Shut drawers:</b> the knob stands across and has snapped in. The two bolts have to be in both side plates: pull at the drawer once.",
        "<b>Battery packs are replaced as a whole.</b> The cells are bonded into both holders and carry each other in a hard landing; no single cell can be changed. The bond is a ring of 2K adhesive, 3 mm high, on the wall of each pocket: "
        "none on the end of a cell, its vent has to stay free. Reject any dented can, loose cell, bond damage or cracked housing. "
        "The four M4 × 12 lug screws bear on metal. Qualify the 2.7 N m setting and verify 3.45 to 4.10 kN throughout service per BATTERY.md before use.",
        "<b>Taking out the drives:</b> deck first, then ring and drives as one piece.",
        "<b>Before an arm's actuator is built in: bench test of its output bearing with 80 N m,</b> the hardest tilting moment that was calculated. The maker states no load for it. Clamp the housing, a steel tube 40 x 40 x 3 across the output, "
        "200 N parallel to the axis at 400 mm, one way and then the other: at 200 mm from the axis the two readings may differ by 4.4 mm at most, and by 1.4 mm with 10 N. Afterwards the output turns by hand without roughness. In full: mk3/cad/README.md.",
        "<b>Drop test of the finished robot, not done yet.</b> The makers of LiDAR, cameras, drives, computer, servo and speaker state no shock that they stand, or none that was found; that they survive a landing is not proven. "
        "First 50 mm, then 100, then 220, without cargo, the body level, wheels on a stone floor, power off. After each height: seam all around, drives turn without noise, LiDAR and both cameras give a picture and still agree with their calibration, "
        "computer starts, no crack at the ends of pan and deck beside their flanges. Stop at the first fault.",
        "<b>Assumed, not known:</b> the maker of the drives (RS04) does not say what their housing is made of; its rear flange is calculated as die-cast aluminium with a yield strength of 140 MPa. "
        "The deck must have 240 MPa after ageing to T6: ask the workshop for the certificate.",
        "<b>After a fall from more than 0.1 m,</b> and whenever something rattles: look at the four corners of each drawer, the lugs and the window of the battery packs, the teeth of the mast's rack, the stops under the mast; "
        "measure the seam between wheels and side plates (3 mm all around). LiDAR and cameras: their makers state no shock that they stand; compare their calibration.",
    ], 2)
    for n, u in enumerate(pages, 3):
        page(c, u, n)
        print(f"page {n}: {u.title}, {len(u.rows)} steps", flush=True)
    last = cable_pages(c, len(pages) + 3)
    c.save()
    print(f"{last - 1} pages -> {os.path.normpath(f)}" + (f"; {bad} pieces stuck" if bad else ""))
    return bad


if __name__ == "__main__":
    sys.exit(1 if main([a for a in sys.argv[1:] if not a.startswith("-")] or MODULES) else 0)
