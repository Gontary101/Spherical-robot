"""Printed and written matter of the demo world: notices, posters, labels, stickers, menus, covers. All names, firms, titles and numbers are
invented. Writes assets/derived/print.png (RGBA atlas) + print.json {name: [u0, u1, v0, v1, width m, height m]}, and lobby_floor.png, the
history of the lobby's floor (props.floor_map has the legend).

    python3 props_art.py            (system python with PIL, scipy; fetches one handwriting font, SIL Open Font License)
"""
import json
import math
import os
import subprocess

import numpy as np
from PIL import Image, ImageChops, ImageDraw, ImageFilter, ImageFont
from scipy import ndimage as nd

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "assets", "derived")
FONTS = os.path.join(HERE, "..", "..", "..", "render", "fonts")
HAND = os.path.join(HERE, "assets", "fonts", "ReenieBeanie.ttf")
INK, PAPER = (34, 32, 31), (240, 237, 228)


def font(f, z):
    if f == "Hand":
        if not os.path.exists(HAND):
            os.makedirs(os.path.dirname(HAND), exist_ok=True)
            subprocess.run(["curl", "-sSL", "--fail", "-m", "120", "-o", HAND, "https://raw.githubusercontent.com/google/fonts/main/ofl/reeniebeanie/ReenieBeanie.ttf"], check=True)
        return ImageFont.truetype(HAND, max(6, int(z)))
    return ImageFont.truetype(os.path.join(FONTS, f"Poppins-{f}.ttf"), max(6, int(z)))


class Sheet:
    """A piece of paper in millimetres; k pixels per mm (drawn at twice that)."""

    def __init__(self, w, h, k, bg=PAPER, seed=0):
        self.w, self.h, self.k = w, h, k
        self.s = 2 * k
        self.im = Image.new("RGBA", (int(w * self.s), int(h * self.s)), (*bg, 255) if len(bg) == 3 else bg)
        self.d = ImageDraw.Draw(self.im)
        self.r = np.random.default_rng(seed)

    def text(self, x, y, t, z, f="Medium", c=INK, a="lt", rot=0.0, fit=None):
        z = z * self.s
        g = font(f, z)
        while fit and max(self.d.textlength(q, font=g) for q in t.split("\n")) > fit * self.s:
            z *= 0.96
            g = font(f, z)
        for i, q in enumerate(t.split("\n")):
            p = (x * self.s, y * self.s + i * z * 1.22)
            if rot:
                m = Image.new("RGBA", self.im.size, (0, 0, 0, 0))
                ImageDraw.Draw(m).text(p, q, font=g, fill=c, anchor=a)
                self.im.alpha_composite(m.rotate(rot, center=p, resample=Image.BICUBIC))
                self.d = ImageDraw.Draw(self.im)
            else:
                self.d.text(p, q, font=g, fill=c, anchor=a)

    def rect(self, x0, y0, x1, y1, c=None, line=None, w=0.4, r=0.0):
        self.d.rounded_rectangle([v * self.s for v in (x0, y0, x1, y1)], r * self.s, fill=c, outline=line, width=max(1, int(w * self.s)))

    def disc(self, x, y, r, c=None, line=None, w=0.4):
        self.d.ellipse([v * self.s for v in (x - r, y - r, x + r, y + r)], fill=c, outline=line, width=max(1, int(w * self.s)))

    def line(self, P, c=INK, w=0.4):
        self.d.line([(x * self.s, y * self.s) for x, y in P], fill=c, width=max(1, int(w * self.s)), joint="curve")

    def poly(self, P, c):
        self.d.polygon([(x * self.s, y * self.s) for x, y in P], fill=c)

    def lines(self, x0, x1, y0, y1, dy=2.6, c=(70, 67, 64), w=1.0):
        """Small print: words as strokes, too small to read from anywhere."""
        y = y0
        while y < y1 - 1e-6:
            x, end = x0, x1 - (0 if self.r.random() > 0.2 else self.r.uniform(0.1, 0.6) * (x1 - x0))
            while x < end - 1:
                e = min(end, x + self.r.uniform(1.5, 8.0) * w)
                self.line([(x, y), (e, y)], c, 0.72 * w)
                x = e + 0.9 * w
            y += dy

    def bars(self, x0, x1, y0, y1, c=INK):
        x = x0
        while x < x1:
            q = float(self.r.choice([0.33, 0.33, 0.66, 1.0]))
            self.rect(x, y0, min(x1, x + q), y1, c)
            x += q + float(self.r.choice([0.33, 0.66, 0.66, 1.0]))

    def done(self, fold=(), grain=0.012, stain=0.0, fade=0.0):
        """Down to size; folds, slight unevenness, a stain, bleaching."""
        im = self.im.resize((int(self.w * self.k), int(self.h * self.k)), Image.LANCZOS)
        a = np.asarray(im).astype(np.float32) / 255
        h, w = a.shape[:2]
        c = a[..., :3]
        m = nd.gaussian_filter(self.r.normal(0, 1, (h, w)), max(2, 3.0 * self.k))
        c = c * (1 + grain * (m / m.std())[..., None])
        if fade:
            c = c * (1 - fade) + fade * (0.35 * c.mean(-1, keepdims=True) + 0.62)
        for ax, p in fold:
            q = np.abs(np.arange((h, w)[ax]) / (h, w)[ax] - p) * (self.h, self.w)[ax]
            g = np.exp(-(q / 0.35) ** 2) * 0.16 + np.exp(-(q / 6.0) ** 2) * 0.035 * np.sign(np.arange((h, w)[ax]) / (h, w)[ax] - p)
            c = c * (1 - (g[:, None, None] if ax == 0 else g[None, :, None]))
        if stain:
            y, x = np.mgrid[0:h, 0:w] / self.k
            x0, y0, r0 = self.r.uniform(0.2, 0.8) * self.w, self.r.uniform(0.2, 0.8) * self.h, 0.16 * self.w
            q = np.hypot(x - x0, y - y0) + 1.2 * (m / m.std())
            c = c * (1 - stain * (np.exp(-((q - r0) / 0.8) ** 2) + 0.25 * (q < r0))[..., None] * np.array([0.25, 0.5, 0.9]))
        a[..., :3] = np.clip(c, 0, 1)
        return Image.fromarray((a * 255).astype(np.uint8))


def ragged(im, seed, share=0.5, size=6.0, scratch=0):
    """What is left of a sticker that weather and finger nails have worked on: alpha with torn edges and scratches, white core at the tear."""
    r = np.random.default_rng(seed)
    a = np.asarray(im).astype(np.float32) / 255
    h, w = a.shape[:2]
    q = sum(nd.gaussian_filter(r.normal(0, 1, (h, w)), size * s) * s * size for s in (0.25, 0.6, 1.6, 4.0))
    side = np.array([r.uniform(-1, 1), r.uniform(-1, 1)])
    y, x = np.mgrid[-1:1:h * 1j, -1:1:w * 1j]
    q = q / q.std() + 1.7 * (side[0] * x + side[1] * y)
    for _ in range(scratch):
        t, p = r.uniform(-0.6, 0.6) + r.choice([0, 1.2]), r.uniform(-1.0, 1.0, 2)
        d = np.abs((x - p[0]) * math.sin(t) - (y - p[1]) * math.cos(t)) * min(h, w) / 2
        ln = np.abs((x - p[0]) * math.cos(t) + (y - p[1]) * math.sin(t))
        q += 6.0 * np.exp(-(d / r.uniform(1.0, 2.6)) ** 2) * (ln < r.uniform(0.3, 1.1))
    lim = np.quantile(q, share)
    keep = np.clip((lim - q) / 0.06, 0, 1)
    core = np.clip((lim + 0.35 - q) / 0.05, 0, 1)              # paper that stayed when the print came off
    c = a[..., :3] * keep[..., None] + (1 - keep[..., None]) * np.array([0.80, 0.78, 0.73])
    al = a[..., 3] * core * np.where(keep > 0.5, 1.0, 0.80)
    return Image.fromarray((np.clip(np.dstack([c, al]), 0, 1) * 255).astype(np.uint8))


# ------------------------------------------------------------------ the pieces
def pieces():
    P = {}
    # --- notice board and desk
    s = Sheet(210, 297, 1.5, (243, 241, 235), 1)
    s.rect(0, 0, 210, 52, (28, 74, 82))
    s.text(16, 14, "Öffnungszeiten", 21, "SemiBold", (245, 243, 236))
    for i, (a, b) in enumerate((("Montag", "geschlossen"), ("Dienstag", "10 – 18 Uhr"), ("Mittwoch", "10 – 18 Uhr"), ("Donnerstag", "10 – 20 Uhr"), ("Freitag", "10 – 18 Uhr"), ("Samstag", "10 – 14 Uhr"))):
        s.text(18, 72 + i * 21, a, 11.5, "Medium")
        s.text(192, 72 + i * 21, b, 11.5, "Regular", a="rt")
        s.line([(18, 88 + i * 21), (192, 88 + i * 21)], (170, 165, 158), 0.3)
    s.text(18, 214, "Rückgabe außerhalb der Zeiten\ndurch die Klappe am Hof.", 9.5, "Regular")
    s.text(18, 262, "Stadtbibliothek am Markt", 9, "SemiBold", (28, 74, 82))
    P["hours"] = s.done(fade=0.05)
    s = Sheet(210, 297, 1.5, (247, 246, 242), 2)
    s.text(105, 16, "KATZE", 36, "Bold", a="mt")
    s.text(105, 56, "ENTLAUFEN", 24, "Bold", a="mt")
    s.rect(35, 88, 175, 182, (150, 146, 138))
    s.d.ellipse([v * s.s for v in (78, 118, 142, 184)], fill=(58, 55, 52))
    s.disc(105, 120, 23, (66, 62, 58))
    s.poly([(84, 112), (87, 90), (100, 101)], (66, 62, 58))
    s.poly([(126, 112), (123, 90), (110, 101)], (66, 62, 58))
    for x in (97, 113):
        s.disc(x, 117, 3.6, (196, 190, 120))
        s.disc(x, 117, 1.4, (10, 10, 10))
    s.poly([(103, 126), (107, 126), (105, 129)], (190, 150, 145))
    s.text(20, 192, "Graue Kätzin, hört auf Mila. Seit Sonntag\nim Viertel hinter dem Markt. Scheu.\nBitte in Garagen und Kellern nachsehen!", 9, "Regular")
    for i in range(9):
        x = 210 * i / 9
        s.line([(x, 244), (x, 297)], (170, 170, 170), 0.3)
        s.text(x + 11.6, 270, "Mila  0000 5512", 6.3, "Medium", a="mm", rot=90)
    im = s.done(fold=((0, 0.5),))
    a = np.asarray(im).copy()
    for i in (2, 3, 6):
        a[int(246 * 1.5):, int(210 * i / 9 * 1.5) + 1:int(210 * (i + 1) / 9 * 1.5), 3] = 0
    P["cat"] = Image.fromarray(a)
    s = Sheet(148, 210, 1.6, (238, 197, 78), 3)
    s.text(12, 14, "Flohmarkt", 25, "Bold", (120, 28, 24))
    s.text(12, 50, "am Schulhof", 16, "SemiBold", (120, 28, 24))
    for i, (x, y, w, h, c) in enumerate(((14, 96, 34, 44, (28, 74, 82)), (52, 84, 26, 56, (176, 60, 30)), (82, 104, 46, 36, (240, 236, 224)), (94, 86, 20, 16, (28, 74, 82)))):
        s.rect(x, y, x + w, y + h, c, r=1.5)
    s.text(12, 152, "Samstag, 9 bis 14 Uhr", 11, "SemiBold", (60, 30, 20))
    s.text(12, 170, "Tische mitbringen. Kuchen gibt es.", 7.4, "Regular", (60, 30, 20))
    P["market"] = s.done(fade=0.10)
    s = Sheet(148, 210, 1.6, (232, 232, 226), 4)
    s.text(12, 12, "Lesekreis", 23, "Light", (30, 30, 60))
    s.text(12, 44, "jeden zweiten Dienstag\n18.30 Uhr, Raum 2", 10.5, "SemiBold", (30, 30, 60))
    s.lines(12, 136, 78, 150, 4.4, (80, 80, 96), 1.4)
    s.text(12, 160, "Wir lesen gerade:\nDie Kartenzeichnerin", 9.0, "Medium", (30, 30, 60))
    P["circle"] = s.done(fold=((1, 0.5),))
    s = Sheet(210, 297, 1.5, (34, 38, 58), 5)
    for i in range(7):
        s.disc(150 - 9 * i, 116 + 5 * i, 62 - 8 * i, tuple(int(v) for v in np.array([34, 38, 58]) + (np.array([214, 158, 74]) - (34, 38, 58)) * (i + 1) / 8))
    s.text(16, 16, "Herbst-\nkonzert", 31, "Bold", (240, 232, 214))
    s.text(16, 206, "Kammerchor am Markt", 13, "SemiBold", (240, 232, 214), fit=178)
    s.text(16, 228, "Sonntag, 17 Uhr, Alte Kelter\nEintritt frei, Spenden willkommen", 9.4, "Regular", (240, 232, 214))
    s.lines(16, 110, 262, 280, 4, (190, 184, 170), 1.2)
    P["concert"] = s.done(fade=0.06)
    s = Sheet(148, 105, 2.0, (246, 243, 232), 6)
    for i in range(12):
        s.line([(0, 18 + 7.4 * i), (148, 18 + 7.4 * i)], (170, 190, 205), 0.25)
    s.text(8, 9, "Suche Bücherregal,\ngebraucht, max. 90 cm breit.", 14, "Hand", (30, 45, 110))
    s.text(8, 56, "Bitte bei der Auskunft melden.\nDanke!", 14, "Hand", (30, 45, 110))
    P["wanted"] = s.done(fold=((0, 0.52),), stain=0.35)
    s = Sheet(76, 76, 3.0, (244, 214, 92), 7)
    s.text(6, 8, "Toner\nbestellen!!", 17, "Hand", (30, 32, 90))
    s.text(6, 52, "Do. Technik", 13, "Hand", (30, 32, 90))
    P["note_a"] = s.done()
    s = Sheet(76, 76, 3.0, (238, 152, 158), 8)
    s.text(6, 6, "Raum 2:\nSchlüssel\nbei Empfang", 14.5, "Hand", (40, 30, 40))
    P["note_b"] = s.done()
    s = Sheet(76, 76, 3.0, (188, 218, 140), 9)
    s.text(8, 14, "Kiste mit\nSpenden:\nsortieren", 14, "Hand", (30, 40, 40))
    P["note_c"] = s.done()
    s = Sheet(210, 148, 1.6, (250, 249, 245), 10)
    s.text(105, 22, "Gleich zurück.", 25, "SemiBold", (28, 74, 82), a="mt", fit=190)
    s.text(105, 66, "Rückgaben bitte\nin die Kiste.", 17, "Regular", a="mt")
    s.text(105, 126, "Stadtbibliothek am Markt", 7, "Medium", (110, 108, 104), a="mt")
    P["ring"] = s.done()
    s = Sheet(210, 297, 1.5, (246, 245, 240), 11)
    s.text(18, 16, "Anmeldung", 17, "SemiBold")
    for i, t in enumerate(("Name", "Vorname", "Straße", "Ort", "Geburtstag", "Datum")):
        s.text(18, 50 + 18 * i, t, 6.5, "Regular", (90, 90, 90))
        s.line([(62, 58 + 18 * i), (190, 58 + 18 * i)], (120, 120, 120), 0.3)
    s.lines(18, 190, 172, 250, 4.4, (110, 108, 104), 1.2)
    s.line([(110, 270), (190, 270)], (120, 120, 120), 0.3)
    P["form"] = s.done()
    # --- leaflets, newspaper, calendar
    for k, (c, t, u) in enumerate((((52, 98, 92), "Neu im\nHerbst", "Romane und Sachbücher"), ((176, 78, 40), "Vorlesen\nam Freitag", "für Kinder ab 4"), ((58, 72, 118), "Lernen\nam Abend", "Kurse und Räume"))):
        s = Sheet(99, 210, 1.6, (244, 241, 233), 20 + k)
        s.rect(0, 0, 99, 130, c)
        s.text(9, 14, t, 16.5, "Bold", (245, 242, 232), fit=84)
        s.disc(60, 96, 24, tuple(min(255, int(v * 1.35 + 20)) for v in c))
        s.disc(46, 104, 15, tuple(int(v * 0.72) for v in c))
        s.text(9, 138, u, 7.6, "SemiBold", c, fit=82)
        s.lines(9, 88, 158, 196, 3.6, (100, 96, 92), 1.0)
        P[f"leaflet_{k}"] = s.done()
    s = Sheet(300, 230, 1.3, (222, 217, 203), 24)
    s.text(150, 8, "Der Marktbote", 24, "SemiBold", a="mt")
    s.line([(10, 40), (290, 40)], w=0.6)
    s.text(12, 46, "Brücke am Mühlgraben\nwird im Frühjahr erneuert", 11.5, "Bold", fit=136)
    s.rect(158, 48, 288, 132, (142, 139, 131))
    s.poly([(158, 112), (190, 84), (216, 104), (244, 76), (288, 110), (288, 132), (158, 132)], (92, 90, 85))
    for x in (12, 84):
        s.lines(x, x + 64, 82, 222, 3.0, (92, 89, 84), 0.9)
    for x in (158, 228):
        s.lines(x, x + 60, 142, 222, 3.0, (92, 89, 84), 0.9)
    P["paper"] = s.done(fold=((0, 0.5), (1, 0.5)), grain=0.02)
    # --- posters of the lobby, 600 x 850
    s = Sheet(600, 850, 1.0, (18, 62, 70), 30)
    s.rect(0, 610, 600, 850, (14, 46, 53))
    for i in range(26):                                       # a row of books, one tilted
        x = 60 + i * 18.4
        h = 150 + 60 * s.r.random()
        s.rect(x, 610 - h, x + 15.5, 610, [(214, 120, 52), (232, 216, 182), (128, 38, 34), (92, 142, 138), (240, 190, 96)][int(s.r.integers(5))], r=1)
    s.disc(430, 280, 62, (244, 208, 128))
    s.text(52, 56, "Lese-\nabend", 104, "Bold", (240, 230, 208))
    s.text(52, 640, "Freitag, 19 Uhr", 44, "SemiBold", (240, 230, 208))
    s.text(52, 704, "Neue Bücher aus der Region,\nvorgestellt und gelesen. Eintritt frei.", 24, "Regular", (240, 230, 208))
    s.text(52, 800, "Stadtbibliothek am Markt", 17, "Medium", (150, 186, 186))
    P["poster_a"] = s.done(fade=0.05)
    s = Sheet(600, 850, 1.0, (206, 92, 38), 31)
    s.poly([(0, 850), (0, 560), (150, 470), (300, 560), (450, 440), (600, 540), (600, 850)], (150, 52, 28))
    for x, y, q in ((170, 430, 1.0), (380, 380, 1.25)):         # two birds
        s.d.ellipse([v * s.s for v in (x - 70 * q, y - 46 * q, x + 70 * q, y + 46 * q)], fill=(240, 226, 196))
        s.disc(x + 62 * q, y - 40 * q, 28 * q, (240, 226, 196))
        s.disc(x + 70 * q, y - 46 * q, 4 * q, (30, 26, 24))
        s.poly([(x + 86 * q, y - 46 * q), (x + 112 * q, y - 38 * q), (x + 86 * q, y - 32 * q)], (244, 190, 60))
        s.poly([(x - 62 * q, y - 10 * q), (x - 122 * q, y - 40 * q), (x - 60 * q, y + 18 * q)], (226, 206, 170))
        s.line([(x - 10 * q, y + 44 * q), (x - 14 * q, y + 84 * q)], (60, 30, 20), 4)
        s.line([(x + 14 * q, y + 44 * q), (x + 14 * q, y + 84 * q)], (60, 30, 20), 4)
    s.text(48, 48, "Kinder-\nbuchwoche", 86, "Bold", (246, 234, 206), fit=505)
    s.text(48, 672, "Basteln, Vorlesen, Theater", 33, "SemiBold", (246, 234, 206))
    s.text(48, 726, "täglich ab 15 Uhr im Lesesaal", 26, "Regular", (246, 234, 206))
    s.text(48, 800, "Stadtbibliothek am Markt", 17, "Medium", (236, 170, 120))
    P["poster_b"] = s.done(fade=0.08)
    # --- parcels
    for k, (a, b) in enumerate((("Buchversand Morgenrot", "Lager Süd, Tor 3"), ("Papierhaus Lindgrün", "Am alten Gleis 9"), ("Verlag Neunmeilen", "Hof 2, 1. Stock"))):
        s = Sheet(150, 100, 2.0, (238, 236, 230), 40 + k)
        s.rect(1.2, 1.2, 148.8, 98.8, None, INK, 0.5)
        s.text(5, 4, a, 5.0, "SemiBold")
        s.text(5, 11, b, 4.2, "Regular")
        s.line([(1, 20), (149, 20)])
        s.text(5, 24, "An", 4, "Regular", (90, 90, 90))
        s.text(5, 30, "Stadtbibliothek am Markt\nAuskunft, Erdgeschoss", 8.0, "Medium", fit=104)
        s.line([(1, 56), (149, 56)])
        s.bars(8, 142, 60, 86)
        s.text(75, 88, f"00 4417 {k}{k + 3}82 0095 {7 - k}", 5.2, "Regular", a="mt")
        s.rect(116, 24, 144, 52, INK)
        s.text(130, 38, "ABC"[k] + str(3 + k), 15, "Bold", (240, 238, 232), a="mm")
        P[f"ship_{k}"] = s.done(grain=0.02)
    s = Sheet(150, 70, 2.0, (255, 255, 255, 0), 44)             # printed straight on the board: this side up, keep dry, glass
    c = (52, 40, 30, 235)
    for x in (10, 30):
        s.poly([(x, 26), (x + 8, 10), (x + 16, 26)], c)
        s.rect(x + 5, 26, x + 11, 46, c)
    s.rect(9, 50, 47, 53, c)
    s.d.pieslice([v * s.s for v in (60, 10, 96, 46)], 180, 360, fill=c)
    s.line([(78, 26), (78, 50), (72, 50), (72, 46)], c, 2)
    s.poly([(110, 10), (138, 10), (134, 30), (126, 36), (126, 48), (134, 53), (114, 53), (122, 48), (122, 36), (114, 30)], c)
    P["carton_marks"] = s.done(grain=0.0)
    # --- stickers
    S = {}
    s = Sheet(90, 60, 2.5, (24, 24, 26), 50)
    s.text(45, 30, "NACHT\nSCHICHT", 17, "Bold", (236, 232, 220), a="mm")
    S["band"] = s
    s = Sheet(80, 80, 2.5, (0, 0, 0, 0), 51)
    s.disc(40, 40, 39, (196, 44, 34))
    s.disc(40, 40, 34, None, (244, 238, 224), 1.6)
    s.text(40, 40, "RAD\nJETZT", 17, "Bold", (244, 238, 224), a="mm")
    S["rad"] = s
    s = Sheet(105, 74, 2.5, (236, 232, 220), 52)
    s.rect(0, 0, 105, 24, (34, 88, 140))
    s.text(6, 5, "Hier wohnt Lärm", 10, "SemiBold", (240, 240, 235), fit=92)
    s.lines(6, 98, 32, 66, 5, (60, 60, 66), 1.6)
    S["blue"] = s
    s = Sheet(70, 100, 2.5, (238, 206, 60), 53)
    s.text(35, 10, "HOF\nFEST", 22, "Bold", (30, 28, 26), a="mt")
    s.text(35, 74, "ab 16 Uhr", 9, "SemiBold", (30, 28, 26), a="mt")
    S["hof"] = s
    s = Sheet(148, 105, 2.0, (230, 226, 214), 54)
    s.text(74, 12, "Umzug? Wir tragen.", 13, "SemiBold", (150, 40, 30), a="mt", fit=134)
    s.lines(12, 136, 42, 92, 6, (80, 76, 72), 1.8)
    S["move"] = s
    for i, (k, s) in enumerate(S.items()):
        P["st_" + k] = ragged(s.done(fade=0.18, grain=0.03), 60 + i, (0.62, 0.80, 0.42, 0.55, 0.30)[i], 5.0, (5, 2, 7, 4, 6)[i])
    # behind the desk: a child has drawn the robot in front of the library; the week's rota, filled in by three hands; a postcard
    s, r = Sheet(297, 210, 2.0, (246, 244, 236), 91), np.random.default_rng(91)

    def crayon(P_, c, w=2.2, loose=1.1):
        P_ = np.asarray(P_, float)
        t = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(P_, axis=0).T))])
        q = np.arange(0, t[-1], 0.55)
        wob = nd.gaussian_filter1d(r.normal(0, 1, (len(q), 2)), 6, axis=0) * loose * 3.2
        X = np.column_stack([np.interp(q, t, P_[:, i]) for i in (0, 1)]) + wob
        for x, y in X:                                        # wax on rough paper: grains, not a line
            for _ in range(5):
                a, b = r.normal(0, w * 0.36, 2)
                if r.random() < 0.72:
                    k = r.uniform(0.18, 0.46)
                    s.disc(x + a, y + b, k, tuple(int(np.clip(v + r.normal(0, 9), 0, 255)) for v in c))

    def fill(x0, x1, y0, y1, c, step=3.4):
        q = []
        for i, y in enumerate(np.arange(y0, y1, step)):
            q += [(x0, y), (x1, y + step * 0.6)][::1 if i % 2 else -1]
        crayon(q, c, 2.0, 1.4)
    red, blue, green_, brown, yellow, grey_ = (196, 52, 40), (44, 92, 170), (66, 140, 62), (120, 78, 44), (240, 190, 40), (92, 92, 98)
    crayon([(60, 165), (60, 84), (158, 82), (160, 166), (60, 165)], brown)
    fill(62, 157, 86, 164, (222, 170, 96), 5.2)
    crayon([(52, 86), (108, 44), (168, 84), (52, 86)], red, 2.6)
    fill(74, 146, 66, 84, red, 4.4)
    for x in (72, 128):
        crayon([(x, 100), (x + 18, 100), (x + 18, 120), (x, 120), (x, 100)], blue)
    crayon([(100, 165), (100, 128), (118, 128), (118, 165)], blue, 2.4)
    a = np.linspace(0, 6.9, 40)
    crayon(np.column_stack([222 + 21 * np.cos(a), 140 + 21 * np.sin(a)]), grey_, 2.6)
    fill(207, 238, 126, 156, (170, 172, 178), 4.0)
    for x in (214, 230):
        crayon(np.column_stack([x + 3 * np.cos(a), 134 + 3 * np.sin(a)]), blue, 1.8, 0.4)
    crayon([(212, 147), (220, 151), (232, 146)], red, 1.8, 0.5)
    crayon([(201, 138), (188, 122), (184, 112)], grey_)
    crayon([(243, 138), (258, 150)], grey_)
    crayon([(8, 168), (120, 171), (290, 167)], green_, 3.0)
    fill(8, 288, 172, 196, green_, 6.0)
    crayon(np.column_stack([262 + 15 * np.cos(a), 32 + 15 * np.sin(a)]), yellow, 3.0)
    for q in np.linspace(0, 6.28, 11)[:-1]:
        crayon([(262 + 20 * math.cos(q), 32 + 20 * math.sin(q)), (262 + 31 * math.cos(q), 32 + 31 * math.sin(q))], yellow, 2.4, 0.6)
    s.text(20, 14, "Für die Bücherei", 17, "Hand", (40, 60, 130), rot=2)
    P["drawing"] = s.done(fold=((1, 0.5),), grain=0.02, stain=0.10)
    s, r = Sheet(210, 297, 1.6, (247, 246, 241), 92), np.random.default_rng(92)
    s.text(16, 14, "Dienst am Tresen", 17, "SemiBold")
    s.text(16, 38, "Woche 38", 10, "Regular", (90, 90, 90))
    for i in range(8):
        s.line([(16, 58 + 27 * i), (194, 58 + 27 * i)], (120, 120, 120), 0.35)
    for x in (16, 62, 106, 150, 194):
        s.line([(x, 58), (x, 247)], (120, 120, 120), 0.35)
    for i, d in enumerate(("", "Di", "Mi", "Do", "Fr", "Sa")):
        s.text(21, 66 + 27 * i, d, 11, "Medium")
    for i, d in enumerate(("10 – 12", "12 – 15", "15 – 18")):
        s.text(66 + 44 * i, 67, d, 9.5, "Medium")
    for i, t in enumerate(("J.", "M. + R.", "J.", "", "Ada", "R.", "J.", "M.", "tauschen?", "Ada", "Ada", "M.", "R.", "R.", "zu!")):
        s.text(68 + 44 * (i % 3) + r.uniform(-2, 5), 92 + 27 * (i // 3) + r.uniform(-3, 3), t, 13.5, "Hand", ((30, 50, 140), (30, 30, 34), (170, 40, 40))[i % 3], rot=float(r.uniform(-5, 5)))
    s.text(20, 256, "Schlüssel hängt hinten links", 12.5, "Hand", (30, 30, 34), rot=1.5)
    P["rota"] = s.done(fold=((0, 0.5),), grain=0.02, stain=0.14, fade=0.05)
    s = Sheet(148, 105, 2.4, (120, 160, 190), 93)
    for i in range(60):
        s.rect(0, i, 148, i + 1.2, tuple(int(v) for v in np.array([96, 146, 190]) * (1 - i / 60) + np.array([224, 214, 196]) * i / 60))
    s.poly([(0, 62), (26, 40), (48, 55), (70, 34), (96, 56), (120, 44), (148, 60), (148, 80), (0, 80)], (74, 92, 104))
    s.poly([(0, 78), (60, 70), (148, 77), (148, 105), (0, 105)], (56, 104, 120))
    s.text(8, 84, "Grüße vom See", 13, "SemiBold", (246, 244, 236))
    P["postcard"] = s.done(fade=0.18, grain=0.03)
    # small ones for posts; two scrawls of a marker; what is left of a poster and of a sticker
    s = Sheet(70, 70, 3.0, (236, 234, 226), 55)
    s.poly([(4, 35), (18, 20), (35, 14), (52, 20), (66, 35), (52, 50), (35, 56), (18, 50)], (22, 22, 24))
    s.disc(35, 35, 15, (236, 234, 226))
    s.disc(37, 34, 8, (22, 22, 24))
    P["st_eye"] = ragged(s.done(fade=0.22, grain=0.04), 71, 0.70, 4.0, 4)
    s = Sheet(100, 38, 3.0, (220, 92, 30), 56)
    s.text(50, 19, "mehr Bänke!", 13.5, "Bold", (246, 240, 226), a="mm", fit=90)
    P["st_bank"] = ragged(s.done(fade=0.24, grain=0.04), 72, 0.86, 4.0, 3)
    s = Sheet(60, 60, 3.0, (90, 130, 70), 57)
    P["st_left"] = ragged(s.done(fade=0.3, grain=0.05), 73, 0.10, 3.0, 9)
    s = Sheet(150, 110, 2.0, (232, 228, 214), 59)
    s.text(75, 8, "FLOHMARKT", 24, "Bold", (40, 60, 120), a="mt", fit=140)
    s.lines(12, 138, 52, 100, 6, (80, 76, 72), 1.8)
    P["torn"] = ragged(s.done(fade=0.25, grain=0.05), 74, 0.22, 6.0, 10)
    for k, seed, ink in (("tag_a", 81, (20, 20, 26, 235)), ("tag_b", 86, (150, 30, 40, 215))):          # one go of the hand: letters that nobody can read
        s, r = Sheet(110, 60, 3.0, (0, 0, 0, 0), seed), np.random.default_rng(seed)
        q = np.column_stack([np.linspace(8, 98, 15) + r.normal(0, 5, 15), 30 + 17 * np.where(np.arange(15) % 2, 1, -1) * r.uniform(0.35, 1.0, 15)])
        t = np.linspace(0, 14, 320)
        X = [nd.map_coordinates(nd.spline_filter1d(q[:, i], 3), [t], order=3, prefilter=False, mode="nearest") for i in (0, 1)]
        w = 1.9 + 0.5 * np.sin(t * 2.1)
        for i in range(len(t) - 1):
            s.line([(X[0][i], X[1][i]), (X[0][i + 1], X[1][i + 1])], ink, float(w[i]))
            s.disc(X[0][i], X[1][i], float(w[i]) / 2, ink)
        s.line([(14, 55), (92, 50)], ink, 1.7)
        P[k] = s.done(grain=0.0)
    for k, nm in (("plate", "KVz 0417"), ("plate2", "KVz 0423")):
        s = Sheet(120, 40, 2.0, (232, 188, 28), 58)
        s.rect(1.5, 1.5, 118.5, 38.5, None, INK, 0.8, 2)
        s.text(60, 20, nm, 20, "SemiBold", a="mm")
        P[k] = s.done(grain=0.03, fade=0.08)
    s = Sheet(148, 150, 2.0, (222, 178, 34), 60)                # enamelled warning plate
    s.rect(2.5, 2.5, 145.5, 147.5, None, INK, 1.6, 3)
    s.poly([(74, 10), (128, 104), (20, 104)], INK)
    s.poly([(74, 22), (117.5, 98), (30.5, 98)], (222, 178, 34))
    s.poly([(78, 38), (63, 70), (74, 70), (67, 93), (88, 60), (76, 60), (85, 38)], INK)
    s.text(74, 110, "Hochspannung", 15.5, "Bold", a="mt", fit=132)
    s.text(74, 129, "Lebensgefahr", 13, "SemiBold", a="mt", fit=132)
    P["volt_sign"] = s.done(grain=0.03, fade=0.10)
    s = Sheet(104, 122, 2.0, (226, 222, 212), 61)
    s.text(52, 12, "Störung?", 15, "Bold", a="mt")
    s.text(52, 34, "Bitte melden:", 10.5, "Medium", a="mt")
    s.text(52, 52, "0000 5512", 16, "Bold", a="mt", fit=92)
    s.lines(12, 92, 82, 112, 5.5, (110, 106, 100), 1.4)
    P["fault"] = s.done(grain=0.03, fade=0.16)
    s = Sheet(80, 70, 2.5, (0, 0, 0, 0), 59)                    # warning of electric voltage
    s.poly([(40, 1), (79, 69), (1, 69)], INK)
    s.poly([(40, 8), (72.5, 65.5), (7.5, 65.5)], (240, 192, 24))
    s.poly([(43, 22), (32, 46), (40, 46), (35, 62), (50, 39), (41.5, 39), (48, 22)], INK)
    P["volt"] = s.done(grain=0.02, fade=0.10)
    # --- cafe
    s = Sheet(105, 210, 1.6, (62, 46, 36), 70)
    s.rect(4, 4, 101, 206, None, (214, 190, 146), 0.6)
    s.text(52.5, 30, "Café\nam Platz", 17, "SemiBold", (232, 214, 176), a="mt")
    for i, (a, b) in enumerate((("Espresso", "2,20"), ("Cappuccino", "3,60"), ("Milchkaffee", "3,90"), ("Tee, Kanne", "4,20"), ("Butterhorn", "2,60"), ("Apfelkuchen", "4,10"), ("Suppe, Brot", "6,80"))):
        s.text(12, 92 + 13.6 * i, a, 7.2, "Regular", (232, 214, 176))
        s.text(93, 92 + 13.6 * i, b, 7.2, "Regular", (232, 214, 176), a="rt")
    P["menu"] = s.done()
    s = Sheet(560, 900, 1.0, (0, 0, 0, 0), 71)                  # chalk
    c = (226, 224, 214, 235)
    s.text(280, 46, "Heute", 150, "Hand", c, a="mt")
    s.line([(120, 208), (440, 200)], c, 4)
    for i, (a, b) in enumerate((("Kürbissuppe", "6,80"), ("Apfelkuchen", "4,10"), ("Butterhorn", "2,60"), ("Tee, Kanne", "4,20"))):
        s.text(52, 262 + 104 * i, a, 88, "Hand", c)
        s.text(520, 262 + 104 * i, b, 82, "Hand", (240, 206, 120, 235), a="rt")
    s.text(280, 720, "auch zum\nMitnehmen", 82, "Hand", (190, 220, 226, 230), a="mt")
    im = s.done(grain=0.0)
    a = np.asarray(im).astype(np.float32)
    g = nd.gaussian_filter(s.r.normal(0, 1, a.shape[:2]), 0.8)
    a[..., 3] *= np.clip(0.72 + 1.2 * g, 0.12, 1.0)             # the grain of the board shows through
    P["chalk"] = Image.fromarray(a.astype(np.uint8))
    # --- market stalls (stalls.py): slates with prices, stencil on the crates, display of the scales
    for i, (t, v, u) in enumerate((("Äpfel", "2,60", "kg"), ("Birnen", "3,20", "kg"), ("Zitronen", "0,50", "St."), ("Kiwi", "0,45", "St."), ("Limetten", "0,60", "St."), ("Granatapfel", "1,80", "St."), ("Boskoop", "2,40", "kg"),
                                   ("Bananen", "1,90", "kg"), ("Zwiebeln", "1,60", "kg"), ("Kartoffeln", "1,40", "kg"), ("Süßkartoffeln", "2,90", "kg"), ("Avocado", "1,20", "St."), ("Paprika", "3,40", "kg"), ("Kürbis", "2,20", "kg"),
                                   ("Astern", "4,50", "Bund"), ("Heide", "3,00", "Topf"), ("Sonnenblumen", "2,00", "St."))):
        s = Sheet(150, 100, 1.9, (38, 39, 38), 300 + i)
        r = s.r
        c = (232, 230, 220)
        s.text(75 + r.uniform(-4, 4), 5, t, 47, "Hand", c, a="mt", rot=float(r.uniform(-2.5, 2.5)), fit=136)
        s.text(60 + r.uniform(-3, 3), 44, v, 56, "Hand", [(246, 214, 120), (232, 230, 220), (246, 190, 150)][i % 3], a="mt", rot=float(r.uniform(-2, 2)))
        s.text(118, 66, u, 28, "Hand", c, a="mt")
        im = np.asarray(s.done(grain=0.0)).astype(np.float32)
        g = nd.gaussian_filter(r.normal(0, 1, im.shape[:2]), 0.8)[..., None]
        q = nd.gaussian_filter(r.normal(0, 1, im.shape[:2]), (3, 26))[..., None]
        im[..., :3] = 40 + (im[..., :3] - 40) * np.clip(0.80 + 1.0 * g, 0.2, 1.0) + np.clip(8 + 220 * q, 0, 26)          # grain of the slate, wiped chalk
        P[f"price_{i}"] = Image.fromarray(np.clip(im, 0, 255).astype(np.uint8))
    s = Sheet(200, 40, 2.0, (0, 0, 0, 0), 330)
    s.text(100, 3, "OBSTHOF AM HANG", 19, "Bold", (30, 62, 40, 235), a="mt", fit=190)
    s.text(100, 25, "Kl. I   ·   Ernte Herbst", 10, "Medium", (30, 62, 40, 235), a="mt")
    im = np.asarray(s.done(grain=0.0)).astype(np.float32)
    im[..., 3] *= np.clip(0.75 + 1.6 * nd.gaussian_filter(s.r.normal(0, 1, im.shape[:2]), 1.4), 0.0, 1.0)
    P["crate_stencil"] = Image.fromarray(im.astype(np.uint8))
    s = Sheet(200, 60, 1.6, (118, 132, 112), 331)
    for i, (t, v) in enumerate((("kg", "0,000"), ("€/kg", "0,00"), ("€", "0,00"))):
        s.text(8 + 66 * i, 5, t, 10, "Medium", (32, 38, 34))
        s.text(62 + 66 * i, 20, v, 26, "Medium", (24, 28, 25), a="rt", fit=56)
    P["scale_lcd"] = s.done(grain=0.0)
    # --- signs and shelf labels
    for i, t in enumerate(("Romane A – G", "Romane H – R", "Romane S – Z", "Krimi", "Reise", "Kunst", "Natur", "Geschichte", "Neu", "Technik", "Kochen", "Garten")):
        s = Sheet(110, 20, 2.2, (238, 236, 228), 80 + i)
        s.rect(0, 0, 4, 20, [(176, 78, 40), (28, 74, 82), (110, 120, 60)][i % 3])
        s.text(9, 10.5, t, 10, "Medium", a="lm")
        P[f"shelf_{i}"] = s.done()
    s = Sheet(260, 340, 1.4, (236, 235, 230), 95)
    s.text(20, 18, "Aufzug", 28, "SemiBold", (28, 74, 82))
    for i, (a, b) in enumerate((("2", "Lesesaal\nMusik"), ("1", "Romane, Kinder\nZeitschriften"), ("0", "Auskunft\nRückgabe, Café"))):
        s.line([(20, 76 + 86 * i), (240, 76 + 86 * i)], (28, 74, 82), 0.7)
        s.text(22, 80 + 86 * i, a, 50, "Bold", (28, 74, 82))
        s.text(84, 90 + 86 * i, b, 17, "Regular", fit=160)
    P["floors"] = s.done()
    s = Sheet(86, 54, 3.0, (244, 243, 238), 96)
    s.rect(0, 0, 86, 15, (28, 74, 82))
    s.text(5, 7.5, "Bibliothek", 8, "SemiBold", (240, 240, 235), a="lm")
    s.rect(6, 21, 25, 47, (176, 172, 164))
    s.disc(15.5, 30, 5.4, (112, 104, 96))
    s.d.pieslice([v * s.s for v in (7, 36, 24, 62)], 180, 360, fill=(112, 104, 96))
    s.text(31, 22, "Team Auskunft", 7.0, "Medium", fit=50)
    s.bars(31, 78, 36, 46)
    P["badge"] = s.done()
    s = Sheet(200, 200, 1.5, (186, 22, 28), 97)                 # fire extinguisher
    s.rect(8, 8, 192, 192, None, (244, 242, 238), 3)
    s.rect(74, 74, 116, 172, (244, 242, 238), r=9)
    s.rect(86, 52, 104, 74, (244, 242, 238))
    s.line([(82, 48), (128, 40)], (244, 242, 238), 9)
    s.line([(104, 58), (138, 70), (142, 120)], (244, 242, 238), 7)
    s.poly([(34, 150), (24, 118), (38, 98), (42, 74), (58, 104), (62, 128), (56, 150)], (244, 242, 238))
    P["fire"] = s.done(fade=0.06)
    s = Sheet(110, 150, 2.0, (240, 238, 230), 98)               # label on the extinguisher
    s.rect(0, 0, 110, 30, (186, 22, 28))
    s.text(55, 15, "SCHAUM 6 l", 14, "Bold", (244, 242, 238), a="mm")
    for i in range(3):
        s.rect(6 + 34 * i, 38, 36 + 34 * i, 72, None, INK, 0.7)
        s.disc(21 + 34 * i, 58, 7, (70, 68, 66))
    s.lines(6, 104, 82, 142, 4.6, (80, 78, 74), 1.2)
    P["foam"] = s.done()
    s = Sheet(76, 100, 2.2, (244, 244, 240), 99)                # test sticker
    s.rect(1, 1, 75, 99, None, (28, 110, 60), 1.2)
    s.text(38, 10, "geprüft", 12, "SemiBold", (28, 110, 60), a="mt")
    s.lines(8, 68, 36, 90, 7, (80, 110, 90), 2.0)
    P["tested"] = s.done(fade=0.1)
    # --- covers of books that lie flat or face the shop window
    T = ("Der blaue\nKoffer", "Wolken-\nkunde", "Moose und\nFlechten", "Nachtzug", "Das zweite\nUfer", "Alte\nApfelsorten", "Tausend\nTreppen", "Die Karten-\nzeichnerin", "Licht und\nSchatten", "Atlas der\nFlüsse", "Im Schilf", "Zwölf\nBriefe")
    C = (((34, 72, 118), (238, 222, 186)), ((196, 212, 220), (36, 52, 74)), ((62, 82, 48), (232, 226, 196)), ((22, 24, 34), (226, 176, 72)), ((212, 200, 176), (120, 44, 32)), ((232, 226, 208), (150, 40, 30)),
         ((184, 86, 44), (244, 232, 206)), ((226, 208, 170), (44, 60, 70)), ((28, 28, 30), (240, 238, 230)), ((58, 118, 134), (242, 238, 222)), ((206, 184, 120), (50, 56, 36)), ((142, 40, 46), (240, 224, 196)))
    for i, (t, (b, f)) in enumerate(zip(T, C)):
        s = Sheet(136, 206, 1.7, b, 110 + i)
        m = i % 4
        mid = tuple(int(0.55 * x + 0.45 * y) for x, y in zip(b, f))
        if m == 0:
            s.rect(0, 96, 136, 206, mid)
            s.disc(92, 96, 26, f)
        elif m == 1:
            for j in range(6):
                s.line([(x, 118 + 13 * j + 5 * math.sin(x / 13 + j)) for x in range(-4, 142, 4)], mid, 4)
        elif m == 2:
            for j in range(9):
                x = 18 + 12.5 * j
                s.line([(x, 196), (x + 6 * math.sin(j), 120 - 14 * (j % 3))], mid, 3)
                s.disc(x + 6 * math.sin(j), 116 - 14 * (j % 3), 5, f if j % 4 == 0 else mid)
        else:
            for j in range(7):
                s.rect(0, 104 + 14 * j, 136 - 14 * j, 109 + 14 * j, mid)
        s.text(11, 18, t, 21, "Bold" if i % 2 else "SemiBold", f, fit=112)
        s.text(11, 74, ("Roman", "Sachbuch", "Erzählungen")[i % 3], 7.5, "Regular", f)
        im = s.done(fade=0.05 + 0.10 * (i % 3 == 0))
        a = np.asarray(im).astype(np.float32)
        h, w = a.shape[:2]
        y, x = np.mgrid[0:h, 0:w]
        e = np.minimum(np.minimum(x, w - 1 - x), np.minimum(y, h - 1 - y)) + 2.0 * nd.gaussian_filter(s.r.normal(0, 1, (h, w)), 2) * 4
        q = np.clip(np.exp(-e / 2.0), 0, 0.7)[..., None]
        a[..., :3] = a[..., :3] * (1 - q) + q * 200
        P[f"cover_{i}"] = Image.fromarray(np.clip(a, 0, 255).astype(np.uint8))
    s = Sheet(70, 46, 4.0, (0, 0, 0, 0), 90)                  # what is printed on the football, half gone
    s.text(35, 5.5, "TORVELO", 13.5, "Bold", (24, 40, 74, 255), "mt")
    s.rect(6, 22.5, 64, 24.2, (24, 40, 74, 255))
    s.text(35, 27, "GRÖSSE 5   410–450 g", 4.6, "SemiBold", (24, 40, 74, 255), "mt")
    s.text(35, 34, "0,6–0,8 bar   handgenäht", 4.6, "Medium", (24, 40, 74, 255), "mt")
    P["ball"] = s.done(grain=0.0)
    s = Sheet(150, 235, 2.2, (0, 0, 0, 0), 91)                # floor sign: own drawing of somebody who slips
    k = (24, 23, 22, 255)
    s.text(75, 4, "ACHTUNG", 26, "Bold", k, "mt", fit=140)
    T = np.array([(75, 42), (141, 156), (9, 156)], float)
    s.poly(T.tolist(), k)
    m = T.mean(0)
    s.poly((m + (T - m) * 0.80).tolist(), (0, 0, 0, 0))
    s.disc(92, 88, 7.0, k)
    for q, w in (((84, 97), (70, 116)), 11), (((82, 100), (99, 108), (108, 99)), 5), (((82, 99), (64, 98), (56, 106)), 5), (((70, 116), (88, 126), (104, 119)), 6.5), (((70, 116), (76, 134), (64, 144)), 6.5):
        s.line(q, k, w)
        for x, y in q:
            s.disc(x, y, w / 2, k)
    s.line([(36, 148), (112, 148)], k, 2.4)
    s.text(75, 170, "Rutschgefahr", 23, "Bold", k, "mt", fit=142)
    s.text(75, 204, "Boden ist nass", 15, "Medium", k, "mt")
    P["wet"] = s.done(grain=0.0)
    s = Sheet(150, 160, 1.8, (0, 0, 0, 0), 92)                # print on the library's cloth bag
    k = (30, 66, 62, 255)
    for q in (-1, 1):
        s.poly([(75, 34), (75 + q * 50, 22), (75 + q * 50, 78), (75, 90)], k)
        for i in range(4):
            s.line([(75 + q * 8, 45 + 10 * i), (75 + q * 42, 37 + 10 * i)], (0, 0, 0, 0), 2.2)
    s.line([(75, 32), (75, 92)], (0, 0, 0, 0), 2.6)
    s.text(75, 100, "Stadtbibliothek", 17, "SemiBold", k, "mt", fit=140)
    s.text(75, 124, "am Markt", 17, "SemiBold", k, "mt")
    P["bag"] = s.done(grain=0.0)
    s = Sheet(297, 210, 1.6, (246, 244, 238), 93)               # on the end of the desk
    s.rect(0, 0, 297, 46, (28, 74, 82))
    s.text(18, 11, "Rückgabe", 26, "SemiBold", (245, 243, 236))
    s.text(18, 66, "Bitte legen Sie Ihre Bücher\nhier auf die Theke.", 19, "Medium", fit=262)
    s.text(18, 124, "Beleg gibt es auf Wunsch.", 13, "Regular")
    s.line([(18, 158), (279, 158)], (170, 165, 158), 0.5)
    s.text(18, 170, "Stadtbibliothek am Markt", 13, "SemiBold", (28, 74, 82))
    P["return"] = s.done(fade=0.05)
    s = Sheet(110, 120, 2.0, (0, 0, 0, 0), 94)                  # one-colour print on the paper bags of the market
    k = (38, 84, 52, 235)
    s.text(55, 8, "Frisch vom", 13, "Medium", k, "mt")
    s.text(55, 28, "Wochenmarkt", 15.5, "Bold", k, "mt", fit=104)
    for i in range(5):                                        # an ear of corn
        for q in (-1, 1):
            s.line([(55, 62 + 9 * i), (55 + q * 14, 54 + 9 * i)], k, 3.0)
    s.line([(55, 54), (55, 112)], k, 1.6)
    P["market_bag"] = s.done(grain=0.0)
    return P


def atlas(W=4096):
    P = pieces()
    k = dict(zip(P, [None] * len(P)))
    todo = sorted(P, key=lambda n: -P[n].size[1])
    x = y = row = 0
    place = {}
    for n in todo:                                            # shelves of falling height
        w, h = P[n].size
        if x + w + 6 > W:
            x, y, row = 0, y + row + 6, 0
        place[n] = (x + 3, y + 3)
        x, row = x + w + 6, max(row, h)
    H = 256 * math.ceil((y + row + 6) / 256)
    im = Image.new("RGBA", (W, H), (200, 196, 186, 0))
    M = {}
    for n in P:
        a, b = place[n]
        w, h = P[n].size
        e = P[n].resize((w + 6, h + 6))                       # colour carries on beyond the edge, so that nothing foreign bleeds in
        im.paste(e, (a - 3, b - 3))
        im.paste(P[n], (a, b))
        M[n] = [a / W, (a + w) / W, 1 - (b + h) / H, 1 - b / H, w / h]
    del k
    im.save(f"{OUT}/print.png")
    json.dump(M, open(f"{OUT}/print.json", "w"))
    print("print", len(M), im.size)


# ------------------------------------------------------------------ the floor of the lobby
FLOOR = (19.95, 26.05, -5.05, 2.65)                           # x0, x1, y0, y1 of lobby_floor.png, 4 mm per pixel


def floor_map(seed=4):
    """R water that still stands (foot marks from outside, drops, under the umbrellas), G dried dirt: old foot marks, tracks of the sack truck,
    grime along the walls and round the feet of furniture, B black rubber, scratches of chair legs. Water keeps 0.45 m from the robot's way (y = -1.2)."""
    import layout as L
    r = np.random.default_rng(seed)
    d = 0.004
    x0, x1, y0, y1 = FLOOR
    W, H = int((x1 - x0) / d), int((y1 - y0) / d)
    X, Y = np.meshgrid(x0 + d * (np.arange(W) + 0.5), y0 + d * (np.arange(H) + 0.5))
    wet, dirt, dark = (np.zeros((H, W), np.float32) for _ in range(3))
    grain = nd.gaussian_filter(r.normal(0, 1, (H, W)), 1.0).astype(np.float32)
    grain /= grain.std()
    slow = nd.gaussian_filter(r.normal(0, 1, (H, W)), 9).astype(np.float32)
    slow /= slow.std()

    def win(x, y, q):
        i0, i1, j0, j1 = int((y - q - y0) / d), int((y + q - y0) / d), int((x - q - x0) / d), int((x + q - x0) / d)
        return slice(max(0, i0), max(0, min(H, i1))), slice(max(0, j0), max(0, min(W, j1)))

    def shoe(M, x, y, a, side, k, size=0.285, tread=0, smear=0.0):
        s = win(x, y, 0.24)
        if X[s].size == 0:
            return
        u, v = (X[s] - x) * math.cos(a) + (Y[s] - y) * math.sin(a), (-(X[s] - x) * math.sin(a) + (Y[s] - y) * math.cos(a)) * side
        u, v = u / size, v / size                              # sole from -0.5 to 0.5, the ball is wide, the waist narrow
        c = 0.02 * np.clip(u + 0.1, 0, 1)
        half = np.interp(u, (-0.5, -0.47, -0.40, -0.27, -0.10, 0.05, 0.22, 0.36, 0.45, 0.5), (0.0, 0.07, 0.115, 0.115, 0.085, 0.125, 0.165, 0.145, 0.09, 0.0))
        m = np.clip((half - np.abs(v - c)) / 0.012, 0, 1) * (1 - 0.85 * np.exp(-((u + 0.13) / 0.055) ** 2))
        if tread == 0:
            t = np.clip(0.5 + 1.8 * np.sin(u * 95 + 6 * np.abs(v) * 9), 0, 1)
        elif tread == 1:
            t = np.clip(0.4 + 1.8 * np.sin(u * 70) * np.sin(v * 70), 0, 1)
        else:
            t = np.ones_like(u)
        press = np.clip(0.75 + 0.55 * slow[s] + 0.25 * grain[s], 0, 1.3)
        m = m * (0.35 + 0.65 * t) * press * k
        if smear:
            m = np.maximum(m, 0.7 * nd.uniform_filter(m, (1, int(smear / d))))
        M[s] = np.maximum(M[s], m)

    def walk(M, P, k0, fade, tread=0, size=0.285, stride=0.66, start=0, away=0.0):
        P = np.array(P, float)
        q = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(P, axis=0).T))])
        s, i = 0.1 + 0.2 * r.random(), start
        while s < q[-1]:
            x, y = np.interp(s, q, P[:, 0]), np.interp(s, q, P[:, 1])
            e = min(q[-1], s + 0.05)
            a = math.atan2(np.interp(e, q, P[:, 1]) - np.interp(e - 0.1, q, P[:, 1]), np.interp(e, q, P[:, 0]) - np.interp(e - 0.1, q, P[:, 0]))
            sg = 1 if i % 2 else -1
            px, py = x - sg * 0.085 * math.sin(a) + r.normal(0, 0.012), y + sg * 0.085 * math.cos(a) + r.normal(0, 0.012)
            if abs(py + 1.2) >= away:
                shoe(M, px, py, a + sg * 0.10 + r.normal(0, 0.05), sg, k0 * math.exp(-s / fade) * r.uniform(0.7, 1.0), size, tread)
            s += stride * r.uniform(0.93, 1.07)
            i += 1
    # today's visitors: wet ones still visible, all others dried to a grey print
    walk(wet, [(21.98, -1.86), (22.9, -2.15), (24.15, -2.55)], 1.0, 1.7, 0, away=0.55)
    walk(wet, [(21.98, -0.42), (22.9, -0.10), (24.2, 0.62), (25.3, 1.15)], 0.85, 1.2, 1, 0.26, away=0.55)
    walk(wet, [(21.5, -2.12), (21.9, -2.9), (22.4, -4.2)], 0.9, 1.1, 0, 0.30, away=0.55)
    for _ in range(26):
        a = [(21.95, r.uniform(-1.95, -0.45)), (22.8 + r.uniform(-0.3, 0.3), -1.3 + r.normal(0, 0.45))]
        a.append([(24.25, r.uniform(-2.8, -0.9)), (25.3, 1.0 + r.normal(0, 0.2)), (22.6 + r.uniform(-0.8, 0.8), -4.45), (24.3, -4.4)][int(r.choice(4, p=(0.45, 0.3, 0.15, 0.10)))])
        if r.random() < 0.5:
            a = a[::-1]
        walk(dirt, a, r.uniform(0.25, 0.70), r.uniform(1.5, 5.0), int(r.integers(3)), r.uniform(0.24, 0.30), start=int(r.integers(2)))
    for sg in (-1, 1):                                        # sack truck to the parcels
        P = np.array([(20.2, -1.0), (21.9, -0.85), (23.0, -0.45), (24.0, 0.05), (24.4, 0.10)])
        t = np.linspace(0, 4, 900)
        x, y = np.interp(t, range(5), nd.gaussian_filter1d(P, 0.01, axis=0)[:, 0]), np.interp(t, range(5), P[:, 1])
        x, y = nd.gaussian_filter1d(x, 60, mode="nearest"), nd.gaussian_filter1d(y, 60, mode="nearest")
        a = np.arctan2(np.gradient(y), np.gradient(x))
        x, y = x - sg * 0.20 * np.sin(a), y + sg * 0.20 * np.cos(a)
        for i in range(0, len(x), 2):
            s = win(x[i], y[i], 0.03)
            v = np.abs(-(X[s] - x[i]) * math.sin(a[i]) + (Y[s] - y[i]) * math.cos(a[i]))
            dirt[s] = np.maximum(dirt[s], 0.5 * np.clip((0.015 - v) / 0.004, 0, 1) * np.clip(0.7 + 0.5 * slow[s] + 0.3 * grain[s], 0, 1) * (np.abs((X[s] - x[i]) * math.cos(a[i]) + (Y[s] - y[i]) * math.sin(a[i])) < 0.012))
    # drops: a trail from an umbrella, the ring under the stand
    D = [(np.interp(t, (0, 1), (21.95, 24.0)) + r.normal(0, 0.05), np.interp(t, (0, 1), (-2.02, -2.75)) + r.normal(0, 0.05), r.uniform(0.002, 0.007)) for t in np.sort(r.random(70) ** 1.6)]
    D += [(20.5 + r.normal(0, 0.16), 1.12 + r.normal(0, 0.16), r.uniform(0.002, 0.010)) for _ in range(90)]
    D += [(21.0 + r.normal(0, 0.5), -2.35 + r.normal(0, 0.12), r.uniform(0.002, 0.006)) for _ in range(60)]
    for x, y, q in D:
        s = win(x, y, 0.02)
        if X[s].size:
            wet[s] = np.maximum(wet[s], np.clip((q - np.hypot(X[s] - x, Y[s] - y)) / 0.003 + 0.5, 0, 1))
    q = np.hypot((X - 20.52) / 0.21, (Y - 1.05) / 0.15) + 0.16 * slow
    wet = np.maximum(wet, np.clip((1.0 - q) / 0.05, 0, 1))
    # where the cloth of the cleaner does not get to
    B = L.LOBBY
    edge = np.minimum(np.minimum(Y - B["y0"], B["y1"] - Y), np.minimum(X - B["x0"], B["x1"] - X))
    rag = 0.012 * slow + 0.006 * grain
    dirt = np.maximum(dirt, 0.85 * np.clip(1 - (edge + rag) / 0.055, 0, 1) * np.where(X < B["x0"], 0.35 + 0.15 * np.clip(slow, -1, 1), 1.0))
    K = L.DESK
    e = np.maximum(np.maximum(K["x0"] + 0.045 - X, X - K["x1"]), np.maximum(K["y0"] + 0.045 - Y, Y - K["y1"] + 0.045))
    dirt = np.maximum(dirt, 0.75 * np.clip(1 - (np.abs(e) + rag) / 0.035, 0, 1))
    M = L.MAT
    e = np.maximum(np.maximum(M["x0"] - X, X - M["x1"]), np.maximum(M["y0"] - Y, Y - M["y1"]))
    dirt = np.maximum(dirt, 0.6 * np.clip(1 - (np.abs(e) + 0.5 * rag) / 0.045, 0, 1))
    for t in L.THINGS:                                         # rings of plant tubs, corners of what stands here for weeks
        if t[1].startswith("tubplant") and t[2] > 20:
            q = np.hypot(X - t[2], Y - t[3])
            dirt = np.maximum(dirt, np.clip(1 - np.abs(q - 0.175 + rag) / 0.018, 0, 1) * 0.8 + 0.35 * np.clip(1 - (q + 3 * rag - 0.17) / 0.12, 0, 1))
    for i in range(300):                                      # scratches where chairs are pushed, black strokes of heels
        if i < 130:
            c = [(21.05, -3.92), (23.35, -3.95), (24.9, -3.4)][int(r.integers(3))]
            x, y, a, ln, w, k = c[0] + r.normal(0, 0.33), c[1] + r.normal(0, 0.28), r.normal(0.3, 0.5), r.uniform(0.03, 0.30), r.uniform(0.0014, 0.003), r.uniform(0.15, 0.6)
        else:
            t = r.random()
            x, y = np.interp(t, (0, 0.6, 1), (21.9, 23.6, 25.4)) + r.normal(0, 0.3), np.interp(t, (0, 0.6, 1), (-1.2, -1.3, 0.9 if i % 2 else -2.2)) + r.normal(0, 0.4)
            a, ln, w, k = r.uniform(0, 3.14), r.uniform(0.015, 0.09), r.uniform(0.002, 0.0055), r.uniform(0.2, 0.85)
        s = win(x, y, ln)
        if X[s].size == 0:
            continue
        u, v = (X[s] - x) * math.cos(a) + (Y[s] - y) * math.sin(a), -(X[s] - x) * math.sin(a) + (Y[s] - y) * math.cos(a)
        v = v - 1.2 * u * u
        dark[s] = np.maximum(dark[s], k * np.clip(1 - np.abs(u) / ln * 2, 0, 1) ** 0.5 * np.clip((w - np.abs(v)) / 0.002 + 0.5, 0, 1) * np.clip(0.8 + 0.4 * grain[s], 0, 1))
    a = np.clip(np.dstack([wet, dirt, dark]), 0, 1)
    Image.fromarray((a[::-1] * 255).astype(np.uint8)).save(f"{OUT}/lobby_floor.png")
    print("lobby floor", (W, H))


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    atlas()
    floor_map()
