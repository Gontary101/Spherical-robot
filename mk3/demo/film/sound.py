"""The film's sound, made from its recordings: no foreign file, no music.
    $FPY sound.py film [out.wav] [shot,shot]        whole track, or those shots one after the other; finish.py film puts it under the picture (python with numpy; ffmpeg for mp3 and m4a)
What makes a noise is where and when the physics says: motors (RS04: 21 pole pairs, 9:1: torque ripple at 6 x the electric frequency, gears) turn as the recorded wheels and arms do and are as loud as their torque;
tyres roll as fast as the robot and thump at every stone they come onto (record.py "touch"); arm tips, ball and body hit with the speed they had. Then distance, side and delay to the film's camera (so also the
Doppler shift), the echo of the place, and the wind of the picture (world/wind.py, same gusts). Loudness at 1 m in dB SPL below: estimates from what such things measure, not measured on this robot (it is not built)."""
import json
import os
import subprocess
import sys
import wave

import broke  # noqa: F401
import numpy as np

import filmspec as FS

SR, C, LEAD = 48000, 343.0, 0.25                                 # Hz; m/s; s of sound made before a shot begins, so that delays and echoes are filled
LOUD = dict(roll=47, whirr=40, gears=38, stone=56, tip=60, body=62, ball=80, bounce=66, wind=38, leaves=33, town=36, room=27, hum=21, step=48)
FOLD = (-28, .6)                                                 # dBFS of 45 dB SPL, and by how much louder things get louder: a room with a film in it has no 60 dB between wind and football
R = 0.32; TRACK = 0.2                                            # m: crown radius; half distance of the crowns


def pa(db): return 2e-5 * 10 ** (np.asarray(db, float) / 20)


def band(n, rng, lo, hi, slope=0.0):
    """Noise of rms 1 between lo and hi (Hz, soft edges); slope: dB per octave inside."""
    f = np.fft.rfftfreq(n, 1 / SR); f[0] = 1e-3; a = 1 / np.sqrt(1 + (lo / f) ** 6) / np.sqrt(1 + (f / hi) ** 6) * (f / np.sqrt(lo * hi)) ** (slope / 6.02)
    x = np.fft.irfft(np.fft.rfft(rng.standard_normal(n)) * a, n); return x / np.sqrt(np.mean(x ** 2))


def ring(modes, T, rng, click=0.0, soft=.0015):
    """Answer to one blow: [(Hz, s until it is down to 1/e, weight)], a rough click of that weight at its start. rms 1 over its first 40 ms."""
    t = np.arange(int(T * SR)) / SR; x = sum(w * np.sin(2 * np.pi * f * t + rng.uniform(0, 6)) * np.exp(-t / d) for f, d, w in modes) + click * band(len(t), rng, 700, 5000) * np.exp(-t / .004)
    x = x * (1 - np.exp(-t / soft)); return x / np.sqrt(np.mean(x[: int(.04 * SR)] ** 2))


def smooth(x, k):
    w = np.hanning(k + 2)[1:-1]; return np.convolve(np.pad(x, (k // 2, k - 1 - k // 2), mode="edge"), w / w.sum(), "valid")


class Shot:
    def __init__(self, F, s, tail=.4):
        self.F, self.s, self.r = F, s, FS.shot_rec(s) if not FS.posed(s) else None; self.n = int((LEAD + s["dur"] + tail) * SR); self.t = np.arange(self.n) / SR - LEAD
        self.rng = np.random.default_rng(sum(map(ord, s["id"])) * 31); self.out = np.zeros((2, self.n)); self.studio, self.lacks = s["scene"] == "studio", []
        k = np.arange(-int(LEAD * 24) - 1, s["n"] + int(tail * 24) + 2); c = [FS.camera(F, s, float(np.clip(i, 0, s["n"] - 1))) for i in k]; self.kt = k / F["fps"]; self.eye = np.array([x["pos"] for x in c]); self.right = np.array([np.asarray(x["R"])[:, 0] for x in c])

    def rec(self, y):
        """A recorded row of numbers (hz of the recording) at the sound's times. At rest before and after the recording."""
        y = np.asarray(y, float); return np.interp((self.s["from"] + self.t * self.s["speed"]) * self.r["hz"], np.arange(len(y)), y)

    def when(self, t): return (t - self.s["from"]) / self.s["speed"]      # time in the shot of a moment of the recording

    def place(self, x, P):
        """Puts a source that sounds like x (Pa at 1 m) at P (3,) or (n of self.kt, 3) into the picture."""
        P = np.broadcast_to(P, self.eye.shape); d = P - self.eye; r = np.maximum(np.linalg.norm(d, axis=1), .3); side = np.sum(d * self.right, 1) / r; r, side = (np.interp(self.t, self.kt, smooth(q, 5)) for q in (r, side))
        y = np.interp(self.t - r / C, self.t, x, left=0, right=0) / r; a = (.75 * side + 1) * np.pi / 4; self.out += np.stack([np.cos(a), np.sin(a)]) * y

    def around(self, x, y): self.out += np.stack([x, y])             # from everywhere

    def track(self, body): B = self.r["B"][body][:, :3]; i = np.clip((self.s["from"] + self.kt * self.s["speed"]) * self.r["hz"], 0, len(B) - 1); return np.stack([np.interp(i, np.arange(len(B)), B[:, k]) for k in range(3)], 1)

    def blow(self, y, t, x, db):
        """Adds the blow x at t (s of the shot) to y, db at 1 m."""
        i = int(round((t + LEAD) * SR))
        if 0 <= i < self.n: m = min(len(x), self.n - i); y[i: i + m] += pa(db) * x[:m]


def quat(q): w, x, y, z = np.moveaxis(q, -1, 0); return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], -1), np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], -1), np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1)], -2)


def speeds(r, P):
    """(speeds between the samples, changes of speed at the samples 1..n-2 in m/s): with the true moments of the samples, they are 16 or 18 ms apart."""
    t = np.asarray(r["t"], float)[: len(P)]; V = np.diff(P, axis=0) / np.diff(t)[:, None]; return V, np.diff(V, axis=0), t


def turning(r, body):
    """How fast a body turns about the axle against the robot's core, rad/s, at every sample of the recording."""
    A, B = quat(r["B"]["base"][:, 3:]), quat(r["B"][body][:, 3:]); M = np.einsum("nji,njk->nik", A, B); D = np.einsum("nji,njk->nik", M[:-1], M[1:]); w = np.arctan2(D[:, 0, 2] - D[:, 2, 0], D[:, 0, 0] + D[:, 2, 2]) * r["hz"]; return np.r_[w, w[-1:]]


def motor(S, w, tau, big):
    """Whirr of an RS04 at w rad/s of its output under tau N m: torque ripple at 6 and 12 times the electric frequency (21 pole pairs, 9:1), rough by the gears."""
    w = smooth(S.rec(w), 960); tau = smooth(np.abs(S.rec(tau)), 960); f = np.abs(w) / (2 * np.pi) * 9 * 21 * 6; ph = 2 * np.pi * np.cumsum(f) / SR; on = np.minimum(np.abs(w) / .25, 1)
    j = 1 + .25 * band(S.n, S.rng, 2, 25); x = pa(LOUD["whirr"] + big) * np.minimum(.35 + tau / 25, 2) * on * j * (np.sin(ph) + .45 * np.sin(2 * ph + 1) + .15 * np.sin(4 * ph))
    return x + pa(LOUD["gears"] + big) * np.minimum(np.abs(w) / 1.5, 3) ** .8 * (.7 + .3 * np.sin(ph / 6 / 21 * 8)) * band(S.n, S.rng, 350, 2600, -3)      # (the planets pass 8 times a turn of the sun, near enough)


def robot(S):
    r, s = S.r, S.s; tau = np.asarray(r["tau"], float); B = r["B"]; hz = r["hz"]
    if s["speed"] == 0: return
    ground = "studio" if S.studio else "town"; P = {b: S.track(b) for b in ("base", "wheelL", "wheelR", "armF", "armR", "tipF", "tipR")}; v = np.linalg.norm(np.diff(B["base"][:, :3], axis=0, append=B["base"][-1:, :3]), axis=1) * hz
    for i, b in enumerate(("wheelL", "wheelR")):
        w = turning(r, b); S.place(motor(S, w, tau[:, i], -2), P[b]); a = np.abs(smooth(S.rec(w), 960)) * R; turn = np.cumsum(a) / SR / (2 * np.pi * R)
        lug = 1 + (.3 if ground == "studio" else .22) * np.sin(2 * np.pi * 80 * turn) + .15 * np.sin(2 * np.pi * 10 * turn)      # 80 blocks and 10 pads to a turn (cad/wheel.py)
        rough = 1 + .5 * np.abs(band(S.n, S.rng, .5, 9)); x = pa(LOUD["roll"] - (6 if ground == "studio" else 0)) * np.minimum(a / .5, 4) ** 1.3 * lug * rough * (band(S.n, S.rng, 70, 650, -4) + .25 * band(S.n, S.rng, 1200, 5000, -3)); S.place(x, P[b] - [0, 0, .3])
    for i, b in enumerate(("armF", "armR")): S.place(motor(S, turning(r, b), tau[:, 2 + i], 3), P[b])
    for b in ("tipF", "tipR"): x = pa(LOUD["roll"] - 9) * np.minimum(smooth(S.rec(v), 960) / .5, 4) ** 1.2 * band(S.n, S.rng, 500, 3800, -2); S.place(x * down(S, b), P[b])
    # blows: a tyre or tip comes onto another stone, or lands
    for k, q in sorted(r.get("touch", {}).items()):
        a, b = k.split(" / "); a, b = (a, b) if a.startswith(("wheel", "cap", "tip")) else (b, a)
        if q[0] < .05 or not a.startswith(("wheel", "tip")) or a.endswith("i") or b.startswith("ball"): continue
        t = S.when(q[0]); n = min(int(q[0] * hz), len(v) - 1); y = np.zeros(S.n); part = a[:6] if a.startswith("wheel") else a[:4]; Z = B[part][:, 2]; fall = max(0.0, -(Z[n] - Z[max(0, n - 3)]) * hz / 3) if n else 0.0
        go = max(v[n], .05); db = 20 * np.log10(go / .5) * .8
        if a.startswith("wheel"): S.blow(y, t, ring([(58, .05, 1), (112, .035, .7), (205, .02, .4)], .3, S.rng, .25, .003), LOUD["stone"] + db + S.rng.uniform(-3, 1))
        else: S.blow(y, t, ring([(180, .03, .8), (430, .02, .7), (1150, .012, .5)], .2, S.rng, .8, .0008), LOUD["tip"] - 8 + max(db, 20 * np.log10(max(fall, .02) / .15)))
        S.place(y, P[part])
    # and what shakes the body, over what the stones do: a kerb, coming down
    _, dv, tt = speeds(r, B["base"][:, :3]); acc = np.r_[0, dv[:, 2] * hz, 0]; acc -= smooth(acc, 13); y = np.zeros(S.n); k = np.abs(acc)
    for i in range(3, len(k) - 1):
        if k[i] > 2 and k[i] == k[max(0, i - 5): i + 6].max(): S.blow(y, S.when(i / hz), ring([(41, .07, 1), (83, .05, .8), (150, .03, .4), (320, .015, .2)], .35, S.rng, .1, .004), LOUD["body"] + 20 * np.log10(k[i] / 4))
    S.place(y, P["base"])


def down(S, b):
    """1 while the tip b is on the ground, else 0."""
    on = np.zeros(S.n)
    for k, q in S.r.get("touch", {}).items():
        if b in k.split(" / "): on[(S.t >= S.when(q[0])) & (S.t <= S.when(q[1]))] = 1
    return smooth(on, 480)


def ball(S):
    """The football: the kick, the blow on the robot, its bounces, each with the change of its speed."""
    r = S.r; D = r.get("dyn", {}).get("ball0"); D = None if D is None else np.asarray(D, float).reshape(-1, 7)
    if D is None or len(D) < 3 or np.ptp(D[:, 0]) < .5: return
    hz = r["hz"]; _, dv, t = speeds(r, D[:, :3]); dv = np.linalg.norm(dv + np.c_[0 * t[2:], 0 * t[2:], 9.81 * (t[2:] - t[:-2]) / 2], axis=1); T = [t[i + 1] for i in range(1, len(dv) - 1) if dv[i] > 1.2 and dv[i] == dv[max(0, i - 3): i + 4].max()]; hits = [q[0] for k, q in r.get("touch", {}).items() if "ball" in k]
    for t in T:
        d = float(dv[max(0, int(round(t * hz)) - 2): int(round(t * hz)) + 1].max()); on = any(abs(t - h) < .05 for h in hits); t = min(hits, key=lambda h: abs(h - t)) if on else t; y = np.zeros(S.n)
        S.blow(y, S.when(t), ring([(172, .045, 1), (355, .03, .6), (610, .02, .35), (930, .012, .2)], .4, S.rng, .7, .0012), LOUD["ball"] + 20 * np.log10(d / 8))
        if on: S.blow(y, S.when(t) + .001, ring([(74, .09, 1), (131, .06, .7), (247, .03, .4)], .5, S.rng, .1, .004), LOUD["ball"] - 6 + 20 * np.log10(d / 8))      # the hollow shell answers
        i = min(int(t * hz), len(D) - 1); S.place(y, D[i, :3])


def feet(S):
    """People's steps: when and where verify.py saw a foot come down (out/verified.json). Heel, then the ball of the foot; louder when faster, every person another pair of shoes."""
    if not max((len(p) for p in S.r.get("people") or []), default=0): return
    f = os.path.join(FS.OUT, "verified.json"); v = (json.load(open(f)) if os.path.exists(f) else {}).get(S.s["id"], {}); now = FS.inputs(S.s)
    if v.get("feet") is None or any(v["made_of"].get(k) != now[k] for k in now if k.startswith("rec")): S.lacks.append("the steps of the people (verify.py has to look at this recording first)"); return
    for t, x, y, z, go, who in v["feet"]:
        a = S.when(t)
        if not -LEAD < a < S.t[-1]: continue
        g = np.random.default_rng(who * 97 + 5); hard = g.uniform(.3, 1); o = np.zeros(S.n); db = LOUD["step"] + 14 * np.log10(max(go, .3) / 1.3) + g.uniform(-3, 3) + S.rng.uniform(-2, 2); m = g.uniform(.85, 1.15)
        S.blow(o, a, ring([(95 * m, .018, .8), (240 * m, .012, .6), (900 * m, .006, .5 * hard), (2100 * m, .003, .35 * hard)], .12, S.rng, .5 + .5 * hard, .0006), db)
        S.blow(o, a + .13 / max(go, .5), .7 * ring([(80 * m, .02, .7), (190 * m, .012, .5)], .12, S.rng, .9, .004), db - 6); S.place(o, (x, y, z))


def place(S):
    """What the place itself sounds like, without the robot."""
    n, g = S.n, S.rng
    if S.studio:
        h = sum(w * np.sin(2 * np.pi * f * S.t + p) for f, w, p in ((50, .5, 0), (100, 1, 1), (150, .3, 2), (300, .2, 3))); [S.around(*(pa(LOUD["hum"]) * h for _ in "LR"))]; S.around(*(pa(LOUD["room"]) * band(n, g, 60, 700, -5) for _ in "LR")); return
    import wind
    tt = S.s["wind"] + S.kt; e = S.eye.mean(0); G = np.array([float(np.ravel(wind.gust(np.array([[e[0] + d, e[1] + 3, 3.0]]), t))[0]) for d in (-4, 4) for t in tt]).reshape(2, -1); G = [np.interp(S.t, S.kt, smooth(q, 5)) for q in G]      # left and right of the camera do not get a gust at the same moment
    S.around(*(pa(LOUD["wind"]) * q ** 3 * band(n, g, 45, 380, -5) for q in G)); S.around(*(pa(LOUD["leaves"]) * np.maximum(q, .3) ** 4 * (1 + .5 * np.abs(band(n, g, 1, 14))) * band(n, g, 1800, 7500, -2) for q in G))
    both = band(n, g, 35, 190, -4); S.around(*(pa(LOUD["town"]) * (.8 * both + .6 * band(n, g, 35, 260, -4)) for _ in "LR"))      # streets further off


def echo(S):
    """The place answers: the workshop with half a second of reverberation, the square with its house fronts."""
    g = np.random.default_rng(7 if S.studio else 8); m = int((.6 if S.studio else 1.0) * SR); t = np.arange(m) / SR; H = np.zeros((2, m))
    if S.studio: H = np.stack([band(m, g, 120, 5000, -2) for _ in "LR"]) * np.exp(-t / .075) * (t > .006) * .012
    else:
        H = np.stack([band(m, g, 150, 2500, -4) for _ in "LR"]) * np.exp(-t / .16) * (t > .045) * .0016
        for d, a in ((.048, .10), (.071, .08), (.093, .06), (.118, .05), (.163, .035)): H[g.integers(2), int(d * SR)] += a; H[:, int(d * SR) + 9] += a / 2
    k = 1 << int(np.ceil(np.log2(S.n + m))); dry = S.out.copy(); S.out = dry + np.fft.irfft(np.fft.rfft(dry.sum(0) / 2, k) * np.fft.rfft(H, k), k)[:, : S.n]


def make(F, s):
    S = Shot(F, s)
    if S.r is not None: robot(S); ball(S) if not S.studio else None; feet(S)
    echo(S); place(S); return S


def fold(x):
    """From Pa to the file: 45 dB SPL lies at FOLD, what is louder comes up by its share only; fast up, slow down; never over -1 dBFS."""
    k = SR // 200; m = x.shape[1] // k; L = np.sqrt(np.mean(x[:, : m * k].reshape(2, m, k) ** 2, (0, 2)) + 1e-14); L = np.maximum.reduce([np.roll(L, i) for i in (-1, 0, 1)]); db = 20 * np.log10(L / 2e-5); e = db.copy()
    for i in range(1, m): e[i] = db[i] if db[i] > e[i - 1] else e[i - 1] + (db[i] - e[i - 1]) * .035
    a, b = FOLD; gain = np.interp(np.arange(x.shape[1]), (np.arange(m) + .5) * k, a + (e - 45) * b - (e - 20 * np.log10(1 / 2e-5))); y = x * 10 ** (gain / 20); top = 10 ** (-1 / 20); return np.where(np.abs(y) > .6, np.sign(y) * (.6 + (top - .6) * np.tanh((np.abs(y) - .6) / (top - .6))), y)


def write(F, out, shots=None):
    """The track for these shots, one after the other as finish.py cuts them; 40 ms from one place into the next."""
    N = int(round(sum(s["n"] for s in shots) / F["fps"] * SR)); X = np.zeros((2, N + SR)); at = 0; f = int(.02 * SR)
    for s in shots:
        S = make(F, s); m = int(round(s["n"] / F["fps"] * SR)); i0 = int(LEAD * SR) - f; w = np.ones(m + 2 * f); r = np.sin(np.linspace(0, np.pi / 2, 2 * f)); w[: 2 * f] = r; w[-2 * f:] = r[::-1]; y = S.out[:, i0: i0 + m + 2 * f] * w
        a = at - f; lo = max(0, -a); X[:, a + lo: a + y.shape[1]] += y[:, lo:]; at += m; L = 20 * np.log10(np.sqrt(np.mean(y ** 2)) / 2e-5); print(f"  {s['id']:10s} {m / SR:5.2f} s, {L:4.0f} dB SPL at the camera" + "".join(f"; WITHOUT {x}" for x in S.lacks), flush=True)
    y = fold(X[:, :N]); e = int(.4 * SR); y[:, -e:] *= np.linspace(1, 0, e); y[:, : e // 4] *= np.linspace(0, 1, e // 4); os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True); wav = os.path.splitext(out)[0] + ".wav"
    with wave.open(wav, "wb") as h: h.setnchannels(2); h.setsampwidth(2); h.setframerate(SR); h.writeframes((np.clip(y.T, -1, 1) * 32767 + np.random.default_rng(0).uniform(-.5, .5, y.T.shape)).round().astype("<i2").tobytes())
    if not out.endswith(".wav"): subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", wav, "-b:a", "256k", out], check=True); os.remove(wav)
    print(f"wrote {out}: {N / SR:.1f} s, peak {20 * np.log10(np.abs(y).max()):.1f} dBFS, mean {20 * np.log10(np.sqrt(np.mean(y ** 2))):.1f} dBFS"); return out


def main():
    a = sys.argv[1:]; F = FS.film(); ids = a[2].split(",") if len(a) > 2 else [s["id"] for s in F["shots"]]; FS.known(ids, [s["id"] for s in F["shots"]]); write(F, a[1] if len(a) > 1 else os.path.join(FS.OUT, "film.wav"), [next(s for s in F["shots"] if s["id"] == i) for i in ids]); sys.exit(0)


if __name__ == "__main__": FS.checked(main)
