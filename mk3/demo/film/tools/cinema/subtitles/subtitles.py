"""Frame-bound sidecar captions for Gravité. Never opens a film for writing."""

import argparse
import hashlib
import itertools
import json
import re
import subprocess
import unicodedata
from pathlib import Path

HERE = Path(__file__).resolve().parent
JOURNAL = "a6edb829f43188e52528beec02849ac315699b05d5583c2133d85c6681997fb3"
RATE = 24
FRAMES = 3043
ROOT = "GYRA-Mk3-Gravite"
CHAPTERS = {
    "r_parts": ("Conception", "Design"),
    "home": ("Déploiement", "Deployment"),
    "wide": ("Navigation", "Navigation"),
    "rolling": ("Équilibre", "Balance"),
    "ramp": ("Franchissement", "Climbing"),
    "push": ("Stabilité", "Stability"),
    "cafe": ("En ville", "In town"),
}


def require(ok, why):
    if not ok:
        raise ValueError(why)


def read(path, sha=None):
    data = path.read_bytes()
    if sha:
        require(
            hashlib.sha256(data).hexdigest() == sha, "unexpected input " + path.name
        )
    return json.loads(data)


def clock(ms, separator="."):
    s, f = divmod(ms, 1000)
    m, s = divmod(s, 60)
    h, m = divmod(m, 60)
    return f"{h:02}:{m:02}:{s:02}{separator}{f:03}"


def timing(a, b):
    # Round inwards, so neither end can spill across the source edit.
    return (a * 1000 + RATE - 1) // RATE, b * 1000 // RATE


def timeline(journal, content):
    require((journal["fps"], journal["frames"]) == (RATE, FRAMES), "unexpected film")
    shots = journal["shots"]
    require(
        len(shots) == 22 and [s["id"] for s in shots] == list(content), "shot order"
    )
    follow = next(s for s in shots if s["id"] == "lane")
    require(follow["source"] == "follow_leg4", "cooperative test required")
    people = next(s for s in shots if s["id"] == "people")
    require(people["source"] == "round_people" and people["from_s"] == 4.75,
            "pedestrian take")
    require(content["people"][2][1] == [
        112, 156, "« Contournement d’un piéton »", "“Going around a pedestrian”"
    ], "pedestrian message")
    require(journal["samples"] == FRAMES * 2000 and journal["master"]["sample_rate"] == 48000
            and journal["master"]["duration_samples"] == FRAMES * 2000, "master clock")
    k = 0
    cues = []
    prev_end = -10
    for shot in shots:
        name = shot["id"]
        fr, en, items = content[name]
        require(
            k == shot["start"] and shot["frames"] > 0 and fr and en and items,
            "edit " + name,
        )
        require(shot["sample_in"] == k * 2000
                and shot["sample_out_exclusive"] == (k + shot["frames"]) * 2000,
                "audio cut " + name)
        for a, b, *lines in items:
            require(
                type(a) is int and type(b) is int and 0 <= a < b <= shot["frames"],
                "cut " + name,
            )
            require(
                len(lines) == 2 and k + a >= prev_end + 2, "languages or gap " + name
            )
            first, last = timing(k + a, k + b)
            require(1800 <= last - first <= 6000, "duration " + name)
            for x in lines:
                require(
                    isinstance(x, str) and unicodedata.normalize("NFC", x) == x,
                    "invalid text",
                )
                require(
                    not any(c in x for c in "<>{}\t\r") and "-->" not in x, "markup"
                )
                require(
                    1 <= len(x.split("\n")) <= 2
                    and all(y == y.strip() and 0 < len(y) <= 37 for y in x.split("\n")),
                    "line " + name,
                )
                require(
                    len(x) * 1000 <= 16 * (last - first),
                    "reading speed " + name + " " + x,
                )
            cues.append((name, first, last, *lines))
            prev_end = k + b
        k += shot["frames"]
    require(k == FRAMES and len(cues) == 33, "incomplete film")
    return cues


def parse_srt(text):
    blocks = text.strip().replace("\r\n", "\n").split("\n\n")
    cues = []
    for i, block in enumerate(blocks, 1):
        number, times, words = block.split("\n", 2)
        require(int(number) == i, "cue index")
        require(
            re.fullmatch(r"\d\d:\d\d:\d\d,\d{3} --> \d\d:\d\d:\d\d,\d{3}", times),
            "timecode",
        )
        cues.append((times, words))
    return cues


def roundtrip(path, expected):
    out = subprocess.run(
        [
            "ffmpeg",
            "-v",
            "error",
            "-nostdin",
            "-i",
            str(path),
            "-map",
            "0:s:0",
            "-c:s",
            "srt",
            "-f",
            "srt",
            "pipe:1",
        ],
        check=True,
        capture_output=True,
    )
    require(not out.stderr, "decoder errors")
    result = parse_srt(out.stdout.decode("utf-8-sig"))
    require(result == expected, "loss on FFmpeg import " + path.name)
    return len(result)


def build(journal, dest):
    record = read(journal, JOURNAL)
    content = read(HERE / "cues.json")
    cues = timeline(record, content)
    dest.mkdir(exist_ok=False, parents=True)
    info = {
        "journal": JOURNAL,
        "frames": FRAMES,
        "fps": RATE,
        "shots": len(content),
        "cues_per_language": len(cues),
        "chapters": len(CHAPTERS),
        "shortest_ms": min(b - a for _, a, b, *_ in cues),
        "longest_ms": max(b - a for _, a, b, *_ in cues),
        "minimum_gap_ms": min(n[1] - p[2] for p, n in itertools.pairwise(cues)),
        "ffmpeg": subprocess.check_output(
            ["ffmpeg", "-version"], text=True
        ).splitlines()[0],
        "languages": {},
    }
    for lang, code in enumerate(("fr", "en")):
        vtt = ["WEBVTT", ""]
        srt = []
        txt = [
            "GYRA Mk3 · Gravité",
            ("Simulation numérique", "Digital simulation")[lang],
            "",
        ]
        ref = []
        chapter = 0
        previous = ""
        for index, (name, start, end, *texts) in enumerate(cues, 1):
            text = texts[lang]
            options = (
                "line:5% position:74% size:48% align:center"
                if name == "lane"
                else "line:5% align:center"
            )
            vtt += [str(index), f"{clock(start)} --> {clock(end)} {options}", text, ""]
            times = f"{clock(start, ',')} --> {clock(end, ',')}"
            ref.append((times, text))
            srt += [str(index), times, text, ""]
            if previous != name:
                if name in CHAPTERS:
                    chapter += 1
                    txt.extend(
                        ["", f"{chapter:02}   {CHAPTERS[name][lang].upper()}", ""]
                    )
                shot = next(s for s in record["shots"] if s["id"] == name)
                txt.extend(
                    [
                        f"{clock(timing(shot['start'], FRAMES)[0])[3:]}   {content[name][lang]}"
                    ]
                )
                previous = name
            txt.extend(
                [
                    "   "
                    + text.replace("\n", " · " if name in ("r_parts", "end") else " ")
                ]
            )
        stats = {
            "max_cps": max(len(t[lang]) * 1000 / (b - a) for _, a, b, *t in cues),
            "max_line": max(
                len(x) for *_, f, e in cues for x in (f, e)[lang].splitlines()
            ),
            "verified": {},
        }
        for ext, rows in (("vtt", vtt), ("srt", srt), ("txt", txt)):
            path = dest / f"{ROOT}.{code}.{ext}"
            path.write_bytes(("\n".join(rows) + "\n").encode())
            stats["verified"][ext] = {
                "sha256": hashlib.sha256(path.read_bytes()).hexdigest()
            }
            if ext != "txt":
                stats["verified"][ext]["ffmpeg_identical_cues"] = roundtrip(path, ref)
        info["languages"][code] = stats
    print(json.dumps(info, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("journal", type=Path)
    cli.add_argument("dest", type=Path, help="new output directory")
    args = cli.parse_args()
    build(args.journal, args.dest)
