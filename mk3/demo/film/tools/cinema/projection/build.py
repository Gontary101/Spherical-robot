"""Package an offline player for the exact Gravité film or its Atelier excerpt."""

import argparse
import base64
import hashlib
import importlib.util
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
EDITION = "4a5c28866ebe16c8b18a86141e1bb3e9680e871ba1ee970e55e568ffea74a97e"
DELIVER = "103f57adb475cf88c95a521b6a545102b8b10c6c74f8822fd8fb54f6de0c70d8"
CREDITS = "b929d4f5fc08e830e2446d5c1efab351886e14fb25a2bd17314e46c7746876c3"


def require(ok, why):
    if not ok:
        raise ValueError(why)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def read(path, expected=None):
    raw = Path(path).read_bytes()
    if expected:
        require(sha(raw) == expected, str(path))
    return raw


VTT = {
    "fr": "c4b07a1acf7d36efbbf2bdcc1bc599a06ec623577057d2557e5e188e4ec5920f",
    "en": "923ec0db1f827d44e15f6e0625a011922390f9c462826edf581511ebef5e173d",
}


def captions(cinema, shots, count):
    """Read only the two approved sidecars. Restore their half-open 24 fps spans."""
    def stamp(t):
        hh, mm, ss = t.split(":")
        return (int(hh) * 60 + int(mm)) * 60000 + int(ss.replace(".", ""))

    pairs = []
    for lang, digest in VTT.items():
        path = cinema / "subtitles" / "tracks" / f"GYRA-Mk3-Gravite.{lang}.vtt"
        header, *blocks = read(path, digest).decode("utf8").strip().split("\n\n")
        require(header == "WEBVTT" and len(blocks) == 33, "caption count")
        for i, block in enumerate(blocks):
            index, timing, text = block.split("\n", 2)
            a, arrow, b, *_ = timing.split()
            require(int(index) == i + 1 and arrow == "-->", "caption order")
            start, end = stamp(a), stamp(b)
            # The source builder rounds inwards to milliseconds at both ends.
            lo, hi = start * 24 // 1000, (end * 24 + 999) // 1000
            require((lo * 1000 + 23) // 24 == start and hi * 1000 // 24 == end,
                    "caption clock")
            if lang == "fr":
                require(any(s["start"] <= lo < hi <= s["start"] + s["frames"]
                            for s in shots), "caption crosses a cut")
                require(not pairs or pairs[-1]["end"] <= lo, "overlapping captions")
                pairs.append({"start": lo, "end": hi})
            require((pairs[i]["start"], pairs[i]["end"]) == (lo, hi), "track mismatch")
            pairs[i][lang] = text
    selected = [q for q in pairs if q["end"] <= count]
    require(len(selected) == (9 if count == 727 else 33), "caption coverage")
    return selected


def contract(cinema, journal):
    # Reuse the shipped timing and sheet checks. Never run rendering or delivery.
    edition = json.loads(read(cinema / "edition.json", EDITION))
    original = cinema / "deliver.py"
    read(original, DELIVER)
    spec = importlib.util.spec_from_file_location("deliver", original)
    mod = importlib.util.module_from_spec(spec)
    old = sys.dont_write_bytecode
    try:
        sys.dont_write_bytecode = True
        spec.loader.exec_module(mod)
    finally:
        sys.dont_write_bytecode = old
    notes = json.loads(read(HERE / "notices.json"))
    score = json.loads(read(journal, edition["sound_journal"]))
    require(
        score["assembly"] == edition["assembly"] and score["takes"] == edition["takes"],
        "sources",
    )
    require(score["master"]["sha256"] == edition["audio"], "master identity")
    require(list(mod.LENGTHS) == list(notes) == list(edition["shots"]), "shot list")
    require(
        edition["parts"] == 1261
        and edition["joints"] == 454
        and edition["cables"] == 35,
        "inventory",
    )
    chapters = mod.timing(score)
    require(
        [a for a, _, _ in chapters] == [0, 607, 727, 1459, 1843, 2275, 2534],
        "chapter cuts",
    )
    return mod, edition, score, notes, chapters


def sheet(mod, edition, shot, folder, draft):
    sid = shot["id"]
    jpg = folder / (sid + ".jpg")
    receipt = folder / (sid + ".json")
    if not (jpg.is_file() or receipt.is_file()) and draft:
        return None
    r = json.loads(read(receipt))
    mod.compare(edition, shot, r)
    data = read(jpg, r["sheet"])
    previews = [round(f * (shot["frames"] - 1)) for f in (0.12, 0.31, 0.52, 0.73, 0.88)]
    require(r["preview_frames"] == previews, "preview indices for " + sid)
    require(data.startswith(b"\xff\xd8") and data.endswith(b"\xff\xd9"), "JPEG " + sid)
    return {
        "image": "data:image/jpeg;base64," + base64.b64encode(data).decode("ascii"),
        "indices": [shot["start"] + i for i in previews],
        "sha256": r["sheet"],
    }


def pack(cinema, journal, sheets, out, atelier=False, draft=False, poster=False,
         cover=None, cover_sha256=None):
    require(out.suffix.lower() == ".html", "output must be an HTML file")
    mod, edition, score, notes, chapters = contract(cinema, journal)
    credits = read(cinema / "CREDITS.txt", CREDITS).decode()
    count = 727 if atelier else score["frames"]
    cuts = [q for q in score["shots"] if q["start"] < count]
    chapters = [
        {"name": t, "start": lo, "end": min(count, hi)}
        for lo, hi, t in chapters
        if lo < count
    ]
    require(
        len(cuts) == (8 if atelier else 22) and len(chapters) == (2 if atelier else 7),
        "cut length",
    )
    require(cuts[-1]["start"] + cuts[-1]["frames"] == count, "partial shot")
    plans = []
    missing = []
    for shot in cuts:
        sid = shot["id"]
        chapter = next(
            j for j, c in enumerate(chapters) if c["start"] <= shot["start"] < c["end"]
        )
        page = sheet(mod, edition, shot, sheets, draft)
        if not page:
            missing.append(sid)
        title, note = notes[sid]
        plans.append(
            {
                "id": sid,
                "start": shot["start"],
                "length": shot["frames"],
                "chapter": chapter,
                "title": title,
                "note": note,
                "sheet": page,
            }
        )
    payload = {
        "fps": 24,
        "frames": count,
        "width": 1920,
        "height": 1080,
        "chapters": chapters,
        "plans": plans,
        "captions": captions(cinema, score["shots"], count),
        "filename": "GYRA-Atelier.mp4" if atelier else "GYRA-Mk3-Gravite.mp4",
        "atelier": atelier,
        "draft": bool(missing),
        "credits": credits,
        "edition": EDITION,
        "journal": edition["sound_journal"],
    }
    text = (HERE / "index.html").read_text("utf8")
    css = (HERE / "style.css").read_text("utf8")
    js = (HERE / "player.js").read_text("utf8")
    if cover is not None or cover_sha256 is not None:
        from io import BytesIO
        from PIL import Image
        require(poster and cover and cover_sha256, "need --poster, --cover and --cover-sha256")
        raw = read(cover, cover_sha256)
        with Image.open(BytesIO(raw)) as im:
            require(im.format == "JPEG" and im.mode == "RGB" and im.getexif().get(274, 1) == 1
                    and im.size == ((1920, 1080) if atelier else (3840, 2160)), "cover format")
            im.load()
        payload["cover"] = "data:image/jpeg;base64," + base64.b64encode(raw).decode("ascii")
    if poster:
        require(plans[7]["sheet"], "The poster requires the home contact sheet")
        css += (HERE / "poster.css").read_text("utf8")
        js += (HERE / "poster.js").read_text("utf8")
    for key, value in {
        "TITLE": "GYRA Mk3 · Gravité" + (" · Atelier" if atelier else ""),
        "CSS": css,
        "JS": js,
        "MANIFEST": json.dumps(
            payload, separators=(",", ":"), ensure_ascii=False, allow_nan=False
        ).replace("<", r"\u003c"),
    }.items():
        token = "@@" + key + "@@"
        require(text.count(token) == 1, key)
        text = text.replace(token, value)
    data = text.encode("utf8")
    out.write_bytes(data)
    return {
        "filename": payload["filename"],
        "shots": len(cuts),
        "frames": count,
        "chapters": chapters,
        "poster": poster,
        "coverSHA256": cover_sha256,
        "captionsPerLanguage": len(payload["captions"]),
        "vttSources": VTT,
        "htmlBytes": len(data),
        "htmlSHA256": sha(data),
        "missing": missing,
        "sheets": {p["id"]: p["sheet"]["sha256"] for p in plans if p["sheet"]},
    }


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument(
        "cinema", type=Path, help="directory containing deliver.py and edition.json"
    )
    cli.add_argument("journal", type=Path, help="GYRA-Gravite-Master.json")
    cli.add_argument("sheets", type=Path, help="paired .jpg/.json segment records")
    cli.add_argument("out", type=Path)
    cli.add_argument(
        "--atelier", action="store_true", help="727-frame excerpt through deployment"
    )
    cli.add_argument(
        "--draft",
        action="store_true",
        help="allow absent sheets, label the browsing copy",
    )
    cli.add_argument(
        "--poster",
        action="store_true",
        help="show the workshop still until playback or a seek",
    )
    cli.add_argument("--cover", type=Path, help="home k87 JPEG, UHD for film or HD for Atelier")
    cli.add_argument("--cover-sha256", help="approved JPEG SHA-256")
    print(json.dumps(pack(**vars(cli.parse_args())), ensure_ascii=False, indent=2))
