"""Cross-check a prepared Gravité edition, without rendering or writing into it."""

import argparse
import hashlib
import json
import os
import sys
import subprocess
from types import ModuleType
from title_check import simulate
from pathlib import Path

from subtitles import HERE, JOURNAL, read, require, timeline

INPUTS = "1596d8c7e1a3268251e42d13e5843d59ac8e09928ac8903df8813632cb5dce7d"
EDITION = "4a5c28866ebe16c8b18a86141e1bb3e9680e871ba1ee970e55e568ffea74a97e"


def digest(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def inspect(root, cinema, journal):
    score = read(journal, JOURNAL)
    edition = read(cinema / "edition.json", EDITION)
    require(
        edition["sound_journal"] == JOURNAL and edition["takes"] == score["takes"]
        and edition["assembly"] == score["assembly"]
        and edition["audio"] == score["master"]["sha256"]
        and edition["parts"] == 1261
        and digest(cinema / "plan.json") == edition["models"]["camera_edit"]
        and edition["models"]["camera_edit"] == score["assembly"]["film.json"],

        "identity",
    )
    require(digest(cinema / "inputs.sha256") == INPUTS, "source manifest")
    table = {
        p: h
        for h, p in (
            s.split(None, 1)
            for s in (cinema / "inputs.sha256").read_text().splitlines()
        )
    }
    base = "mk3/demo/film/"
    for name in (
        "guide.json",
        base + "film.json",
        base + "tools/film_robot.json",
        base + "filmspec.py",
        base + "actor_clock.py",
    ):
        require(digest(root / name) == table[name], "source " + name)
    require(
        digest(cinema / "words.py") == edition["scripts"]["typography"], "French titles"
    )
    for key, name in (("library", "desk"), ("paving", "wide")):
        require(edition[key]["scope"] == [name] and
                digest(cinema / (key + ".patch")) == edition[key]["patch"], key + " set")
    for patch, h in edition["crowd"]["patches"].items():
        require(digest(cinema / patch) == h, "crowd patch " + patch)
    require(set(edition["crowd"]["scope"]) == {"people","kerb_low","wide","cafe","desk","sense"},
            "crowd selection")
    require(edition["gait"]["scope"] == ["lane"] and edition["shots"]["lane"]["track"],
            "market selection")
    require(digest(cinema / "walk.patch") == edition["gait"]["patch"]
            and digest(cinema / "lane.patch") == edition["gait"]["program_patch"],
            "market patch")
    require(len(score["takes"]) == 14, "distinct takes")
    for take, h in score["takes"].items():
        require(digest(root / "mk3/demo/rec" / (take + ".json")) == h, "take " + take)
    os.environ["ROBOT"] = str(root / "robot")
    os.environ.pop("FILM", None)
    sys.path[:0] = [str(root / base), str(cinema)]
    import filmspec as fs
    import words

    # The release plan already combines the six crowd shots and the market camera.
    survey = fs.film(cinema / "plan.json")
    patch = subprocess.run(
        ["patch", "-s", "--fuzz=0", "--batch", "-o", "-", str(cinema / "words.py")],
        input=(cinema / "people_words.patch").read_bytes(),
        capture_output=True, check=True,
    ).stdout
    require(hashlib.sha256(patch).hexdigest() == edition["scripts"]["people_typography"],
            "pedestrian title variant")
    people_words = ModuleType("people_words")
    exec(compile(patch, "people_words.py", "exec"), people_words.__dict__)
    content = read(HERE / "cues.json")
    timeline(score, content)
    require([s["id"] for s in survey["shots"]] == list(content), "film edit")
    proof = {}
    for s, record in zip(survey["shots"], score["shots"], strict=True):
        name = s["id"]
        if name == "lane":
            s.update(read(root / "guide.json"))
            s.update(id="lane", overlays=[])
            s["camera"].update(pos=[12.65, 26.8, 5.25], lens={"k":[[0,35.6],[.26,35.6],[1,39.5]]})
        require(s["camera"] == record["camera"], "camera " + name)
        require(s["scene"] == edition["shots"][name]["scene"], "world " + name)
        require(
            (name, s["start"], s["n"], s["rec"], s["speed"])
            == (
                record["id"],
                record["start"],
                record["frames"],
                record["source"],
                record["speed"],
            )
            and abs(s["from"] - record["from_s"]) < 1.0e-10,
            "cut " + name,
        )
        titles = people_words if name == "people" else words
        changes, errors = simulate(titles, fs, survey, s, edition["parts"])
        require(not errors, f"overlay {name}: {errors[:1]}")
        title, body = titles.CAPTIONS[name]
        title = {
            "home": "Sortie des bras",
            "people": "Piétons",
            "push": "Impact du ballon",
        }.get(name, title)
        require(content[name][0] == title, "caption " + name)
        require(any(title in labels for _, labels in changes), "title absent " + name)
        out = proof[name] = {
            "overlay_frames_checked": s["n"],
            "typography": edition["scripts"]["people_typography" if name == "people" else "typography"],
            "from_s": s["from"],
            "start": s["start"],
            "frames": s["n"],
            "source": s["rec"],
            "title": title,
            "second_line": body.format(parts="1 261"),
        }
        if name.startswith("r_") or name == "end":
            continue
        r = fs.shot_rec(s)
        if name == "push":
            hit = (r["info"]["hit"] - s["from"]) * 24
            require(21 < hit < 22, "ball contact")
            out["contact_local_frame"] = hit
        if name == "getup":
            require(
                s["rec"] == "getup" and s["rec"] != proof["push"]["source"],
                "different take",
            )
        if s.get("say"):
            messages = []
            for frame in range(s["n"]):
                key = fs.latest(r["say"], fs.rec_time(survey, s, frame) * r["hz"])
                msg = titles.MESSAGES[key]
                if not messages or msg != messages[-1][1]:
                    messages.append([frame, msg])
            for begin, end, fr, en in content[name][2]:
                if "«" in fr:
                    quote = fr.split("«")[1].split("»")[0].strip()
                    require(all(quote in fs.latest(changes, frame) for frame in range(begin,end)),
                            "timed quote " + name)
            out["dynamic_second_line"] = messages
        if s.get("telemetry"):
            (q,) = s["telemetry"]
            start = fs.rec_time(survey, s, 0)
            values = []
            for frame in range(s["n"]):
                v = fs.telemetry(r, fs.rec_time(survey, s, frame), q["v"], start)
                shown = words.decimal(v, q.get("digits", 1))
                if 0 < frame < s["n"]-1:
                    labels = fs.latest(changes, frame)
                    require(labels[-2:] == [q["unit"], shown], "overlay readout " + name)
                if not values or shown != values[-1][1]:
                    values.append([frame, shown])
            out["meter"] = q["v"]
            out["unit"] = q["unit"]
            out["readout_changes_local_frame"] = values
    require(
        [71, "Contrôle des deux côtés"] in proof["zebra"]["dynamic_second_line"],
        "crossing",
    )
    require(
        proof["people"]["dynamic_second_line"] == [[0, "Trajet le plus rapide"],
              [112, "Contournement d’un piéton"], [156, "Trajet le plus rapide"]]
        and proof["people"]["from_s"] == 4.75,
        "pedestrians",
    )
    for name, i, expected in (
        ("rolling", 0, "2,0"),
        ("rolling", 2, "0,0"),
        ("stairs", 2, "0,89"),
        ("ramp", 1, "0,47"),
    ):
        begin, end, fr, en = content[name][2][i]
        require(expected in fr and expected.replace(",", ".") in en, "caption quantity")
        values = proof[name]["readout_changes_local_frame"]
        require(
            fs.latest(values, end - 1) == expected
            and (name == "ramp" or fs.latest(values, begin) == expected),
            "timed readout",
        )
    require(
        "Autre essai" in content["getup"][2][0][2]
        and "separate test" in content["getup"][2][0][3],
        "separate tests",
    )
    require(
        "Essai coopératif" in content["lane"][2][1][2]
        and "Cooperative test" in content["lane"][2][1][3],
        "cooperation",
    )
    require(sum(s["overlay_frames_checked"] for s in proof.values()) == 3043, "overlay total")
    return {"edition": EDITION, "journal": JOURNAL, "audio": edition["audio"], "shots": proof}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("prepared_root", "cinema", "journal"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    print(
        json.dumps(
            inspect(args.prepared_root.resolve(), args.cinema.resolve(), args.journal),
            indent=2,
            ensure_ascii=False,
        )
    )
