"""Reproduce the published Gravité HTML using its JPEGs and the film receipts.

The HTML and ZIP are treated as data. The only code run is from this checkout.
No renderer, source EXRs, MP4, network connection or write to the originals
is needed. The output lives in a temporary directory for the comparison.
"""

import argparse
import base64
import hashlib
import json
from pathlib import Path
import tempfile
import zipfile

import build

CINEMA = Path(__file__).resolve().parents[1]
ARCHIVE = "4418c9c19e7e6949e3e12b7ad3f1eded72e85d4cae7aa4c8afa776c74654c389"
COVER = "80c28b6f26dd806d0814aa78bb9d043a18a9d8767f6ecfb6df595b43d91769b5"
PLAYER = "GYRA-Mk3-Gravite.html"
PREFIX = "GYRA-Controle-film/"


def jpeg(uri, expected):
    kind, body = uri.split(",", 1)
    build.require(kind == "data:image/jpeg;base64", "JPEG data URL")
    image = base64.b64decode(body, validate=True)
    build.require(build.sha(image) == expected, "JPEG digest")
    return image


def manifest(html):
    before, marker, tail = html.decode("utf8").partition("\nconst film=")
    build.require(before and marker, "missing player data")
    data, end = json.JSONDecoder().raw_decode(tail)
    build.require(tail[end:end + 2] == ";\n", "player data boundary")
    build.require(not data["atelier"] and not data["draft"], "full edition required")
    return data


def rebuild(player, archive):
    with archive.open("rb") as stream:
        digest = hashlib.file_digest(stream, "sha256").hexdigest()
        build.require(digest == ARCHIVE, "expected the published GYRA-Controle-film.zip")
        with zipfile.ZipFile(stream) as book, tempfile.TemporaryDirectory() as work:
            return compare(player, book, Path(work))


def compare(player, book, work):
    def read(name):
        return book.read(PREFIX + name)

    lines = read("documents/GYRA-Gravite.sha256").decode("utf8").splitlines()
    expected, = [line.split("  ")[0] for line in lines if line.endswith("  " + PLAYER)]
    original = build.read(player, expected)
    data = manifest(original)
    journal = work / "sound.json"
    journal.write_bytes(read("documents/GYRA-Gravite-Master.json"))
    cover = work / "poster.jpg"
    cover.write_bytes(jpeg(data["cover"], COVER))
    cuts = work / "cuts"
    cuts.mkdir()
    # Resolve filenames from the pinned journal. The HTML supplies only the images.
    shots = json.loads(journal.read_bytes())["shots"]
    for shot, plan in zip(shots, data["plans"], strict=True):
        sid = shot["id"]
        build.require(plan["id"] == sid, "shot order")
        receipt = read(f"cuts/{sid}.json")
        sheet = jpeg(plan["sheet"]["image"], json.loads(receipt)["sheet"])
        (cuts / f"{sid}.json").write_bytes(receipt)
        (cuts / f"{sid}.jpg").write_bytes(sheet)

    dest = work / PLAYER
    report = build.pack(CINEMA, journal, cuts, dest, poster=True, cover=cover, cover_sha256=COVER)
    build.require(dest.read_bytes() == original, "reconstructed player differs from release")
    return {
        "htmlSHA256": report["htmlSHA256"],
        "coverSHA256": report["coverSHA256"],
        "shots": report["shots"],
        "stills": sum(len(plan["sheet"]["indices"]) for plan in data["plans"]),
        "captionsPerLanguage": report["captionsPerLanguage"],
        "bytes": len(original),
    }


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("player", type=Path, help=PLAYER)
    cli.add_argument("archive", type=Path, help="GYRA-Controle-film.zip")
    args = cli.parse_args()
    print(json.dumps(rebuild(args.player, args.archive)))
