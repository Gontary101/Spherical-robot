"""Reassemble the optional film town from local parts or Git history."""
import argparse
import array
import hashlib
import json
import lzma
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
# Pin the directory contents independently of commit IDs and tags.
SCENE_TREE = "c5219f87d68dd153cc90e0426fcc782d10e880a2"
# Same identity as worlds.campus in edition.json, also usable standalone.
SIZE = 1994348635
SHA256 = "2a188341f5823a24af3dc64e481dbbc499abf8d4a077b2fa339a9583b76a8cfa"
BLOCK = 4 << 20


def collect(directory, name, count, from_git):
    """Concatenate compressed parts without checking them into the worktree."""
    path = directory / name
    with path.open("wb") as target:
        for i in range(count or 1):
            part = f"{name}.{i:02}" if count else name
            if from_git:
                subprocess.run(["git", "cat-file", "blob", f"{SCENE_TREE}:{part}"],
                               cwd=HERE, stdout=target, check=True)
            else:
                with (HERE / part).open("rb") as source:
                    shutil.copyfileobj(source, target, BLOCK)
    return path


def assemble(directory, from_git):
    old_count, new_count = map(int, (HERE / "PARTS").read_text().split())
    instructions = collect(directory, "town_j8.pieces.xz", None, from_git)
    with lzma.open(instructions) as f:
        table = array.array("q", f.read())
    if sys.byteorder == "big":
        table.byteswap()
    k, remainder = divmod(len(table), 3)
    if remainder or min(table) < 0 or sum(table[:k]) + sum(table[2*k:]) != SIZE:
        raise ValueError("invalid J8 piece table")

    delta = collect(directory, "town_j8.new.xz", new_count, from_git)
    packed = collect(directory, "town_j7.blend.xz", old_count, from_git)
    base = directory / "base"
    with lzma.open(packed) as source, base.open("wb") as target:
        shutil.copyfileobj(source, target, BLOCK)
    packed.unlink()

    result = directory / "town_j8.blend"
    digest = hashlib.sha256()
    with base.open("rb") as old, lzma.open(delta) as new, result.open("wb") as out:
        for fresh, offset, length in zip(table[:k], table[k:2*k], table[2*k:]):
            old.seek(offset)
            for source, remaining in ((new, fresh), (old, length)):
                while remaining:
                    data = source.read(min(remaining, BLOCK))
                    if not data:
                        raise EOFError("incomplete scene data")
                    remaining -= len(data)
                    digest.update(data)
                    out.write(data)
        if new.read(1):
            raise ValueError("unexpected extra J8 data")

    if result.stat().st_size != SIZE or digest.hexdigest() != SHA256:
        raise ValueError("scene size or SHA-256 mismatch")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, nargs="?", default=HERE)
    parser.add_argument("--from-git", action="store_true", help="read the pinned scene directory from Git history")
    parser.add_argument("--force", action="store_true", help="replace an existing town_j8.blend")
    args = parser.parse_args()
    output = args.folder / "town_j8.blend"
    if os.path.lexists(output) and not args.force:
        parser.error(f"{output} already exists. Choose another folder or use --force.")
    edition = HERE.parents[1] / "film/tools/cinema/edition.json"
    if edition.is_file():
        campus = json.loads(edition.read_text(encoding="utf-8"))["worlds"]["campus"]
        if (campus["bytes"], campus["sha256"]) != (SIZE, SHA256):
            parser.error("edition.json disagrees with the pinned J8 identity")
    args.folder.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=args.folder) as temp:
        scene = assemble(Path(temp), args.from_git)
        if args.force:
            os.replace(scene, output)
        else:
            os.link(scene, output)  # Atomic publication without clobbering a concurrent writer.
    print("complete:", output)


if __name__ == "__main__":
    try:
        main()
    except subprocess.CalledProcessError:
        sys.exit("Scene data unavailable. See the Git fetch command in mk3/demo/world/scene/README.md.")
    except (OSError, EOFError, ValueError, lzma.LZMAError) as error:
        sys.exit(f"Cannot restore J8: {error}. See README.md for the required parts.")
