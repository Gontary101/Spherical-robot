"""Copy an exact development manifest into an unused private directory."""

import argparse
import hashlib
from pathlib import Path


def stage(sources, manifest, dest):
    materials = {}
    for line in manifest.read_text().splitlines():
        digest, name = line.split("  ", 1)
        if name in materials or Path(name).is_absolute() or ".." in Path(name).parts:
            raise ValueError("invalid manifest")
        for src in sources:
            path = src / name
            if path.is_file():
                data = path.read_bytes()
                if hashlib.sha256(data).hexdigest() == digest:
                    materials[name] = data
                    break
        if name not in materials:
            raise ValueError(f"No matching copy for {name}")
    if not materials:
        raise ValueError("empty manifest")
    dest.mkdir(mode=0o700, parents=True, exist_ok=False)
    for name, data in materials.items():
        path = dest / name
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("xb") as f:
            f.write(data)
    print(f"staged {len(materials)} files")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("manifest", type=Path)
    p.add_argument("dest", type=Path)
    p.add_argument("sources", nargs="+", type=Path)
    args = p.parse_args()
    stage(args.sources, args.manifest, args.dest)
