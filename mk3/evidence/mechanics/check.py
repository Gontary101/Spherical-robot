"""Verify retained evidence bytes, optionally against the original archives."""

from argparse import ArgumentParser
from hashlib import sha256
import json
from pathlib import Path
from zipfile import ZipFile


HERE = Path(__file__).resolve().parent
RECORD_SHA256 = "81879c546a4702bf34a8b6176c55dcbcc1c95c3d84730716a0435dfda5b5d9b7"
MASS_SOURCE = "GYRA-Dossier-35686.zip!GYRA-Mk3/mk3/out/mass_properties.json"


def verify(label, data, digest):
    if sha256(data).hexdigest() != digest:
        raise SystemExit(f"SHA-256 mismatch for {label}")


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--archives", type=Path, help="directory with the three GYRA ZIPs")
    parser.add_argument("--studies", type=Path, help="directory containing cad53, detent and peers")
    args = parser.parse_args()
    record = (HERE / "observations.json").read_bytes()
    verify("observations.json", record, RECORD_SHA256)
    sources = json.loads(record)["sources_sha256"]
    mass = (HERE / "mass_properties.json").read_bytes()
    verify("mass_properties.json", mass, sources[MASS_SOURCE])
    print("Verified both retained JSON files")
    count = 0
    for name, digest in sources.items():
        path, _, member = name.partition("!")
        if member and args.archives:
            with ZipFile(args.archives / path) as archive:
                verify(name, archive.read(member), digest)
        elif not member and args.studies:
            verify(name, (args.studies / path).read_bytes(), digest)
        else:
            continue
        count += 1
    if count:
        print(f"Verified {count} original files or archive members")


if __name__ == "__main__":
    main()
