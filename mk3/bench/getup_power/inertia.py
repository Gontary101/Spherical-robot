"""Build the separate b30959c CAD inertia sensitivity experiment.

The two model digests are fixed independently. Never accept a caller's
arbitrary mass file or insert this sensitivity snapshot into the film.
"""
import argparse
import hashlib
import json
from pathlib import Path

import prepare

GUIDED_MODEL = "976d8630e31e06911fccfe7f4522036804fa685550e297dc1772b928aa375459"
SNAPSHOT = "e2ece4dbf256cfd2dfd9b8f824cde2c268adbad43527691fefb6151599aa3522"
P60_PATCH = "419325e82376b986e0206b74f27e9e20587179bbc735a64fa18a75f59ecee6f1"
CAD_TABLE = "15f3c9d0ed51b064f0862a77fa128e7ed0118283b7b313ed6a4f5e91f3116a30"
CAD_MODEL = "a683341e212f987e529eb481706e756afd0b1c0e5a29be448ff77d30ae83febd"


def build(src, masses, target):
    text = prepare.expected(src / "sim/model.py", GUIDED_MODEL)
    snapshot = prepare.expected(src / "bench/getup/snapshot.py", SNAPSHOT)
    body = masses.read_bytes()
    if hashlib.sha256(body).hexdigest() != CAD_TABLE:
        raise ValueError("expected the b30959c CAD mass export")
    table = json.loads(body)
    robot = table.pop("robot")
    if abs(sum(v["mass"] for v in table.values()) - robot["mass"]) > 1e-10:
        raise ValueError("mass balance")
    label = 'MASSES = "CAD b30959c 35.686142 kg, independent inertia sensitivity only"'
    change = label + "\nMASS = " + json.dumps(table, indent=2, allow_nan=False)
    model = text[:text.index("MASSES =")] + change + text[text.index("\n}", text.index("MASS =")) + 2:]
    if hashlib.sha256(model.encode()).hexdigest() != CAD_MODEL or snapshot.count(GUIDED_MODEL) != 1:
        raise ValueError("unexpected simulation source")
    prepare.prepare(src, target, "p60")
    prepare.expected(target / "bench/getup/braked.patch", P60_PATCH)
    (target / "sim/model.py").write_text(model)
    (target / "bench/getup/snapshot.py").write_text(snapshot.replace(GUIDED_MODEL, CAD_MODEL))
    prepare.expected(target / "sim/model.py", CAD_MODEL)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mk3", type=Path, help="pristine guided b30959c")
    parser.add_argument("masses", type=Path, help="b30959c mass_properties.json from to_sim")
    parser.add_argument("dest", type=Path, help="new directory outside the guided tree")
    args = parser.parse_args()
    build(args.mk3.resolve(), args.masses.resolve(), args.dest.resolve())
