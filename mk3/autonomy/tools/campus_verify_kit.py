"""Rebuild the independently frozen campus25 development verifier from its inputs.

Read the archived ZIP, manifest and two verifier sources by digest. No
simulation is executed. Do not copy current working-tree modules over the
frozen recorder or controller. The underlying SHA-256 index is independent
of ZIP compression details.
"""
import argparse
import hashlib
from io import BytesIO
from pathlib import Path
import subprocess
import zipfile


ROOT = Path(__file__).resolve().parents[3]
ARCHIVE = "8677b5a58cd8c463251614b0e9ac57a34513ab106cbf98fbe57e99889a1813ca"
REFERENCE = "f739a8ebc84d6acab31b8773b9bdcc392a048b5747042118f489415c10c20216"
# Pin the original tools directory independently of commit IDs and tags.
VERIFIER_TREE = "45aaf24d46d5a7f799801f0451882d8719f09d33"
INDEX = "62f1ce5964aa16dbf7f68f65034f50735f8e8ffebc05381e5b43752309e0bdc9"
MODULES = ("campus_balance.py", "campus_barrier.py", "campus_cadence.py", "campus_clock.py",
           "campus_contacts.py", "campus_extract.py", "campus_flight.py", "campus_impulse.py",
           "campus_replay.py", "campus_report.py", "campus_round.py", "cutrec.py")


def digest(data):
    return hashlib.sha256(data).hexdigest()


def build(archive, reference):
    if digest(archive) != ARCHIVE or digest(reference) != REFERENCE:
        raise ValueError("use campus25.zip and the original two-start daily41 manifest")
    with zipfile.ZipFile(BytesIO(archive)) as source:
        parts = {k: source.read("mk3/autonomy/tools/"+k) for k in MODULES}
        parts["contact_log.py"] = source.read("mk3/autonomy/contact_log.py")
    parts["manifest.json"] = reference
    for name in ("campus_daily_proof.sh", "campus_sweep.py"):
        item = VERIFIER_TREE + ":" + name
        path = ROOT/"mk3"/"autonomy"/"tools"/name
        try:
            parts[name] = subprocess.check_output(["git", "show", item], cwd=ROOT, stderr=subprocess.PIPE)
        except (FileNotFoundError, subprocess.CalledProcessError):
            # A source distribution can reproduce the kit without the Git
            # object if and only if its verifier bytes pass the same index.
            parts[name] = path.read_bytes()
    index = "".join(f"{digest(blob)}  {k}\n" for k, blob in sorted(parts.items())).encode()
    if digest(index) != INDEX:
        raise ValueError("verifier source index does not match the independent reference")
    parts["KIT.SHA256"] = index
    buf = BytesIO()
    with zipfile.ZipFile(buf, "w") as out:
        for name, blob in sorted(parts.items()):
            out.writestr(zipfile.ZipInfo(name), blob, compress_type=zipfile.ZIP_DEFLATED)
    return buf.getvalue()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    saved = build(args.archive.read_bytes(), args.manifest.read_bytes())
    with args.output.open("xb") as f:
        f.write(saved)
    print("KIT.SHA256", INDEX)
    print("archive", digest(saved))


if __name__ == "__main__":
    main()
