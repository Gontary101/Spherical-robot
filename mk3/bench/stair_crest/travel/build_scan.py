"""Build an instrumented replay without changing the original worker."""

import argparse
import hashlib
import shutil
from pathlib import Path

import build_travel

HERE = Path(__file__).resolve().parent
SCAN_SHA = "25f8211de6b5685303a29569592483d020f1ce66d62701dd551c9133a6a9abad"
WORKER_SHA = "bb215dc0994b41a1380303ce1d4173b772ba8c1773ece72b74629a502788fe2b"

EDITS = (
    ("import meter", "import meter, support_scan, gzip, shutil"),
    (
        " return dict(audit=meter.measure",
        " return dict(support=support_scan.scan(r,f),audit=meter.measure",
    ),
    (
        "open('results.out','w') as stream:",
        "open('results.out','w') as stream, open('support.out','w') as details:",
    ),
    (
        "   print(json.dumps(result,allow_nan=False)",
        "   extra=result.pop('support')\n   extra.update(label=result['label'],seed=result['seed'])\n   print(json.dumps(extra,separators=(',',':'),allow_nan=False),file=details,flush=True)\n   print(json.dumps(result,allow_nan=False)",
    ),
    (
        " Path('done').touch()",
        " for path in ('support.out','results.out'):\n  with open(path,'rb') as raw, gzip.open(path+'.gz','wb',compresslevel=3) as out:\n   shutil.copyfileobj(raw,out)\n Path('done').touch()",
    ),
)


def instrument(source):
    for old, new in EDITS:
        if source.count(old) != 1:
            raise ValueError(f"unrecognized worker at {old}")
        source = source.replace(old, new)
    compile(source, "support_worker.py", "exec")
    if hashlib.sha256(source.encode()).hexdigest() != WORKER_SHA:
        raise ValueError("unexpected worker digest")
    return source


def build(dest, revision=build_travel.DEFAULT):
    if (
        hashlib.sha256((HERE / "support_scan.py.in").read_bytes()).hexdigest()
        != SCAN_SHA
    ):
        raise ValueError("unexpected measurement program")
    worker = instrument((HERE / "worker.py").read_text())
    folder = build_travel.build(dest, revision=revision)
    (folder / "support_worker.py").write_text(worker)
    shutil.copyfile(HERE / "support_scan.py.in", folder / "support_scan.py")
    return folder


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument(
        "--revision",
        type=int,
        choices=build_travel.STAGES,
        default=build_travel.DEFAULT,
    )
    args = parser.parse_args()
    print(build(args.directory, args.revision))
