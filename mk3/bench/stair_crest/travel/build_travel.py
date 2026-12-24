"""Reproduce the delay-aware controller and its 2 ms telemetry in a private bench."""
from pathlib import Path
import argparse
import json
import sys
import tempfile
import subprocess
import shutil

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import build as crest
import meter

LOCK = json.loads((HERE / 'lock.json').read_text())


def verify(dest):
    if json.loads((dest / 'manifest.json').read_text()) != crest.MANIFEST:
        raise ValueError('base manifest changed')
    crest.check_files(dest, crest.MANIFEST['reference'] | crest.MANIFEST['changes'] | LOCK)
    return dest


def build(dest):
    dest = dest.resolve()
    if dest.exists():
        raise FileExistsError(dest)
    with tempfile.TemporaryDirectory(dir=dest.parent) as tmp:
        work = crest.build(Path(tmp) / 'bench')
        for change in ('dual', 'project', 'rear', 'pending'):
            src = (HERE / (change + '.patch.in')).read_text().replace('@SPACE@', ' ')
            subprocess.run(['patch', '--batch', '--forward', '--fuzz=0', '--silent', '-p1'],
                           input=src.encode(), cwd=work, check=True)
        roll = work / 'roll.py'
        roll.write_text(meter.instrument(roll.read_text()))
        for name in ('meter.py', 'worker.py', 'jobs.json'):
            shutil.copyfile(HERE / name, work / name)
        verify(work)
        work.replace(dest)
    return dest


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--verify', action='store_true')
    args = parser.parse_args()
    print((verify if args.verify else build)(args.directory))
