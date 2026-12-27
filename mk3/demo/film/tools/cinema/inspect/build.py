"""Bundle the verified assembly as a single offline viewer. No network access."""
import argparse
import base64
import gzip
import hashlib
import json
from pathlib import Path
import tempfile

HERE = Path(__file__).resolve().parent
FULL_SHA = '8fa3ef595b425b7f323d47e3a6ff3b2e9baa39628e571889cd5a45e5e6f4f20c'
META_SHA = 'd91b9e2096255a762f9417bbbe991ab673deb346e45c0939e78f6bb182495d0b'
LIGHT_META = 'f5ef7b0afc364891eb03a34b26313efd81fc55fed370fbfd05ef79b59f40e7e5'
MOTION_TABLE = '0af5ebcf1fc1c2fb5b10dadd5c89dede42d3e3e6fd0677f6f4e17baaa16b6f97'


def need(value, message):
    if not value:
        raise ValueError(message)


def digest(path):
    with gzip.open(path) as file:
        return hashlib.file_digest(file, 'sha256').hexdigest()


def read(path):
    with gzip.open(path) as file:
        return json.load(file)


def encode(path):
    return base64.b64encode(path.read_bytes()).decode('ascii') if path else ''


def main(args):
    full, reduced = args.export, args.preview
    if args.light:
        meta, data = reduced/'preview.json.gz', reduced/'preview.bin.gz'
        motion, table = None, None
    else:
        meta, data = full/'manifest.json.gz', full/'robot.bin.gz'
        motion, table = reduced/'motion.bin.gz', reduced/'motion.json.gz'
    need(digest(full/'manifest.json.gz') == META_SHA, 'manifest')
    original = read(full/'manifest.json.gz')
    need(original['sha256'] == FULL_SHA, 'source fingerprint')
    if args.light:
        need(digest(meta) == LIGHT_META, 'preview manifest')
    else:
        need(digest(table) == MOTION_TABLE, 'motion table')
    model = read(meta)
    for k in ('objects', 'groups', 'parts', 'frameBounds', 'joints', 'links',
              'deformableCables', 'groupCount', 'frameCount'):
        need(model[k] == original[k], k)
    need(model['frameCount'] == 216 and len(model['objects']) == 1491 and
         len(model['parts']) == 1261 and len(model['deformableCables']) == 35, 'edition')
    need(model['sha256'] == digest(data), 'geometry')
    if not args.light:
        index = read(table)
        need(index['sha256'] == digest(motion), 'motion geometry')
        need(index['source'] == model['sha256'] == FULL_SHA, 'motion source')
        need(len(index['meshes']) == len(model['meshes']), 'incomplete preview')
    code = (HERE / 'scene.js').read_text()
    style = (HERE / 'style.css').read_text()
    need('</script' not in code.lower() and '</style' not in style.lower(), 'embedded markup')
    template = (HERE / 'index.html').read_text()
    template = template.replace('/*STYLE*/', style).replace('/*CODE*/', code)
    template = template.replace('__TYPE__', 'légère' if args.light else 'intégrale')
    files = {'__MANIFEST__': meta, '__MODEL__': data, '__MOTION__': motion, '__TABLE__': table}
    with tempfile.NamedTemporaryFile('w', encoding='utf-8', dir=args.output.parent,
                                     delete=False) as file:
        for token, path in files.items():
            first, marker, template = template.partition(token)
            need(marker, token)
            file.write(first)
            file.write(encode(path))
        file.write(template)
    Path(file.name).replace(args.output)
    with args.output.open('rb') as stream:
        print(args.output, args.output.stat().st_size, hashlib.file_digest(stream, 'sha256').hexdigest())


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('export', type=Path)
    parser.add_argument('preview', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--light', action='store_true')
    main(parser.parse_args())
