"""Recheck the original 354 against the independent CPU sample using the *selected* 352."""
import argparse
from pathlib import Path
import json
import tempfile
import check_fade as base
from combine import need, sha, read
import retake


def check(source, manifest, reference):
    need(sha(base.__file__) == retake.PINS['check_fade.py'], 'fade program')
    record = read(manifest)
    need(record['shot'] == 'rolling' and
         retake.key(record['recipe']) == record['recipe_sha256'] ==
         retake.deliver.VOLUME_RUNS['rolling', record['samples']], 'recipe')
    post, film, shot, air, meta, pose = base.initialize()
    need(read(source / 'meta.json') == record['meta'] == dict(meta, mist=record['samples'])
         and record['original_meta'] == meta, 'camera identity')
    paths = [source / f'f{k:04d}.json' for k in (352, 353, 354)]
    notes = {k: record['frames'][k] for k in (352, 353, 354)}
    need(all(sha(p) == notes[k]['output_sha256'] for k, p in zip((352, 353, 354), paths)),
         'new frame records')
    selected = source / 'f0352_mist.exr'
    gpu = source / 'f0354_mist.exr'
    need(sha(selected) == notes[352]['mist_sha256'] == record['native']['352']['sha256']
         and notes[352]['origin'] == 'native54' and notes[353]['origin'] == 'none'
         and notes[354]['origin'] == 'retained' and notes[354]['samples'] == 10
         and sha(gpu) == notes[354]['mist_sha256'] == record['retained']['sha256']
         and sha(reference) == base.PINS['cpu354'] and not reference.samefile(gpu),
         'new 352 and unchanged 354')
    files = [manifest, source / 'meta.json', selected, gpu, reference, *paths]
    files.extend(source / f'f{k:04d}.exr' for k in notes)
    before = [sha(p) for p in files]
    light, depth, cpu_stats = base.check_layer(air, reference)
    ref_light, ref_depth, gpu_stats = base.check_layer(air, gpu)
    base.verify_cpu(cpu_stats)
    delta = dict(light=base.differences(light, ref_light), depth_m=base.differences(depth, ref_depth))
    with tempfile.TemporaryDirectory(prefix='fade-retake-') as tmp:
        dirs = base.views(Path(tmp), source, reference, gpu)
        notes = base.validate_receipts(post, film, shot, dirs['gpu'], {352: sha(selected), 354: sha(gpu)})
        measured = base.compare(post, film, shot, air, pose, dirs, notes)
    need(before == [sha(p) for p in files], 'input changed during measurement')
    return dict(scope='supplementary_rolling_fade_only', shot='rolling', temporal_pair=[353, 354],
                within_limits=all(not score['fail'] for x in measured.values() for score in x['scores'].values()),
                checker_sha256=sha(base.__file__), wrapper_sha256=sha(__file__),
                pins=dict(base.PINS, mist352=sha(selected)), limits=base.metrics.limits,
                preflight_sha256=sha(base.PREFLIGHT), receipt_sha256={k: sha(p) for k, p in zip(notes, paths)},
                replacement_recipe=record['recipe_sha256'], manifest_sha256=sha(manifest),
                native_gpu_matches_staged_receipt=True, native_gpu_file_also_present=gpu.exists(),
                cpu_reference_matches_sha256=True, cpu=cpu_stats, gpu=gpu_stats,
                layer_delta=delta, poses=pose, measurements=measured,
                environment=dict(numpy=base.np.__version__, opencv=base.cv2.__version__,
                                 python=base.sys.version.split()[0]))


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('source', type=Path)
    cli.add_argument('manifest', type=Path)
    cli.add_argument('reference', type=Path)
    opts = cli.parse_args()
    report = check(opts.source.resolve(), opts.manifest.resolve(), opts.reference.resolve())
    print(json.dumps(report, indent=2, allow_nan=False))
    if not report['within_limits']:
        raise SystemExit(2)
