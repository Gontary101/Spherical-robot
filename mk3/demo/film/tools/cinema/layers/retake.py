"""Verify independent Cycles volume runs for the two outdoor square shots.

The acquisition's audit stays intact. A replacement must have separate raw
receipts, a complete new volume run, and the same original GPU controls.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import combine as m
from combine import need, sha, read
import seal
import reference

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import deliver

PINS = {
    'join.py': '1bb5f35f1c0a17a7e4541ec9aa7fdd75bf5560e25995e635dbdf1818211317b4',
    'compare.py': '45ff079d80848724f30da1875f05c28dd264d893abd0e4d877fbd279944885f5',
    'control.py': 'ac7bdaa6a7d58d88527bb5296508c9e4baf4bdc8691bd763d070663d01347d04',
    'native.py': 'fb775ae5846ec93d556cb7012eaed710e16050411be3630523af5b402592d31f',
    'engine.py': '54617496f3cee0c0ed65b0ecacf38e925a8d439f36aaad547676dcbadbaa6d0f',
    'entry.py': 'a96a06dcfe7ddcce874ab9de21b9d7959df8f4d447a282f9edb24544d9feab4d',
    'check_fade.py': '25b761433cacfb16f2cf0bafdc6ef80fb630d03e8c357cba57a4813cb9898de4',
    'metrics.py': 'd49a89aea867d3f1f9b38c04787743a1ffe149208457396b84a9914bb0d63d7f',
    'rolling.pair.3.json': '15c7c48dc97c69094e4f77ee6643d350ecaddc561bb6c38f02a50182430e1ad5',
}
SQUARE = ('rolling', 'zebra')


def digest(data):
    return hashlib.sha256(data).hexdigest()


def key(obj):
    return digest(json.dumps(obj, sort_keys=True, allow_nan=False, separators=(',', ':')).encode())


def metrics(group, anchors, require_pass):
    """Recompute every verdict. The 12 Hz and 24 Hz transitions are distinct."""
    values = []
    for field, frames in [('anchors', anchors), ('shown', [0, 1, 2])]:
        entries = group[field]
        need(set(entries) == set(map(str, frames)), 'comparison times')
        failed = []
        for k in frames:
            row = entries[str(k)]
            need(set(row) == set(seal.LIMITS['zones']), 'zones')
            temporal = k == 2 or (field == 'shown' and k == 1)
            for zone, score in row.items():
                flags = seal.deviations(score, temporal)
                failed.extend(flags)
                if require_pass:
                    seal.metric_check(score, temporal)
                if temporal:
                    link = '02' if field == 'anchors' else '01' if k == 1 else '12'
                    tile = group['local'][link][zone]
                    need((tile['p99'], tile['rms']) == (score['temporal_p99'], score['temporal_rms']),
                         'temporal detail')
                if k in (0, 2):
                    reference = group['anchors'][str(k)][zone]
                    need(all(score[x] == reference[x] for x in seal.FIELDS), 'spatial repeat')
                values.append(score)
        need(group[field + '_passed'] is (not failed), 'inconsistent comparison flag')
    return values


def quality(sid, src, pair, audit, manifest, optical, additional=None):
    picks = m.WITNESSES[sid]
    ks = [0, 1, 2, picks[-1]]
    need(optical['shot'] == sid and optical['version'] == 1 and optical['mode'] == 'native'
         and optical['late'] is True and optical['indices'] == ks and optical['edition'] == m.EDITION
         and optical['candidate_recipe'] == manifest['recipe_sha256']
         and optical['samples'] == manifest['samples'], 'final optical report')
    need(optical['consumer'] == audit['consumer'] == sha(HERE / 'combine.py')
         and optical['validator'] == PINS['compare.py'] and optical['control_sha256'] == PINS['control.py']
         and optical['metric_code'] == PINS['metrics.py'] == sha(HERE / 'metrics.py')
         and optical['limits'] == seal.LIMITS and optical['limits_sha256'] == seal.LIMIT_HASH,
         'optical program')
    if sid == 'rolling':
        need(optical['retained_failure_sha256'] == PINS['rolling.pair.3.json'], 'missing rejected pilot')
    base = optical['sources']
    need(base['manifest'] == manifest['origin_sha256'] and
         base['consumer'] == audit['consumer'] and base['cache_sha256'] == manifest['cache_sha256']
         and base['fragments'] == [f['sha'] for f in json.loads(manifest['cache_receipt'])['fragments']],
         'camera source')
    need(optical['evidence'] and optical['evidence'] == {h + '.json': h for h in manifest['evidence']},
         'measurement acquisition evidence')
    frames = optical['frames']
    need(set(frames) == set(map(str, ks)), 'optical frames')
    paired = {r['k']: r for r in pair['images']}
    checks = optical['checks']
    need(set(checks) == {'cpu_vs_gpu', 'candidate_vs_gpu', 'candidate_vs_cpu'}, 'comparison set')
    for k in ks:
        item, meta = frames[str(k)], manifest['frames'][k]
        src_note = src['images'][k]
        need(item['beauty_sha256'] == src_note['sha256']['.exr'] == meta['beauty_sha256'] and
             item['receipt_sha256'] == meta['source_sha256'] and
             item['settings'] == dict(n=src['first'] + k, gain=.8, stops=0)
             and (item['fade'] == 1. if k <= 2 else 0 <= item['fade'] <= 1), 'identical input frame')
        for role in ('cpu', 'gpu', 'candidate'):
            need(seal.valid_hash(item[role + '_rgb_sha256']), 'composite digest')
        if k == 1:
            need(item['candidate_receipt_sha256'] is None and
                 all(item[r + tag] is None for r in ('cpu', 'gpu', 'candidate')
                     for tag in ('_mist_sha256', '_decoded_sha256')), 'frame 1 interpolation')
            continue
        ref = audit['witnesses'][str(k)]
        rec = paired[k]
        need(all(item[f] == ref[f] for f in ('cpu_rgb_sha256', 'gpu_rgb_sha256', 'fade',
                                            'settings', 'beauty_sha256'))
             and item['planes']['cpu_vs_gpu'] == ref['delta']
             and checks['cpu_vs_gpu']['anchors'][str(k)] == ref['scores'], 'original measurement')
        need(base['gpu_receipts'][str(k)] == seal.fingerprint(rec) and
             item['gpu_mist_sha256'] == rec['gpu_sha256'] and
             item['cpu_mist_sha256'] == rec['cpu_sha256'] and
             item['candidate_mist_sha256'] == meta['mist_sha256'] and
             item['candidate_receipt_sha256'] == meta['air_sha256'] and
             item['candidate_decoded_sha256'] == manifest['native'][str(k)]['exr']['decoded'],
             'mist source or sensor data')
    for name in ('cpu_vs_gpu', 'candidate_vs_cpu'):
        metrics(checks[name], picks, False)
    if additional is not None:
        need(sid == 'zebra' and manifest['samples'] == 64, 'independent control scope')
        report, acquisition, cpu, run = additional
        reference.bind(manifest, report, optical)
        scores, review = reference.assess(optical, report, acquisition, cpu, metrics)
        run['independent_comparison'] = review
        return scores
    return metrics(checks['candidate_vs_gpu'], picks, True)


def frames(sid, clip, manifest, cpu, origin):
    need(manifest['schema'] == 'native54-join/1' and sid == clip['shot'] == manifest['shot'] and
         manifest['edition'] == m.EDITION and manifest['origin_sha256'] == origin and
         clip['frames'] == m.COUNTS[sid] == manifest['count'] and
         manifest['original_meta'] == cpu['meta'] and manifest['meta'] == clip['source'] and
         clip['source'] == dict(cpu['meta'], mist=manifest['samples']), 'shot metadata')
    run = deliver.volume_run(sid, clip)['independent_volume']
    recipe = manifest['recipe']
    need(run['recipe'] == manifest['recipe_sha256'] == key(recipe)
         and recipe['planned'] == m.cpu_due(sid) and recipe['original_recipe'] == cpu['recipe']
         and recipe['original_meta'] == cpu['meta'] and recipe['meta'] == clip['source']
         and recipe['source_hashes']['origin.json'] == origin and
         manifest['programs']['join.py'] == PINS['join.py'] and
         all(recipe['source_hashes'][p] == PINS[p] for p in ('native.py', 'engine.py', 'entry.py')),
         'run metadata')
    need(set(manifest['native']) == set(map(str, m.cpu_due(sid))) and
         manifest['native_count'] == len(m.cpu_due(sid)), 'entire replacement')
    need(digest(manifest['cache_receipt'].encode()) == manifest['cache_sha256'] and
         json.loads(manifest['cache_receipt'])['count'] == m.COUNTS[sid], 'original cache')
    evidence = manifest['evidence']
    launches = set()
    for h, obj in evidence.items():
        state = obj['reply']['status']
        need(key(obj) == h and state['recipe'] == run['recipe'] and obj['reply']['recipe'] == recipe,
             'render log')
        for record in state['attempts']:
            if 'success' in record:
                success = record['success']
                need('failure' not in record and success['result'] == 0 and
                     len(success['cold']) == 1 and ' errors=0 closed=1 ' in success['cold'][0],
                     'renderer status')
                launches.add((success['launch'], tuple(success['keys'])))
    original = []
    poses = []
    sources = {i['k']: i for i in cpu['items']}
    for k, (frame, row) in enumerate(zip(clip['images'], manifest['frames'], strict=True)):
        note = json.loads(row['source_receipt'])
        tag = frame['native54']
        original.append(note)
        need(k == row['k'] == frame['k'] == note['k'] == note['frame'] == note['seed'] and
             row['beauty_sha256'] == note['sha256']['.exr'] == frame['sha256']['.exr']
             and row['mist_sha256'] == frame['sha256'].get('_mist.exr') and
             row['source_sha256'] == digest(row['source_receipt'].encode()) == tag['source_sha256']
             and row['output_sha256'] == key({n: x for n, x in frame.items() if n != 'image'})
             and all(row[x] == tag[x] for x in ('origin', 'samples', 'air_sha256')), 'raw receipt')
        # Only the volume hash, its timing and its provenance may differ.
        declared = {n: v for n, v in frame.items() if n not in ('image', 'native54')}
        updated = dict(note, sha256=dict(note['sha256']))
        if k in sources:
            layer = manifest['native'][str(k)]
            base = sources[k]
            m.verify_receipt(sid, clip['source'], run['recipe'], layer, k)
            poses.append(m.verify_camera(base, layer['camera'], layer['optical']))
            job = layer['launch']
            need(key(layer) == row['air_sha256'] and row['mist_sha256'] == layer['sha256']
                 and layer['origin'] == base['sha256'] == note['sha256']['_mist.exr'] and
                 layer['time'] == base['time'] and layer['sample_count'] == run['samples'] ==
                 layer['exr']['samples'] and layer['exr']['frame'] == k and seal.valid_hash(layer['exr']['decoded'])
                 and layer['attempt'] == key(job) and (layer['attempt'], tuple(job['keys'])) in launches
                 and k in job['keys'] and job['recipe'] == run['recipe'] and
                 job['inputs'] == recipe['source_hashes'] and job['samples'] == run['samples']
                 and job['shot'] == sid and tag['layer_seconds'] == layer['seconds'], 'raw volume provenance')
            updated['sha256']['_mist.exr'] = layer['sha256']
            updated['mist'] = layer['mist']
        need(declared == updated and tag['source_mist_seconds'] == note['mist'], 'changed beauty or timing')
    for field in ('source', 'output'):
        series = b''.join(bytes.fromhex(r[field + '_sha256']) for r in manifest['frames'])
        need(digest(series) == manifest['ordered_' + field + '_sha256'], 'ordered ' + field)
    layer_keys = [manifest['frames'][k]['air_sha256'] for k in m.cpu_due(sid)]
    need(key(layer_keys) == manifest['native_ordered_sha256'], 'ordered layers')
    retained = manifest['retained']
    if sid == 'rolling':
        need(retained and retained['exr']['frame'] == 354 and retained['exr']['samples'] == 10 and
             seal.valid_hash(retained['exr']['decoded']) and
             retained['sha256'] == original[354]['sha256']['_mist.exr'], 'retained layer')
    else:
        need(retained is None, 'unexpected retained layer')
    return dict(shot=sid, first=clip['first'], frames=clip['frames'], source=cpu['meta'],
                images=original, sha256=clip['sha256']), run, [max(a) for a in zip(*poses)]


def check_fades(clip, src, manifest, old, new):
    need(sha(HERE / 'check_fade.py') == PINS['check_fade.py'] and
         new['pins']['mist352'] == manifest['frames'][352]['mist_sha256'] and
         new['pins'] == dict(old['pins'], mist352=new['pins']['mist352']) and
         old['pins']['mist352'] == src['images'][352]['sha256']['_mist.exr'] and
         new['poses'] == old['poses'] and old['cpu'] == new['cpu'] and old['gpu'] == new['gpu']
         and all(old['measurements']['354'][key] == new['measurements']['354'][key] for key in ('gpu_rgb_sha256', 'cpu_rgb_sha256', 'beauty_sha256', 'settings')), 'fade controls')
    for result, attr in ((old, 'source_sha256'), (new, 'output_sha256')):
        need(result['receipt_sha256'] == {str(k): manifest['frames'][k][attr] for k in (352, 353, 354)},
             'fade receipts')
    need(new['replacement_recipe'] == manifest['recipe_sha256'] and
         new['wrapper_sha256'] == sha(HERE / 'retake_fade.py'), 'fade provenance')
    return dict(original=seal.check_native(src, old), selected=seal.check_native(clip, new))


def verify(sid, cut, directory, proofs):
    need(sid in SQUARE, 'retake scope')
    paths = [cut] + [directory / (sid + '.' + n + '.json') for n in ('render', 'witnesses', 'audit')]
    paths += [proofs / (sid + '.' + n + '.json') for n in ('manifest', 'optical', 'join')]
    clip, cpu, pair, audit, manifest, optical, join = (read(p) for p in paths)
    need(join['manifest_sha256'] == sha(paths[4]) and join['shot'] == sid and
         join['samples'] == manifest['samples'] and join['cut_sha256'] == sha(cut) and
         join['mode'] == 'verify' and join['frames'] == m.COUNTS[sid] and
         join['native'] == len(m.cpu_due(sid)) and join['retained_10'] == manifest['recipe']['excluded_native'],
         'manifest or cut')
    original, run, errors = frames(sid, clip, manifest, cpu, sha(paths[1]))
    failures, initial = seal.inspect_acquisition(sid, original, cpu, pair, audit, sha(paths[1]))
    additional = None
    if sid == 'zebra' and not optical['checks']['candidate_vs_gpu']['anchors_passed']:
        paths.extend([proofs / 'zebra.reference.json', proofs / 'zebra.acquisition.json'])
        additional = (read(paths[-2]), paths[-1], cpu, run)
    scores = quality(sid, original, pair, audit, manifest, optical, additional)
    if sid == 'rolling':
        need(failures and any(r['k'] == 2 and r['zone'] == 'full' and r['metric'] == 'temporal_p99'
                              and r['value'] == 6 for r in failures), 'historical audit')
    else:
        need(failures, 'no cause for second acquisition')
    baseline = dict(passed=False, failures=failures, cpu_layers=initial['cpu_layers'],
                    minimum_ssim=initial['minimum_ssim'], maxima=initial['maxima'])
    if sid == 'rolling':
        paths += [directory / 'rolling.fade.json', proofs / 'rolling.retake-fade.json']
        need(read(paths[-1])['manifest_sha256'] == sha(paths[4]), 'fade manifest')
        run['fade'] = check_fades(clip, original, manifest, read(paths[-2]), read(paths[-1]))
    return dict(shot=sid, frames=clip['frames'], layers=len(m.due(sid)), compared=list(m.WITNESSES[sid]),
                cpu_layers=0, native_gpu=m.due(sid), consumer=audit['consumer'], mp4=clip['sha256'],
                maximum_pose_error=errors[0], maximum_optics_error=errors[1], rejected_split=baseline,
                selected=run, minimum_ssim=min(x['ssim'] for x in scores),
                maxima={f: max(x[f] for x in scores if f in x) for f in (*seal.FIELDS[1:], *seal.TEMPORAL)},
                reports={p.name: sha(p) for p in paths})


def collect(cuts, directory, proofs, selection):
    need(selection and set(selection) <= set(m.COUNTS) and len(selection) == len(set(selection)), 'selection')
    rows = []
    for sid in selection:
        cut = cuts / (sid + '.json')
        native = any('native54' in r for r in read(cut)['images'])
        if native:
            rows.append(verify(sid, cut, directory, proofs))
        else:
            need(not (proofs / (sid + '.manifest.json')).exists(), 'unselected manifest')
            rows.extend(seal.seal(cuts, directory, [sid])['shots'])
    result = dict(edition=m.EDITION, shots=rows, full_set=set(selection) == set(m.COUNTS),
                  complete_layers=sum(r['layers'] for r in rows), cpu_layers=sum(r['cpu_layers'] for r in rows),
                  gpu_layers=sum(len(r['native_gpu']) for r in rows),
                  measured_pairs=sum(len(r['compared']) for r in rows))
    if result['full_set']:
        need(result['complete_layers'] == 497 and result['measured_pairs'] == 12 and
             result['cpu_layers'] + result['gpu_layers'] == 497 and
             (result['cpu_layers'], result['gpu_layers']) in ((319, 178), (222, 275)) and
             any(r['shot'] == 'rolling' and 'selected' in r for r in rows), 'final inventory')
    return result


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('cuts', type=Path)
    cli.add_argument('directory', type=Path)
    cli.add_argument('proofs', type=Path)
    cli.add_argument('--shot', choices=m.COUNTS, action='append')
    options = cli.parse_args()
    print(json.dumps(collect(options.cuts, options.directory, options.proofs,
                             options.shot or list(m.COUNTS)), indent=2, allow_nan=False))
