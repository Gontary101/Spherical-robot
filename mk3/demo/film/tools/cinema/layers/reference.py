"""Independent high-sample comparison for the zebra volume pass.

The original 10-sample witness remains in the report, including its single
failed temporal statistic. The additional reference is never composited
into the release. All changes to the first camera pass remain forbidden.
"""
import argparse
import hashlib
import json
from pathlib import Path

import combine as m
from combine import need, read, sha
import seal

PILOT = 'a43cc39caf943573fa1411398cd399e347eb7ccd85d3b25450de2e5b39635767'
INITIAL = 'fd30d6381ae4ad8e23a7ceed5b8f59b228448b28d58e96a314effe48ce393c3e'
VERIFIER = 'e66313bd1261cc94a37852c0b615a272d6645be856f60d10366b241819a5c98d'
RECIPE = '612ef9a79e2735b6334253aa772731a437e701dc4270480dd0dd96f7c333723a'
MACHINE = 'ab6b0bef03b7646a1837ee3dc7ccb7c4dfe5616abcb660cadf5b9e12095b3389'
ORDERED = 'c3f524f6cb3272bc1f7c9d81f81c2a7f32359ed083aabac178804f6072732d54'
PICKS = m.WITNESSES['zebra']
TIMES = [0, 1, 2, PICKS[-1]]
ROLES = dict(cpu=10, gpu=10, candidate=64, ref256=256)
ORIGINALS = {'candidate_vs_gpu', 'candidate_vs_cpu', 'cpu_vs_gpu'}
PAIRS = ORIGINALS | {x + '_vs_ref256' for x in ('candidate', 'gpu', 'cpu')}
OBSERVED = dict(pair='candidate_vs_gpu', series='anchors', previous=0, k=2, zone='full',
                metric='temporal_p99', value=5.144401550292969, limit=5.0)


def code(data):
    return hashlib.sha256(json.dumps(data, sort_keys=True, separators=(',', ':'),
                                     allow_nan=False).encode()).hexdigest()


def flags(name, check):
    """Derive, rather than count, the failures of both time series."""
    for series in ('anchors', 'shown'):
        for index, row in check[series].items():
            k = int(index)
            movement = k == 2 or (k == 1 and series == 'shown')
            for zone, score in row.items():
                for field in seal.deviations(score, movement):
                    limit = 'ssim_min' if field == 'ssim' else field + '_max'
                    prev = 0 if series == 'anchors' else k - 1
                    yield dict(pair=name, series=series, previous=prev if field in seal.TEMPORAL else None,
                               k=k, zone=zone, metric=field, value=score[field], limit=seal.LIMITS[limit])


def decision(checks, recorded, metrics):
    """Only the previously observed 0→2 discrepancy is eligible for review."""
    need(set(checks) == PAIRS, 'six comparisons required')
    results = {}
    failed = []
    for name, check in checks.items():
        results[name] = metrics(check, PICKS, name == 'candidate_vs_ref256')
        failed.extend(flags(name, check))
    need(sorted(map(code, failed)) == sorted(map(code, recorded)), 'failure inventory')
    initial = [f for f in failed if f['pair'] == 'candidate_vs_gpu']
    need(initial == [OBSERVED] and checks['candidate_vs_gpu']['shown_passed'] is True,
         'unexpected deviation against original GPU')
    ref = checks['candidate_vs_ref256']['anchors']['2']['full']
    control = checks['gpu_vs_ref256']['anchors']['2']['full']
    need(all(ref[k] < control[k] for k in seal.TEMPORAL), 'no temporal improvement at 12 Hz')
    reason = dict(original_control_failures=initial, original_control_24hz_passed=True,
                  reference_samples=256, reference_compared=list(PICKS),
                  reference_12hz_passed=True, reference_24hz_passed=True,
                  against_reference={k: {name: row[name] for name in seal.TEMPORAL}
                                     for k, row in (('selected', ref), ('original_gpu', control))})
    return results['candidate_vs_ref256'], reason


def witnesses(report, source):
    prov = report['provenance']
    ref = prov['ref256']
    keys = list(PICKS)
    rolls = list(map(str, keys))
    need(ref['keys'] == ref['finished'] == keys and ref['shot'] == 'zebra' and ref['samples'] == 256 and
         ref['host'] == MACHINE and ref['machine'] == 'N' and ref['slot'] == 'finish52' and
         ref['recipe'] == code(ref['recipe_body']) == report['reference_recipe'] == RECIPE and
         ref['ordered_receipts'] == code([ref['receipts'][s] for s in rolls]) == ORDERED,
         'reference job')
    need(set(ref['rows']) == set(ref['receipts']) == set(rolls) and ref['evidence'] and
         ref['inventory']['evidence'] == {key + '.json': key for key in ref['evidence']},
         'reference inventory')
    completed = set()
    for h, envelope in ref['evidence'].items():
        state = envelope['status']
        need(h == code(envelope) and envelope['source'] == ['-s', 'flightN'] and
             state['recipe'] == envelope['recipe'] == RECIPE and state['prepared'] is True and
             envelope['keys'] in (keys[:2], keys) and state['keys'][:len(envelope['keys'])] == envelope['keys'],
             'reference export')
        for k, rec in zip(envelope['keys'], envelope['hashes'], strict=True):
            row = ref['rows'][str(k)]
            need(rec == ref['receipts'][str(k)] and row['seconds'] == state['seconds'][state['keys'].index(k)],
                 'reference record')
            runs = [a for a in state['runs'] if a['name'] == row['launch']['attempt']]
            need(len(runs) == 1 and runs[0]['keys'] == row['launch']['keys'], 'reference attempt')
            if runs[0]['finished'] is True:
                completed.add(k)
    need(completed == set(keys), 'missing finished reference')
    originals = {str(r['k']): r for r in source['items']}
    for k in keys:
        s = str(k)
        f = report['frames'][s]
        row = ref['rows'][s]
        job = row['launch']
        base = originals[s]
        inv = ref['inventory']['layers']
        m.verify_receipt('zebra', ref['recipe_body']['meta'], RECIPE, row, k)
        m.verify_camera(base, row['camera'], row['optical'])
        need(job['recipe'] == RECIPE and job['host'] == MACHINE and job['machine'] == 'N' and
             job['edition'] == m.EDITION and job['profile']['device'] == 'CPU' and job['threads'] == 8 and
             row['attempt'] == code(job) and k in job['keys'] and row['time'] == base['time'] and
             row['origin'] == base['sha256'] and row['device'] == 'CPU' and
             row['sample_count'] == row['exr']['samples'] == 256 and row['exr']['frame'] == k,
             'reference camera or sampling')
        need(ref['receipts'][s] == code(row) == inv[f'f{k:04d}.air'] == f['ref256_receipt_sha256'] and
             row['sha256'] == inv[f'f{k:04d}_mist.exr'] == f['ref256_mist_sha256'] and
             row['exr']['decoded'] == f['ref256_decoded_sha256'] and
             f['cpu_record_sha256'] == code(base) and
             f['gpu_receipt_sha256'] == report['sources']['gpu_receipts'][s], 'reference frame')


def bind(manifest, report, optical):
    data = report['provenance']['candidate']
    summary = data['coverage']
    need(data['verified_full'] is True and summary['closed'] is True and
         summary['ordered_receipts'] == manifest['native_ordered_sha256'] and
         summary['count'] == manifest['native_count'] == 97 and summary['last'] == 191 and
         data['recipe'] == report['candidate_recipe'] == manifest['recipe_sha256'] and
         data['inventory']['evidence'] == optical['evidence'] and
         set(data['evidence']) == set(manifest['evidence']), 'independent measurement coverage')
    for h, receipt in manifest['evidence'].items():
        need(data['evidence'][h] == dict(source=receipt['source'], branch=receipt['reply']['status']['name'],
                                         bundle=receipt['bundle']), 'independent render evidence')
    for k in PICKS:
        need(data['rows'][str(k)] == manifest['native'][str(k)] and
             data['receipts'][str(k)] == report['frames'][str(k)]['candidate_receipt_sha256'],
             'replacement and comparison differ')


def assess(optical, report, acquisition, source, metrics):
    need(report['mode'] == 'final' and report['reference_samples'] == 256 and
         report['roles'] == ROLES and report['version'] == 1 and report['shot'] == 'zebra' and
         report['late'] is True and report['samples'] == 64 and report['indices'] == TIMES and
         report['validator'] == VERIFIER and report['comparator'] == optical['validator'] and
         report['limits_sha256'] == seal.LIMIT_HASH and report['limits'] == seal.LIMITS and
         all(report[name] == optical[name] for name in (
             'edition', 'consumer', 'shot', 'indices', 'candidate_recipe', 'samples', 'metric_code',
             'sources', 'version', 'late', 'limits', 'limits_sha256')), 'reference identity')
    need(sha(acquisition) == INITIAL and report['provenance']['history'] ==
         dict(pilot_sha256=PILOT, acquisition_sha256=INITIAL, acquisition=read(acquisition)),
         'missing acquisition or pilot history')
    need(set(optical['checks']) == ORIGINALS and all(report['checks'][name] == optical['checks'][name]
                                                    for name in ORIGINALS), 'different original comparison')
    need(set(report['frames']) == set(optical['frames']) == set(map(str, TIMES)), 'reference frames')
    for s, frame in report['frames'].items():
        current = optical['frames'][s]
        need(seal.valid_hash(frame['ref256_rgb_sha256']) and
             all(frame[name] == value for name, value in current.items() if name != 'planes') and
             all(frame['planes'][k] == v for k, v in current.get('planes', {}).items()), 'input or grade changed')
        if s == '1':
            need(all(frame[name] is None for name in
                     ('ref256_receipt_sha256', 'ref256_mist_sha256', 'ref256_decoded_sha256',
                      'cpu_record_sha256', 'gpu_receipt_sha256')), 'intermediate layer invented')
    witnesses(report, source)
    return decision(report['checks'], report['failures'], metrics)


if __name__ == '__main__':
    from retake import metrics
    cli = argparse.ArgumentParser(description=__doc__)
    for opt in ('optical', 'reference', 'acquisition', 'source'):
        cli.add_argument(opt, type=Path)
    args = cli.parse_args()
    _, summary = assess(read(args.optical), read(args.reference), args.acquisition, read(args.source), metrics)
    print(json.dumps(summary, indent=2, allow_nan=False))
