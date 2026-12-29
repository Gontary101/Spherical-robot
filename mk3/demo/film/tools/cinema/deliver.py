"""Conform the 22 signed-off simulation shots and original PCM mix on integer clocks.

This checks the film cut. It cannot grant or alter CAD or controller release status.
Run 'python deliver.py --help' for the input layout.
"""
import argparse
from fractions import Fraction
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
FPS, RATE, FRAMES = 24, 48000, 3043
SAMPLES = RATE * FRAMES // FPS
CHAPTERS = {
    'r_parts': 'Conception', 'home': 'Déploiement', 'wide': 'Navigation',
    'rolling': 'Équilibre', 'ramp': 'Franchissement', 'push': 'Stabilité', 'cafe': 'En ville',
}
LENGTHS = dict(zip(
    'r_parts r_assembly r_drive r_arm r_pack r_clear r_section home wide zebra kerb_low '
    'people sense rolling ramp stairs push getup cafe desk lane end'.split(),
    [72, 216, 53, 62, 58, 86, 60, 120, 156, 192, 96, 168, 120, 384, 192, 240,
     96, 163, 144, 149, 144, 72], strict=True))
BENCH = {'r_drive', 'r_arm', 'r_pack', 'r_section'}
CROWD = frozenset({'people', 'kerb_low', 'wide', 'cafe', 'desk', 'sense'})


def pass_name(sid):
    if sid == 'wide':
        return 'paving'
    if sid == 'desk':
        return 'library'
    if sid in CROWD:
        return 'crowd'
    return {'r_assembly': 'assembly', 'lane': 'lane'}.get(sid, 'picture')


def title_name(sid):
    return 'people_typography' if sid == 'people' else 'typography'


def check_crowd(edition):
    need(edition['people_titles']['scope'] == ['people'], 'title change out of scope')
    need(edition['paving']['scope'] == ['wide'], 'paving change out of scope')
    need(edition['library']['scope'] == ['desk'], 'library change out of scope')
    scope = edition['crowd']['scope']
    need(len(scope) == len(CROWD) and set(scope) == CROWD, 'crowd change out of scope')
    need(all(not edition['shots'][s]['track'] for s in scope), 'crowd cannot use market camera')


def need(condition, why):
    if not condition:
        raise ValueError(why)


def sha(path):
    with open(path, 'rb') as f:
        return hashlib.file_digest(f, 'sha256').hexdigest()


def read(path):
    return json.loads(Path(path).read_bytes())


def run(*argv):
    return subprocess.run(argv, check=True, stdout=subprocess.PIPE).stdout


def probe(path):
    return json.loads(run('ffprobe', '-v', 'error', '-of', 'json',
                          '-show_streams', '-show_chapters', path))


def interval(s):
    return Fraction(s['time_base']) * s['duration_ts']


def stream_video(st, count):
    need((st['codec_name'], st['width'], st['height'], st['pix_fmt']) ==
         ('h264', 1920, 1080, 'yuv420p'), 'picture format')
    need((st['color_space'], st['color_primaries'], st['color_transfer']) == ('bt709',) * 3,
         'BT.709 colour tags')
    need(st['start_pts'] == 0 and Fraction(st['avg_frame_rate']) == FPS and
         int(st['nb_frames']) == count and interval(st) == Fraction(count, FPS),
         'frame count, frame rate or exact video interval')


def stream_audio(st, codec):
    need((st['codec_name'], st['channels'], int(st['sample_rate'])) == (codec, 2, RATE),
         'stereo audio format')
    need(st.get('start_pts', 0) == 0 and interval(st) == Fraction(SAMPLES, RATE),
         'wrong start or sample count')


def timing(score):
    need((score['fps'], score['frames'], score['samples']) == (FPS, FRAMES, SAMPLES),
         'different sound edition')
    need([s['id'] for s in score['shots']] == list(LENGTHS), 'different shot order')
    start = 0
    for s in score['shots']:
        n = LENGTHS[s['id']]
        need((s['start'], s['frames'], s['sample_in'], s['sample_out_exclusive']) ==
             (start, n, start * (RATE // FPS), (start + n) * (RATE // FPS)),
             f"sound/picture cut in {s['id']}")
        start += n
    need(start == FRAMES, 'incomplete timeline')
    chapters = [(s['start'], CHAPTERS[s['id']]) for s in score['shots'] if s['id'] in CHAPTERS]
    return [(lo, hi, title) for (lo, title), hi in
            zip(chapters, [i[0] for i in chapters[1:]] + [FRAMES], strict=True)]


def contract(journal, wave):
    edition = read(HERE / 'edition.json')
    check_crowd(edition)
    need(list(edition['shots']) == list(LENGTHS), 'changed camera list')
    need(sha(journal) == edition['sound_journal'], 'unknown audio journal')
    score = read(journal)
    need(score['master']['sha256'] == sha(wave) == edition['audio'], 'unknown master')
    need(score['assembly'] == edition['assembly'] and score['takes'] == edition['takes'],
         'mix uses different CAD or recordings')
    stream_audio(probe(wave)['streams'][0], 'pcm_s24le')
    return edition, score, timing(score)


def receipt(row, item, k, t):
    sid = row['id']
    need((item['k'], item['frame'], item['seed'], item['shot'], item['start']) ==
         (k, k, k, sid, row['start']), f'{sid} frame index {k}')
    need(math.isclose(item['time'], t, rel_tol=0, abs_tol=1e-7), f'{sid} frame clock {k}')
    files = item['sha256']
    rooms = item['rooms']
    air = bool(rooms) and (k % 2 == 0 or k == row['frames'] - 1 or 'lobby' in rooms)
    need(set(files) == ({'.exr', '_mist.exr'} if air else {'.exr'}) and
         all(re.fullmatch('[a-f0-9]{64}', h) for h in files.values()),
         f'{sid} HDR or mist receipt {k}')
    lo, mid, hi = item['image']['luma']
    need(0 <= lo <= mid <= hi <= 255 and hi-lo > 10 and 2 < mid < 254,
         f'{sid} empty source frame {k}')
    return files['.exr']


# Separate full-shot Cycles runs. Each digest includes the original pass,
# edition, per-frame cadence, camera, sample count and renderer settings.
# The terminal 354 layer in the square was rendered in the original GPU run.
VOLUME_RUNS = {
    ('rolling', 10): '1b89d3facb5662061836ec02ab37b8fcc780addc89a2b41fed260a4cddf22f7f',
    ('rolling', 64): 'e99dff25deca9e1ba98f69e2e76fa94816c32250653bce1ae2e733a40e03cd11',
    ('zebra', 10): 'e66589a0b7338a807ccea65844054edd24117456ef367d341d558e373f4709f7',
    ('zebra', 64): 'a718fbcfa8aa6020b9be697a061588dcc5fa36abd571ebcfb63f00de2ce64521',
}


def volume_run(sid, r):
    # The initial acquisition still requires exactly ten volume samples.
    count = r['source']['mist']
    images = r['images']
    need(type(count) is int, 'sample count')
    if not any('native54' in frame for frame in images):
        need(count == 10, 'original volume quality')
        return {}
    recipe = VOLUME_RUNS.get((sid, count))
    need(recipe and len(images) == LENGTHS[sid], 'independent volume recipe')
    replaced = 0
    for k, frame in enumerate(images):
        tag = frame.get('native54')
        present = sid == 'zebra' or k <= 354
        due = present and (k % 2 == 0 or k == LENGTHS[sid] - 1)
        last = sid == 'rolling' and k == 354
        own = due and not last
        origin = 'native54' if own else 'retained' if last else 'none'
        samples = count if own else 10 if last else None
        need(frame['rooms'] == (['square'] if present else []) and
             ('_mist.exr' in frame['sha256']) == due, 'volume coverage')
        need(isinstance(tag, dict) and tag['recipe_sha256'] == recipe and
             (tag['origin'], tag['samples']) == (origin, samples), 'volume provenance')
        need(re.fullmatch('[a-f0-9]{64}', tag['source_sha256']) and
             tag['source_seconds'] == frame['seconds'] > 0 and
             0 <= tag['source_mist_seconds'] <= frame['seconds'], 'source receipt')
        if own:
            need(re.fullmatch('[a-f0-9]{64}', tag['air_sha256'] or '') and
                 tag['layer_seconds'] >= frame['mist'] > 0, 'volume receipt')
            replaced += 1
        else:
            need(tag['air_sha256'] is tag['layer_seconds'] is None and
                 frame['mist'] == tag['source_mist_seconds'], 'unplanned replacement')
    need(replaced == {'rolling': 177, 'zebra': 97}[sid], 'volume inventory')
    return dict(independent_volume=dict(recipe=recipe, samples=count, layers=replaced,
                                        retained_10=[354] if sid == 'rolling' else []))


def compare(edition, row, r):
    sid = row['id']
    p, s = edition['shots'][sid], r['source']
    scripts = edition['scripts']
    for k in ('parts', 'cables', 'joints'):
        need(r[k] == edition[k], f'{sid} inventory of {k}')
    need(r['cad_sha256'] == edition['assembly']['robot.glb'] and s['cad'] == edition['cad_id'],
         f'{sid} geometry')
    need(s['world'] == edition['worlds'][p['scene']]['sha1'][:16], f'{sid} scene')
    need(s['pass_script'] == scripts[pass_name(sid)]
         and r['generator'] == scripts['editor'] and r['typography'] == scripts[title_name(sid)]
         and s['blender'] == edition['blender'], f'{sid} edition')
    need((s['quality'], s['minimum'], s['no_mist'], s['track']) ==
         (dict(w=p['width'], h=1080, spp=p['samples'], noise=p['noise']),
          p['minimum'], False, p['track']), f'{sid} render settings')
    need((s['shot'], r['shot'], s['fps'], s['index'], r['first']) ==
         (sid, sid, FPS, row['start'], row['start']), f'{sid} position')
    n = row['frames']
    need(r['frames'] == s['frames'] == len(r['images']) == n, f'{sid} missing images')
    need(s['recording'] == row['source'] and s['source'] == edition['takes'][row['source']],
         f'{sid} recording')
    # robot_shots.bench pads synthetic joint curves by 100 ms on both sides.
    # This time origin belongs to the pose generator alone, not the film or music.
    start = .1 if sid in BENCH else row['from_s']
    need(s['camera'] == row['camera'] and s['speed'] == row['speed'] and
         abs(s['start'] - start) < 1e-9, f'{sid} camera or source timing')
    hashes = [receipt(row, item, k, start + k * s['speed'] / FPS)
              for k, item in enumerate(r['images'])]
    return dict(id=sid, first=row['start'], frames=n, bytes=r['bytes'],
                sha256=r['sha256'], source=s['source'], render=s['pass_script'],
                frame_receipts_sha256=hashlib.sha256(''.join(hashes).encode('ascii')).hexdigest(),
                distinct_exr=len(set(hashes)), mist=sum(len(i['sha256'])-1 for i in r['images']),
                **volume_run(sid, r))


def clip(edition, row, records, video):
    sid = row['id']
    cut, sheet, movie = records/(sid+'.json'), records/(sid+'.jpg'), video/(sid+'.mp4')
    r = read(cut)
    detail = compare(edition, row, r)
    need(movie.stat().st_size == r['bytes'] and sha(movie) == r['sha256'] and
         sha(sheet) == r['sheet'], f'{sid} media changed')
    st, = probe(movie)['streams']
    stream_video(st, row['frames'])
    return dict(detail, records_sha256=sha(cut), sheet_sha256=r['sheet'])


def metadata(chapters):
    lines = [';FFMETADATA1', 'title=GYRA Mk3 · Gravité',
             'comment=Film de simulation. Musique originale et bruitages créés avec Sound.']
    for lo, hi, title in chapters:
        lines.extend(('[CHAPTER]', f'TIMEBASE=1/{FPS}', f'START={lo}', f'END={hi}', f'title={title}'))
    return '\n'.join(lines) + '\n'


def program(path, chapters):
    data = probe(path)
    v, = [s for s in data['streams'] if s['codec_type'] == 'video']
    a, = [s for s in data['streams'] if s['codec_type'] == 'audio']
    stream_video(v, FRAMES)
    stream_audio(a, 'aac')
    need(len(data['chapters']) == len(chapters), 'chapter count')
    for ch, (lo, hi, name) in zip(data['chapters'], chapters, strict=True):
        base = Fraction(ch['time_base'])
        # QuickTime can round chapter markers to the nearest millisecond.
        need(ch['tags']['title'] == name and
             all(abs(ch[field]*base-Fraction(frame, FPS)) <= Fraction(1, 1000)
                 for field, frame in [('start', lo), ('end', hi)]), 'chapter boundary')
    # Inspect the actual presentation clock, including both sides of each splice.
    stamps = json.loads(run('ffprobe', '-v', 'error', '-select_streams', 'v:0',
                            '-show_packets', '-show_entries', 'packet=pts,flags',
                            '-of', 'json', path))['packets']
    packets = sorted(stamps, key=lambda x: x['pts'])
    need(len(packets) == FRAMES and all(p['pts'] * Fraction(v['time_base']) == Fraction(i, FPS)
         for i, p in enumerate(packets)), 'repeated or missing presentation timestamp')
    j = 0
    for shot, n in LENGTHS.items():
        need('K' in packets[j]['flags'], f'{shot} has no independent first frame')
        j += n
    run('ffmpeg', '-nostdin', '-v', 'error', '-xerror', '-threads', '2', '-i', path,
        '-map', '0:v:0', '-map', '0:a:0', '-f', 'null', '-')
    measured = subprocess.run([
        'ffmpeg', '-nostdin', '-hide_banner', '-nostats', '-xerror', '-i', path, '-map', '0:a:0',
        '-af', f'atrim=end_sample={SAMPLES},ebur128=peak=true', '-c:a', 'pcm_s16le',
        '-f', 's16le', '-'], capture_output=True, check=True)
    need(len(measured.stdout) == 4*SAMPLES, 'short decoded programme')
    summary = measured.stderr.decode().split('Summary:')[-1]
    audio = {name: float(re.search(r'\b' + field + r':\s*(-?\d+(?:\.\d+)?)', summary)[1])
             for name, field in [('integrated_LUFS', 'I'), ('range_LU', 'LRA'), ('peak_dBTP', 'Peak')]}
    need(audio['peak_dBTP'] < -1 and abs(audio['integrated_LUFS'] + 16) <= .25, 'AAC headroom')
    return dict(sha256=sha(path), bytes=path.stat().st_size, frames=FRAMES, fps=FPS, audio=audio,
                audio_samples=SAMPLES, rate=RATE, chapters=chapters, pts_checked=len(packets))


def assemble(target, video, wave, chapters):
    target = target.resolve()
    need(not target.exists(), f'refusing to overwrite {target}')
    with tempfile.TemporaryDirectory(dir=target.parent) as tmp:
        tmp = Path(tmp)
        queue, marks, draft = tmp/'picture.txt', tmp/'chapters.txt', tmp/'draft.mp4'
        # Simple filenames via links. No path quoting or quoting-dependent durations.
        for sid in LENGTHS:
            (tmp/(sid+'.mp4')).symlink_to((video/(sid+'.mp4')).resolve())
        queue.write_text(''.join(f"file '{sid}.mp4'\n" for sid in LENGTHS))
        marks.write_text(metadata(chapters), encoding='utf-8')
        run('ffmpeg', '-nostdin', '-v', 'error', '-xerror', '-n', '-f', 'concat', '-safe', '1',
            '-i', queue, '-i', wave, '-f', 'ffmetadata', '-i', marks, '-map', '0:v:0',
            '-map', '1:a:0', '-map_metadata', '2', '-map_chapters', '2', '-c:v', 'copy',
            '-c:a', 'aac', '-b:a', '320k', '-ar', str(RATE), '-movie_timescale', str(RATE),
            '-video_track_timescale', '24000', '-movflags', '+faststart', draft)
        report = program(draft, chapters)
        os.link(draft, target)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('records', type=Path, help='per-shot JSON and JPG files')
    parser.add_argument('video', type=Path, help='per-shot H.264 MP4 files')
    parser.add_argument('journal', type=Path, help='original mix journal')
    parser.add_argument('wave', type=Path, help='48 kHz, stereo 24-bit master')
    modes = parser.add_mutually_exclusive_group(required=True)
    modes.add_argument('--check', nargs='+', choices=list(LENGTHS), help='verify completed shots only')
    modes.add_argument('--assemble', type=Path, help='verify and mux the whole film')
    modes.add_argument('--verify', type=Path, help='verify an existing programme and all receipts')
    args = parser.parse_args()
    edition, score, marks = contract(args.journal, args.wave)
    want = args.check or list(LENGTHS)
    rows = []
    for row in score['shots']:
        if row['id'] in want:
            detail = clip(edition, row, args.records, args.video)
            rows.append(detail)
            print(row['id'], detail['frames'], detail['sha256'][:12], flush=True)
    if args.check:
        return
    need([s['id'] for s in rows] == list(LENGTHS), 'incomplete edition')
    if args.verify:
        m = program(args.verify, marks)
        need(read(args.verify.with_suffix('.json')) ==
             json.loads(json.dumps(dict(program=m, shots=rows, mix=edition['audio']))),
             'film or receipt mismatch')
    else:
        ledger = args.assemble.with_suffix('.json')
        need(not ledger.exists(), 'manifest exists')
        m = assemble(args.assemble, args.video, args.wave, marks)
        ledger.write_text(json.dumps(dict(program=m, shots=rows, mix=edition['audio']),
                                     indent=2, ensure_ascii=False)+'\n')
    print(m['sha256'], m['audio'])


if __name__ == '__main__':
    main()
