"""Read-only assembly spotting. Run with the selected ROBOT, cut and unfold take.

python tools/assembly_events.py tools/film_robot.json ../rec/unfold.json assembly.json
Positions are in the full film, from frame zero. Seating is a picture cue,
not a measured impact. Only the wheel contacts use the physics time series.
"""
from pathlib import Path
import csv
import hashlib
import json
import os
import sys

import numpy as np
HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE)]
import filmspec as fs  # noqa: E402
import robot_build as rb  # noqa: E402


HZ = 48000


def need(test, message):
    if not test:
        raise ValueError(message)


def digest(path):
    with path.open('rb') as src:
        return hashlib.file_digest(src, 'sha256').hexdigest()


def spotting(shot, plan, rec, fps=24):
    """Use exactly the curve in robot_shots.Actors.build, including n-1."""
    need(fps == 24 and shot['id'] == 'r_assembly' and shot['rec'] == 'unfold', 'wrong shot')
    need(shot['n'] >= 2 and shot['start'] >= 0, 'invalid shot interval')
    need(rec['info']['take'] == 'unfold' and rec['hz'] == 60 and len(rec['t']) >= 2
         and np.all(np.diff(rec['t']) > 0)
         and np.max(np.abs(np.asarray(rec['t']) - np.arange(len(rec['t'])) / rec['hz'])) < .00201, 'wrong take')
    clock = shot['show']['build']
    u, r = np.asarray(clock['k'], float).T
    need(clock['ease'] is False and u[0] == 0 and u[-1] == 1 and np.all(np.diff(u) > 0),
         'unsupported build clock')
    need(len(r) >= 3 and r[0] == r[1] and np.all(np.diff(r[1:]) < 0) and abs(r[0]-plan['end']) < .0001 and r[-1] < 0, 'clock vs plan')
    need((len(rec['t'])-1)/rec['hz'] >= -r[-1], 'truncated take')
    events = {}

    def add(kind, name, at, **extra):
        need(r[-1] <= at <= r[0], f'{name} beyond build clock')
        fraction = float(np.interp(at, r[:0:-1], u[:0:-1]))
        local = (shot['n']-1)*fraction
        frame = shot['start'] + local
        seconds = frame/fps
        need(abs(float(fs.val(clock, local/(shot['n']-1))) - at) < 1e-8, 'reverse timing mismatch')
        label = kind + '/' + name
        need(label not in events, 'duplicate cue')
        events[label] = dict(film_s=seconds, sample=round(HZ*seconds), frame=round(frame),
                             local_frame=local, plan_s=at, **extra)

    for label in ('pieces', 'units'):
        for name, row in plan[label].items():
            if 't' not in row or row.get('stay'):
                continue
            kind = ('unit' if label == 'units' else 'cable' if row.get('lay')
                    else 'screw' if row.get('pitch') else 'piece')
            add(kind, name, row['t'], parent=row['in'])
    for name in sorted({m['lock']['of'] for m in plan['pieces'].values() if 'lock' in m}):
        motion = plan['units'].get(name) or plan['pieces'][name]
        add('locked', name, motion['t'] - rb.TURNED)
    for name, (stowed, extended) in rb.OPEN.items():
        add('arm-start', name, extended)
        add('arm-stowed', name, stowed)
    add('descent', 'start', rb.RISE[1])
    add('handover', 'unfold', 0.)
    wheel_times = {n: v[0] for n, v in rec['touch'].items() if n.startswith(('wheelL / ', 'wheelR / ')) and v[0] < -r[-1]}
    need(len(wheel_times) == 2 and len({n.split(' / ')[0] for n in wheel_times}) == 2, 'missing initial contact')
    for pair, at in wheel_times.items():
        need(rec['t'][0] <= at <= rec['t'][-1], 'contact outside the take')
        # FS.pose reads at exact n/hz. The 500 Hz solver saved those poses
        # on nearby time steps (first sample 2 ms), so project the event
        # onto this clock before inverting the assembly curve.
        take_s = float(np.interp(at, rec['t'], np.arange(len(rec['t'])) / rec['hz']))
        add('touch', pair, -take_s, physics_s=at, take_s=take_s)
    return dict(sorted(events.items(), key=lambda item: item[1]['film_s']))


def catalogue(cut, recording):
    """Tie all cue times to the cut, the checked CAD motion and the recorded first wheel contact."""
    cut, recording = Path(cut), Path(recording)
    home = Path(fs.ROBOT)
    source = Path(os.environ.get('FILM') or Path(fs.HERE)/'film.json')
    film = json.loads(source.read_bytes())
    selection = film['robot']['shots']
    need(selection[:2] == ['r_parts', 'r_assembly'], 'shot order changed')
    studio = json.loads(cut.read_bytes())
    shots = {s['id']: s for s in studio['shots']}
    fps = film['fps']
    need(fps == studio['fps'], 'different rates')
    start = round(fps*shots['r_parts']['dur'])
    shot = dict(shots['r_assembly'], start=start, n=round(fps*shots['r_assembly']['dur']))
    need((start, shot['n']) == (72, 216), 'changed duration')
    for kind in ('layout','build'):
        need(not rb.proven(kind), f'open {kind} violations')
    plan = json.loads((home/rb.OUT).read_bytes())
    rec = json.loads(recording.read_bytes())
    need(recording.name == 'unfold.json', 'wrong recording name')
    import robot_cut
    need(robot_cut.cut(plan)[1] == shot['show']['build'], 'different assembly curve')
    rows = spotting(shot, plan, rec, fps)
    bound = [source, cut, recording, home/rb.OUT, home/'robot.glb', home/'robot_proof.json',
             Path(fs.__file__), Path(rb.__file__), Path(fs.HERE)/'robot_shots.py', Path(__file__)]
    identity = {p.name: digest(p) for p in bound}
    need(len(identity) == len(bound), 'ambiguous source names')
    return dict(audio_hz=HZ, fps=fps, start=start, count=shot['n'], sources=identity, events=rows)


def main(cut, recording, out):
    need(out.suffix == '.json' and not out.exists() and not out.with_suffix('.csv').exists(),
         'choose new .json and .csv destinations')
    data = catalogue(cut, recording)
    rows = data['events']
    out.write_text(json.dumps(data, indent=2, allow_nan=False))
    with out.with_suffix('.csv').open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['cue', 'film_s', 'sample', 'frame', 'local_frame', 'plan_s', 'parent'])
        for key, row in rows.items():
            writer.writerow([key, *(row.get(k, '') for k in ('film_s','sample','frame','local_frame','plan_s','parent'))])
    print(len(rows), 'events in', out)


if __name__ == '__main__':
    main(*map(Path,sys.argv[1:]))
