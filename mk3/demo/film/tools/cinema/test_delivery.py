"""Film verification is independent of the mechanical release decision."""
import copy
from fractions import Fraction
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).parent))
import deliver as d

BASE = d.HERE
EDITION = d.read(BASE / 'edition.json')


def score():
    start = 0
    shots = []
    for sid, n in d.LENGTHS.items():
        shots.append(dict(id=sid, frames=n, start=start, sample_in=start*2000,
                          sample_out_exclusive=(start+n)*2000))
        start += n
    return dict(fps=24, frames=3043, samples=6086000, shots=shots)


def stub(sid):
    row = next(s for s in score()['shots'] if s['id'] == sid)
    row.update(camera={'lens': 50}, source='unfold', from_s=0, speed=1.)
    p = EDITION['shots'][sid]
    e = EDITION['scripts']
    source = dict(quality=dict(w=1920, h=1080, spp=p['samples'], noise=p['noise']),
                  minimum=p['minimum'], mist=10, no_mist=False, track=p['track'],
                  recording=row['source'], source=EDITION['takes'][row['source']],
                  world=EDITION['worlds'][p['scene']]['sha1'][:16], blender='5.0.1',
                  cad=EDITION['cad_id'], fps=24, shot=sid, index=row['start'],
                  frames=row['frames'], camera=dict(row['camera']), speed=row['speed'],
                  pass_script=e[{'wide': 'paving', 'desk': 'library', 'r_assembly': 'assembly',
                                 'lane': 'lane'}.get(sid, 'crowd' if sid in EDITION['crowd']['scope']
                                                     else 'picture')],
                  start=.1 if sid in d.BENCH else row['from_s'])
    images = [dict(k=k, frame=k, seed=k, shot=sid, start=row['start'],
                   time=round(source['start'] + k/24, 8), rooms=[],
                   sha256={'.exr': f'{k:064x}'}, image={'luma':[10, 90, 211]})
              for k in range(row['frames'])]
    return row, dict(parts=1261, cables=35, joints=454, cad_sha256=EDITION['assembly']['robot.glb'],
                     generator=e['editor'], typography=e['people_typography' if sid == 'people' else 'typography'], shot=sid, source=source,
                     first=row['start'], frames=row['frames'], images=images,
                     bytes=42, sha256='9'*64)


class Timing(unittest.TestCase):
    def test_chapter_edges(self):
        plan = score()
        chapters = d.timing(plan)
        self.assertEqual(len(chapters), 7)
        self.assertEqual([lo for lo, _, _ in chapters], [0,607,727,1459,1843,2275,2534])
        self.assertEqual(sum(hi-lo for lo,hi,_ in chapters), 3043)
        self.assertEqual(sum(d.LENGTHS.values())*2000, d.SAMPLES)
        self.assertEqual(d.metadata(chapters).count('TIMEBASE=1/24'), 7)

    def test_one_missing_sample_or_one_duplicate_frame(self):
        for key in ('sample_in', 'sample_out_exclusive', 'frames', 'start'):
            with self.subTest(key=key):
                plan = score()
                plan['shots'][10][key] += 1
                with self.assertRaises(ValueError):
                    d.timing(plan)

    def test_missing_and_reordered_shots(self):
        plan = score()
        plan['shots'][9:12] = reversed(plan['shots'][9:12])
        with self.assertRaises(ValueError):
            d.timing(plan)
        with self.assertRaises(ValueError):
            d.timing(dict(plan, shots=score()['shots'][:-1]))

    def test_mp4_intervals(self):
        self.assertEqual(d.interval(dict(duration_ts=3043000, time_base='1/24000')),
                         Fraction(3043,24))
        a = dict(duration_ts=d.SAMPLES, time_base='1/48000', channels=2,
                 codec_name='aac', sample_rate='48000', start_pts=0)
        d.stream_audio(a, 'aac')
        for change in (dict(start_pts=1), dict(duration_ts=6085999), dict(channels=1)):
            with self.assertRaises(ValueError):
                d.stream_audio({**a, **change}, 'aac')


class Contracts(unittest.TestCase):
    def test_render_inputs(self):
        self.assertEqual(list(EDITION['shots']), list(d.LENGTHS))
        for source, file in [('editor','edit.py'), ('typography','words.py'), ('picture','reel.py')]:
            self.assertEqual(EDITION['scripts'][source], d.sha(BASE/file))
        self.assertEqual(EDITION['models']['camera_guide'], d.sha(BASE/'guide.json'))
        self.assertEqual(EDITION['assembly']['film.json'], d.sha(BASE/'plan.json'))
        self.assertEqual(EDITION['assembly']['film_robot.json'], d.sha(BASE.parent/'film_robot.json'))
        self.assertEqual(EDITION['sources']['robot_build.json'], d.read(BASE/'shutter.json')['plan_sha256'])
        self.assertEqual(EDITION['sources']['robot_build.json'], d.read(BASE/'compare.json')['new_plan'])
        with tempfile.TemporaryDirectory() as work:
            fresh = Path(work)/'build.py'
            subprocess.run(['patch', '--silent', '--fuzz=0', '-o', fresh, BASE/'reel.py',
                            BASE/'assembly.patch'], check=True)
            self.assertEqual(d.sha(fresh), EDITION['scripts']['assembly'])

    def test_bench_roll_in_is_not_film_time(self):
        for sid in d.BENCH:
            row, shot = stub(sid)
            d.compare(EDITION, row, shot)
            shot['source']['start'] = 0.
            with self.assertRaisesRegex(ValueError,'source timing'):
                d.compare(EDITION, row, shot)

    def test_only_crossing_has_avoidance_message(self):
        for sid in d.LENGTHS:
            row, shot = stub(sid)
            d.compare(EDITION, row, shot)
            wrong = 'typography' if sid == 'people' else 'people_typography'
            with self.subTest(sid=sid), self.assertRaisesRegex(ValueError, 'edition'):
                d.compare(EDITION, row, dict(shot, typography=EDITION['scripts'][wrong]))

    def test_bad_image_or_edition(self):
        row, shot = stub('r_assembly')
        d.compare(EDITION, row, shot)
        for key,value in [('parts',1247), ('first',73), ('cables',34),
                          ('generator','bad'), ('typography','bad'), ('cad_sha256','bad')]:
            with self.subTest(key=key), self.assertRaises(ValueError):
                d.compare(EDITION, row, {**shot, key:value})
        for key,value in [('camera',{}),('start',1),('cad','bad'),('source','bad'),
                          ('pass_script',EDITION['scripts']['picture']),('world','bad')]:
            with self.subTest(key=key), self.assertRaises(ValueError):
                d.compare(EDITION, row, dict(shot,source={**shot['source'],key:value}))
        for key,value in [('time',.0001), ('seed',2), ('k',1),
                          ('rooms',['lobby']), ('sha256',{'.exr':'nonsense'}),
                          ('image',dict(luma=[10.,10.,10.]))]:
            x = copy.deepcopy(shot)
            x['images'][0][key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                d.compare(EDITION,row,x)

    def test_reject_crossed_gait_passes(self):
        for sid in d.LENGTHS:
            row, shot = stub(sid)
            d.compare(EDITION, row, shot)
            for other in ('picture', 'assembly', 'crowd', 'lane', 'paving', 'library'):
                digest = EDITION['scripts'][other]
                if digest != shot['source']['pass_script']:
                    wrong = dict(shot, source=dict(shot['source'], pass_script=digest))
                    with self.subTest(sid=sid, other=other), self.assertRaisesRegex(ValueError, 'edition'):
                        d.compare(EDITION, row, wrong)

    def test_mist_and_atrium(self):
        row, shot = stub('ramp')
        for k,r in enumerate(shot['images']):
            r['rooms'] = ['hall'] if k != 1 else ['lobby']
            if k%2 == 0 or k in (1,len(shot['images'])-1):
                r['sha256']['_mist.exr'] = '8'*64
        report = d.compare(EDITION, row, shot)
        self.assertEqual(report['mist'], 98)
        del shot['images'][-1]['sha256']['_mist.exr']
        with self.assertRaisesRegex(ValueError,'mist'):
            d.compare(EDITION, row, shot)


if __name__ == '__main__':
    unittest.main()
