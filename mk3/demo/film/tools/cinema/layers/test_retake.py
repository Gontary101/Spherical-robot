"""Independent volume metadata and diagnostic controls. No rendered image or network required."""
from copy import deepcopy
import json
import unittest

import retake as r
from retake import seal, deliver, m


class Inventory(unittest.TestCase):
    @staticmethod
    def make(sid, count):
        images = []
        for k in range(m.COUNTS[sid]):
            contributed = k in m.cpu_due(sid)
            final = (sid, k) == ('rolling', 354)
            included = k in m.due(sid)
            tag = dict(source_sha256='0'*64, recipe_sha256=deliver.VOLUME_RUNS[(sid, count)],
                       source_seconds=45., source_mist_seconds=.01, layer_seconds=25. if contributed else None,
                       air_sha256='1'*64 if contributed else None, samples=count if contributed else 10 if final else None,
                       origin='native54' if contributed else 'retained' if final else 'none')
            names = {'.exr': 'd'*64}
            if included:
                names['_mist.exr'] = 'e'*64
            images.append(dict(k=k, seconds=45., mist=19. if contributed else .01,
                               rooms=['square'] if sid == 'zebra' or k <= 354 else [],
                               native54=tag, sha256=names))
        return dict(images=images, source=dict(mist=count))

    def test_inventory(self):
        for sid in r.SQUARE:
            for n in (10, 64):
                with self.subTest(sid=sid, n=n):
                    q = self.make(sid, n)
                    rec = deliver.volume_run(sid, q)['independent_volume']
                    self.assertEqual(rec['retained_10'], [354] if sid == 'rolling' else [])
                    self.assertEqual(rec['layers'], len(m.cpu_due(sid)))

    def test_no_inferred_supersampling(self):
        for sid in r.SQUARE:
            q = self.make(sid, 10)
            for frame in q['images']:
                del frame['native54']
            self.assertEqual(deliver.volume_run(sid, q), {})
            q['source']['mist'] = 64
            with self.assertRaises(ValueError):
                deliver.volume_run(sid, q)

    def test_substitutions(self):
        for k, attr, value in [(0, 'recipe_sha256', 'a'*64), (0, 'samples', 10), (40, 'air_sha256', ''),
                               (352, 'layer_seconds', 1.), (57, 'samples', 0), (354, 'samples', 64),
                               (354, 'origin', 'native54'), (355, 'origin', 'retained')]:
            q = self.make('rolling', 64)
            q['images'][k]['native54'][attr] = value
            with self.subTest(k=k, attr=attr), self.assertRaises(ValueError):
                deliver.volume_run('rolling', q)
        q = self.make('zebra', 64)
        del q['images'][-1]['sha256']['_mist.exr']
        with self.assertRaises(ValueError):
            deliver.volume_run('zebra', q)


class Observations(unittest.TestCase):
    def setUp(self):
        def row(temporal):
            scores = {z: dict(ssim=.998, de00_mean=.25, de00_p95=1.0, de00_p99=1.4, fail=[])
                      for z in seal.LIMITS['zones']}
            if temporal:
                for x in scores.values():
                    x.update(temporal_p99=4.5, temporal_rms=.8)
            return scores
        self.picks = (0, 2, 278)
        self.s = dict(anchors={str(k):row(k == 2) for k in self.picks},
                      shown={str(k):row(bool(k)) for k in range(3)},
                      local={key:{z:dict(p99=4.5, rms=.8) for z in seal.LIMITS['zones']}
                             for key in ('02', '01', '12')}, anchors_passed=True, shown_passed=True)

    def test_rejection_remains_a_rejection(self):
        self.assertEqual(len(r.metrics(self.s, self.picks, True)), 12)
        self.s['anchors']['2']['full'].update(temporal_p99=6., fail=['temporal_p99'])
        self.s['local']['02']['full']['p99'] = 6.
        self.s['anchors_passed'] = False
        r.metrics(self.s, self.picks, False)
        with self.assertRaisesRegex(ValueError, 'temporal_p99'):
            r.metrics(self.s, self.picks, True)
        self.s['anchors_passed'] = True
        with self.assertRaises(ValueError):
            r.metrics(self.s, self.picks, False)

    def test_both_frame_rates(self):
        for site in ('anchors', 'shown'):
            s = deepcopy(self.s)
            s[site]['2']['centre']['temporal_p99'] = 6
            with self.assertRaises(ValueError):
                r.metrics(s, self.picks, True)
        del self.s['shown']['1']
        with self.assertRaises(ValueError):
            r.metrics(self.s, self.picks, True)

    def test_independent_inputs(self):
        self.s['shown']['2']['full']['ssim'] -= .0002
        with self.assertRaises(ValueError):
            r.metrics(self.s, self.picks, True)

    def test_no_infinite_or_unreported_failures(self):
        for bad in (float('nan'), False, -1, 1.6):
            row = deepcopy(self.s['anchors']['2']['full'])
            row['temporal_rms'] = bad
            with self.assertRaises(ValueError):
                seal.deviations(row, True)


if __name__ == '__main__':
    unittest.main()
