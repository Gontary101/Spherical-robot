"""Optical adjudication with synthetic data only. Real inputs are checked by reference.py."""
import copy
import unittest

import reference as h
import retake
import seal


def group():
    zones = seal.LIMITS['zones']

    def values(motion):
        base = dict(ssim=.9991, de00_mean=.16, de00_p95=.78, de00_p99=1.1, fail=[])
        if motion:
            base.update(temporal_rms=1., temporal_p99=3.)
        return {zone: copy.deepcopy(base) for zone in zones}

    return dict(anchors={str(k): values(k == 2) for k in h.PICKS},
                shown={str(k): values(k != 0) for k in range(3)},
                anchors_passed=True, shown_passed=True,
                local={tag: {zone: dict(rms=1., p99=3.) for zone in zones}
                       for tag in ('02', '01', '12')})


def set_motion(g, tag, zone, rms, p99):
    key = 'anchors' if tag == '02' else 'shown'
    row = g[key][tag[-1]][zone]
    row.update(temporal_p99=p99, temporal_rms=rms)
    row['fail'] = [name for name in seal.TEMPORAL if row[name] > seal.LIMITS[name + '_max']]
    g['local'][tag][zone] = dict(p99=p99, rms=rms)
    g[key + '_passed'] = not any(z['fail'] for frame in g[key].values() for z in frame.values())


class IndependentReference(unittest.TestCase):
    def setUp(self):
        self.observed = {p: group() for p in h.PAIRS}
        self.old = self.observed['candidate_vs_gpu']
        self.new = self.observed['candidate_vs_ref256']
        set_motion(self.old, '02', 'full', 1.2, 5.144401550292969)
        set_motion(self.new, '02', 'full', .4, 1.)

    def decide(self):
        recorded = [item for name, g in self.observed.items() for item in h.flags(name, g)]
        return h.decision(self.observed, recorded, retake.metrics)

    def test_record_both(self):
        rows, summary = self.decide()
        self.assertEqual(len(rows), 12)
        self.assertEqual(summary['original_control_failures'], [h.OBSERVED])
        self.assertFalse(self.old['anchors_passed'])
        self.assertTrue(summary['reference_12hz_passed'])
        self.assertTrue(summary['reference_24hz_passed'])

    def test_no_rounding(self):
        set_motion(self.old, '02', 'full', 1.2, 5.1444)
        with self.assertRaises(ValueError):
            self.decide()

    def test_must_improve_both(self):
        for rms, p99 in ((1.1, 2.), (.41, 3.)):
            set_motion(self.new, '02', 'full', rms, p99)
            with self.subTest(rms=rms), self.assertRaises(ValueError):
                self.decide()

    def test_display_required(self):
        for g in (self.old, self.new):
            for tag in ('01', '12'):
                for zone in ('full', 'centre'):
                    set_motion(g, tag, zone, 1., 5.000001)
                    with self.subTest(tag=tag, zone=zone), self.assertRaises(ValueError):
                        self.decide()
                    set_motion(g, tag, zone, 1., 5.)
        self.decide()

    def test_late_control_required(self):
        del self.new['anchors'][str(h.PICKS[-1])]
        with self.assertRaises(ValueError):
            self.decide()

    def test_extra_failure(self):
        set_motion(self.old, '02', 'centre', .9, 6.)
        with self.assertRaises(ValueError):
            self.decide()

    def test_false_verdict(self):
        self.old['anchors_passed'] = True
        with self.assertRaises(ValueError):
            self.decide()

    def test_incomplete_table(self):
        del self.observed['cpu_vs_ref256']
        with self.assertRaises(ValueError):
            self.decide()

    def test_inventory(self):
        with self.assertRaises(ValueError):
            h.decision(self.observed, [], retake.metrics)
        with self.assertRaises(ValueError):
            h.decision(self.observed, [h.OBSERVED, h.OBSERVED], retake.metrics)

    def test_retained_control_failures(self):
        set_motion(self.observed['gpu_vs_ref256'], '02', 'full', 2.8, 8.)
        self.decide()
        with self.assertRaises(ValueError):
            h.decision(self.observed, [h.OBSERVED], retake.metrics)


if __name__ == '__main__':
    unittest.main()
