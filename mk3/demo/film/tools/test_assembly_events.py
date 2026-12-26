"""Small timing fixtures exercise the assembly clock without simulating or rendering."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from tools import assembly_events as cues


class AssemblyEvents(unittest.TestCase):
    def setUp(self):
        self.clock = dict(k=[[0., 2.], [.1, 2.], [.6, 1.], [.9, 0.], [1., -.4]], ease=False)
        self.shot = dict(id='r_assembly', rec='unfold', start=72, n=216, show=dict(build=self.clock))
        self.rec = dict(hz=60, t=[.002, .018, .034] + [n/60 for n in range(3, 31)],
                        info=dict(take='unfold'), touch={'wheelL / floor': [.022], 'wheelR / floor': [.022]})
        self.plan = dict(end=2., units={'drawer': {'t': 1., 'in': 'robot'}, 'rest': {'t': 1., 'stay': 1}},
                         pieces={'cover': {'in': 'drawer', 't': 1.2}, 'shaft': {'lock': {'of': 'drawer'}},
                                 'bolt': {'in': 'robot', 'pitch': .001, 't': .5},
                                 'line': {'in': 'robot', 't': .8, 'lay': True}})

    def report(self):
        return cues.spotting(self.shot, self.plan, self.rec)

    def test_exact_visual_clock(self):
        rows = self.report()
        self.assertAlmostEqual(rows['unit/drawer']['film_s'], (72 + 215*.6)/24)
        self.assertEqual(rows['unit/drawer']['sample'], 402000)
        self.assertNotIn('unit/rest', rows)
        self.assertIn('screw/bolt', rows)
        self.assertIn('cable/line', rows)
        self.assertGreater(rows['locked/drawer']['film_s'], rows['unit/drawer']['film_s'])
        self.assertGreater(rows['arm-stowed/F']['film_s'], rows['arm-stowed/R']['film_s'])
        marks = [r['film_s'] for r in rows.values()]
        self.assertEqual(marks, sorted(marks))

    def test_map_solver_time_to_pose_clock(self):
        rows = self.report()
        event = rows['touch/wheelL / floor']
        self.assertEqual(event, rows['touch/wheelR / floor'])
        self.assertAlmostEqual(event['physics_s'], .022)
        self.assertAlmostEqual(event['take_s'], 1.25/60)
        self.assertGreater(event['sample'], rows['handover/unfold']['sample'])

    def test_clock_must_run_backwards_after_opening_hold(self):
        self.clock['k'][2][1] = 2.
        with self.assertRaisesRegex(ValueError, 'clock vs plan'):
            self.report()

    def test_unsupported_interpolation(self):
        self.clock['ease'] = True
        with self.assertRaisesRegex(ValueError, 'unsupported'):
            self.report()

    def test_clipped_take(self):
        self.rec['t'] = self.rec['t'][:8]
        with self.assertRaisesRegex(ValueError, 'truncated take'):
            self.report()

    def test_wrong_solver_times(self):
        self.rec['t'][1] = .010
        with self.assertRaisesRegex(ValueError, 'wrong take'):
            self.report()

    def test_contact_outside_take(self):
        self.rec['touch']['wheelL / floor'] = [-.1]
        with self.assertRaisesRegex(ValueError, 'outside'):
            self.report()

    def test_missing_contact(self):
        del self.rec['touch']['wheelL / floor']
        with self.assertRaisesRegex(ValueError, 'missing initial'):
            self.report()

    def test_protect_prior_export(self):
        with TemporaryDirectory() as tmp:
            out = Path(tmp)/'events.json'
            out.with_suffix('.csv').write_text('earlier')
            with self.assertRaisesRegex(ValueError, 'choose new'):
                cues.main(None, None, out)
            self.assertEqual(out.with_suffix('.csv').read_text(), 'earlier')
            self.assertFalse(out.exists())
