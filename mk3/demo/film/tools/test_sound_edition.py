"""Signal and timing checks requiring no private source material or browser."""
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import sound_edition as edition


class EditionTests(unittest.TestCase):
    def test_antiphase_energy_survives(self):
        # A single non-tonal, equal energy event should be visible even when
        # exact left/right cancellation would make the mono signal zero.
        sample = np.zeros((3 * edition.SAMPLES, 2), 'f')
        sample[edition.SAMPLES + 1500] = [.5, -.5]
        power, envelope = edition.analyse(sample)
        self.assertEqual(len(power), 3)
        self.assertGreater(power[1].min(), power[2].max())
        self.assertEqual(envelope.tolist(), [0, 0, 0, 255, 0, 0])
        same = np.abs(sample)
        self.assertTrue(np.array_equal(power, edition.analyse(same)[0]))

    def test_reject_partial_or_invalid_master(self):
        for size in (1999, 2001):
            with self.assertRaisesRegex(ValueError, 'whole stereo'):
                edition.analyse(np.zeros((size, 2)))
        for scale in (0, 1, np.nan, np.inf):
            with self.assertRaisesRegex(ValueError, 'silent or clipped'):
                edition.analyse(np.full((2000, 2), scale))

    def test_workprint(self):
        self.assertEqual(len(self.material()['shots']), 22)
        journal = self.material()
        chapters, events = edition.cues(journal)
        self.assertEqual(len(chapters), 8)
        self.assertIn('ruelle', chapters[-1]['text'])
        self.assertEqual(len(events), 10)
        self.assertEqual(events[7], ('Ballon', 4592894 / edition.RATE))
        journal['shots'][-2]['take'] = 'round'
        self.assertNotIn('attendant', edition.cues(journal)[0][-1]['text'])

    def test_reject_broken_journal(self):
        d = self.material()
        d['edits'].pop()
        with self.assertRaisesRegex(ValueError, 'missing audio cue'):
            edition.cues(d)
        d['shots'][4]['start'] += 1
        with self.assertRaisesRegex(ValueError, 'continuous'):
            edition.cues(d)
        d['score'] = 'other'
        with self.assertRaisesRegex(ValueError, '3,043'):
            edition.cues(d)

    @staticmethod
    def material():
        names = ('r_parts r_assembly r_drive r_arm r_pack r_clear r_section home wide '
                 'zebra kerb_low people sense rolling ramp stairs push getup cafe desk lane end').split()
        offsets = (0, 72, 288, 341, 403, 461, 547, 607, 727, 883, 1075, 1171, 1339,
                   1459, 1843, 2035, 2275, 2371, 2534, 2678, 2827, 2971, 3043)
        shots = [dict(id=k, start=a, frames=b-a, take='missing' if k == 'lane' else 'test')
                 for k, a, b in zip(names, offsets, offsets[1:])]
        def event(shot, sample, **extra):
            return dict(bus='foley', shot=shot, sample=sample, **extra)
        edits = [event('r_assembly', 381100, cue='piece/pinion'),
                 event('r_assembly', 553038, cue='touch/wheelL / pavement_s'),
                 event('r_pack', 899480, cue='battery seated'),
                 event('kerb_low', 2200010, pair='wheelL / zebra_gutter'),
                 event('stairs', 4150000, carrier='front'),
                 event('stairs', 4160000, carrier='rear'),
                 event('stairs', 4170000, carrier='wheels'),
                 event('push', 4592894),
                 event('getup', 4850000, pair='wheelL / pavement_s'),
                 event('getup', 4970000, pair='wheelR / pavement_s')]
        return dict(score='gravity', fps=24, frames=3043, samples=6086000, shots=shots, edits=edits)


if __name__ == '__main__':
    unittest.main()
