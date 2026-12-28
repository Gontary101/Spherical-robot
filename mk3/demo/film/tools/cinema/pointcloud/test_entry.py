"""Verify the mapping and the limits of the isolated Blender entry point."""
import hashlib
import json
from pathlib import Path
import struct
import unittest

import entry


class ScanTable(unittest.TestCase):
    def setUp(self):
        here = Path(__file__).parent
        self.table = json.loads(entry.verified(here / 'frames.json', entry.TABLE))
        entry.verified(here / 'points.py', entry.MODULE)
        self.args = ['/stage/crowd.py', 'sense', '--root', '/stage/crowd', *entry.FLAGS]

    def calls(self, frames):
        return entry.plan([*self.args, '--frames', frames], self.table)[2]

    def test_entire_display(self):
        calls = self.calls(','.join(map(str, range(120))))
        self.assertEqual(len(calls), 51)
        self.assertEqual(sum(r['n'] * len(r['frames']) for r in calls), 468051)
        self.assertEqual([k for row in calls for k in row['frames']], list(range(120)))
        for row in calls:
            for k in row['frames']:
                self.assertEqual(self.table[k], [row['scan'], row['n'], row['sha256']])
            packed = struct.pack('<f', 0.0055) * row['n']
            self.assertEqual(row['radius_sha256'], hashlib.sha256(packed).hexdigest())

    def test_restart_reloads_current_scan(self):
        self.assertEqual([r['frames'] for r in self.calls('0,1,2')], [[0], [1, 2]])
        self.assertEqual(self.calls('1')[0]['sha256'], self.calls('2')[0]['sha256'])
        self.assertEqual(self.calls('2')[0]['frames'], [2])

    def test_selection(self):
        for bad in ['0,1,1', '120', '-1', '2,0']:
            with self.subTest(bad=bad), self.assertRaises(RuntimeError):
                self.calls(bad)

    def test_limits(self):
        for i, replacement in [(1, 'people'), (3, '/other/crowd'), (5, '960'), (7, '40')]:
            with self.subTest(index=i), self.assertRaises(RuntimeError):
                args = self.args.copy()
                args[i] = replacement
                entry.plan([*args, '--frames', '0'], self.table)


if __name__ == '__main__':
    unittest.main()
