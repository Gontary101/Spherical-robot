"""A 50 Hz velocity reversal is not a camera-clock duplicate."""
import hashlib
import json
import campus_clock
from pathlib import Path
import tempfile
import unittest

import numpy as np

from campus_cadence import columns, inspect


class Cadence(unittest.TestCase):
    def setUp(self):
        self.t = np.array([.002, .018, .034, .050, .068, .084, .100])
        self.base = np.zeros((7, 2))
        self.actors = np.zeros((7, 11, 5))
        self.actors[:, 5, 0] = [.016, .016, 0., .016, 0., 0., 0.]
        self.actors[:5, 5, 4] = .8
        self.actors[[2, 4], 5, 3] = 3.142
        self.names = ["person0", "person1", "person2", "person3", "person4",
                      "lane0", "lane1", "lane2", "car", "barrier", "dogball"]

    def test_pair_and_provenance(self):
        r = dict(hz=60, info=dict(mission="daily_round"), law={},
                 bodies={"base": [0.]*49}, t=self.t.tolist(), people=self.actors.tolist())
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            first, replay = (root/name for name in ("first", "second"))

            def record(key, path):
                data = json.dumps(r, separators=(",", ":")).encode()
                path.write_bytes(data)
                evidence = dict(source_sha256=hashlib.sha256(data).hexdigest(), frames=len(self.t))
                (root/(key+".json")).write_text(json.dumps(evidence))

            record("original", first)
            record("replay", replay)
            pair = campus_clock.compare(first, replay, root)
            self.assertEqual(pair["duplicate_rows"], 2)
            self.assertEqual(pair["review_reversals"], {"lane0": 3})
            with self.assertRaisesRegex(ValueError, "independent"):
                campus_clock.compare(first, first, root)
            replay.write_bytes(replay.read_bytes()+b" ")
            with self.assertRaisesRegex(ValueError, "source"):
                campus_clock.compare(first, replay, root)
            for row in r["people"]:
                row[1][0] += .01
            record("replay", replay)
            with self.assertRaisesRegex(ValueError, "telemetry"):
                campus_clock.compare(first, replay, root)
            r["people"][1][1][0] += .001
            record("replay", replay)
            with self.assertRaisesRegex(ValueError, "50 Hz"):
                campus_clock.compare(first, replay, root)

    def test_extract(self):
        r = dict(hz=60, info=dict(mission="daily_round"), law={},
                 bodies={"base": [0.]*49}, t=self.t.tolist(), people=self.actors.tolist())
        with tempfile.TemporaryDirectory() as d:
            f = Path(d)/"round.json"
            f.write_text(json.dumps(r, separators=(",", ":")))
            run = inspect(*columns(f)[:4])
        self.assertEqual(run["actor_ticks"], 5)
        self.assertEqual(run["pedestrians"]["lane0"]["near_reversals_s"], [.04, .06, .08])
        self.assertEqual(run["pedestrians"]["person0"]["reversals"], 0)

    def test_mismatch(self):
        for k in (0, 3):
            actors = self.actors.copy()
            actors[k, 5, 0] += .003
            with self.assertRaises(ValueError):
                inspect(self.names, self.t, actors, self.base)
