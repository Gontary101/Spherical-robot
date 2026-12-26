"""One brief impact can occur between consecutive 100 Hz mission checks."""
from types import SimpleNamespace
import unittest

import contact_log


class ContactLog(unittest.TestCase):
    def test_short_impact(self):
        names = ["capL", "ball0_0", "ground", "person3"]
        model = SimpleNamespace(ngeom=4, geom=lambda i: SimpleNamespace(name=names[i]))
        sim = SimpleNamespace(r=SimpleNamespace(m=model), kind=[3, 1, 0, 2], t=495.)
        rows = {"capL / ball0_0": [[70.04125, 70.04975, 823.939, 4.7076]],
                "wheelL / ground": [[0., 95., 100., .03]]}
        meter = SimpleNamespace(out={"onsets": rows}, _forces=SimpleNamespace(elapsed=95.))
        score = dict(touches=[], score=dict(touches=0), passed=False)
        contact_log.attach(score, sim, meter)
        self.assertEqual(score["touches"], [])
        self.assertEqual(score["score"], {"touches": 0, "refined_touches": 1})
        self.assertFalse(score["passed"])
        self.assertEqual(score["contact_window_s"], [400., 495.])
        event, = score["refined_touches"]
        self.assertEqual(event["first_s"], 470.04125)
        self.assertEqual(event["last_s"], 470.04975)
        self.assertEqual(event["records"][0]["part"], "capL")
        self.assertEqual(rows["capL / ball0_0"][0][0], 70.04125)

    def test_rearm(self):
        rows = {"capL / crate": [[1., 1.5, 90., 1.], [3.51, 3.52, 50., .2]],
                "capR / crate": [[2.5, 2.505, 10., .01]], "armF / person3": [[2., 2.4, 6., .03]]}
        events = contact_log.physical_contacts(rows, {"crate", "person3"})
        self.assertEqual([x["thing"] for x in events], ["crate", "person3", "crate"])
        self.assertEqual(len(events[0]["records"]), 2)
