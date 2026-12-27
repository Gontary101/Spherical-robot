"""Deterministic tests. No seed consumption, reserved inputs or writes to project trees."""

import copy
import math
import unittest

import ball_report as gate
import capture
from scenarios import cases, inspection, picture


class Report(unittest.TestCase):
    def reason(self, w, expected):
        before = copy.deepcopy(w)
        d = gate.decide(w)
        self.assertEqual(d.reason, expected)
        self.assertEqual(before, w)
        if expected != "report":
            self.assertIsNone(d.xy)
            self.assertIsNone(d.measured_at)
            self.assertFalse(d.report)

    def test_allowed(self):
        w = inspection()
        w["source"] = w["final"] = (0.0, 1.0, -5.0, 3.0)
        w["pictures"][-1]["finds"][0].update(at=(0.05, 0.03))
        d = gate.decide(w)
        self.assertTrue(d.report)
        self.assertEqual(d.xy, (-5.03, 3.05))
        self.assertEqual(d.measured_at, 2.8)
        self.assertEqual(d.support_at, 0.4)
        self.assertGreaterEqual(d.angle_bound_deg, gate.MIN_ANGLE)

    def test_failed_look(self):
        for changes in ({"done": False}, {"arrival": None}, {"done": 1}):
            self.reason(dict(inspection(), **changes), "inspection_failed")
        for changes in ({"arrival": 2.3}, {"arrival": -0.1}, {"now": 46.0}):
            self.reason(dict(inspection(), **changes), "inspection_clock")

    def test_stale(self):
        self.reason(dict(inspection(), now=3.21), "terminal_clock")
        w = inspection()
        w["pictures"][-2]["t"] = 2.05
        self.reason(w, "terminal_clock")
        w = inspection()
        w["pictures"][-2]["t"] = 2.799
        self.reason(w, "terminal_clock")

    def test_empty(self):
        for i in (-2, -1):
            w = inspection()
            w["pictures"][i]["finds"].clear()
            self.reason(w, "terminal_miss")

    def test_clock(self):
        for t in (3.01, 2.6, 0.1):
            w = inspection()
            w["pictures"][-1]["t"] = t
            self.reason(w, "invalid_input")

    def test_thresholds(self):
        for i in (-1, -2):
            for value in (0.15, 0.19, 0.3):
                w = inspection()
                w["pictures"][i]["finds"][0]["conf"] = value
                self.reason(w, "weak_terminal")
        w = inspection()
        w["pictures"][0]["finds"][0]["conf"] = 0.15
        self.reason(w, "report")

    def test_invalid_floats(self):
        for attr in ("sd", "conf"):
            for value in (float("nan"), float("inf"), -1, True):
                w = inspection()
                w["pictures"][-1]["finds"][0][attr] = value
                self.reason(w, "invalid_input")
        self.reason(dict(inspection(), now=float("nan")), "invalid_input")

    def test_measurement(self):
        for attr, value in (("fit", None), ("fit", False), ("fit", 1), ("sd", 0.16)):
            w = inspection()
            w["pictures"][-1]["finds"][0][attr] = value
            self.reason(w, "unmeasured_or_far")
        w = inspection()
        w["pictures"][-1]["xy"] = (-2.51, 0)
        self.reason(w, "unmeasured_or_far")

    def test_frame(self):
        for changes in ({"continuous": False}, {"source": None}, {"final": None}):
            self.reason(dict(inspection(), **changes), "registration_lost")
        self.reason(dict(inspection(), final=(1.0, 0.0, 0.26, 0.0)), "registration_shift")
        self.reason(dict(inspection(), final=(0.3, 0.0, 0.0, 0.0)), "invalid_input")

    def test_ambiguity(self):
        self.reason(dict(inspection(), anchors=[]), "ambiguous_request")
        self.reason(dict(inspection(), anchors=[(0.0, 0.0), (0.22, 0.0)]), "ambiguous_request")
        w = inspection()
        w["pictures"][-1]["finds"].append(dict(w["pictures"][-1]["finds"][0], at=(0.21, 0.0)))
        self.reason(w, "ambiguous_terminal")
        w = inspection()
        w["pictures"][-1]["finds"][0]["at"] = (0.23, 0.0)
        self.reason(w, "inconsistent_terminal")

    def test_predictions_have_no_authority(self):
        w = inspection()
        w.update(sure=True, measured=True, objects=[{"cls": "ball", "conf": 0.99, "sure": True}])
        w["pictures"] = []
        self.reason(w, "missing_pictures")

    def test_rear_and_simultaneous(self):
        w = inspection()
        w["pictures"][-1] = picture(2.8, (-1.1, 0), side=-1)
        w["pictures"][-2] = picture(2.6, (-1.1, 0), side=-1)
        self.reason(w, "report")
        w["pictures"].append(dict(w["pictures"][-1], side=1, finds=[]))
        self.reason(w, "report")
        w["pictures"][-2]["side"] = 1
        self.reason(w, "invalid_input")

    def test_bearing(self):
        w = inspection()
        w["pictures"][-2]["side"] = -1
        self.reason(w, "unmeasured_or_far")

    def test_parallax(self):
        w = inspection()
        w["pictures"][0] = picture(0.4, (-1.1, 0))
        self.reason(w, "missing_baseline")
        w["pictures"][0] = picture(0.4, (-2.3, 0))
        self.reason(w, "insufficient_parallax")
        w["pictures"][0] = picture(-0.01, (-1.5, -1))
        self.reason(w, "missing_baseline")

    def test_indistinguishable(self):
        rows = list(cases())
        self.assertTrue(rows[0][1])
        self.assertFalse(rows[-1][1])
        self.assertEqual(rows[0][2], rows[-1][2])
        for _, _, w in (rows[0], rows[-1]):
            self.assertTrue(gate.decide(w).report)

    def test_disk(self):
        self.assertEqual(gate.angle_bound((0.0, 0.0), (1.0, 0.0), (0.0, 0.0)), 0.0)
        for degrees in range(0, 181, 5):
            phi = math.radians(degrees)
            a, b = (1.1, 0.0), (2.0 * math.cos(phi), 2.0 * math.sin(phi))
            bound = gate.angle_bound(a, b, (0.0, 0.0))
            for theta in range(360):
                x = 0.1 * math.cos(math.radians(theta))
                y = 0.1 * math.sin(math.radians(theta))
                u = math.atan2(a[1] - y, a[0] - x)
                v = math.atan2(b[1] - y, b[0] - x)
                self.assertGreaterEqual(
                    math.degrees(abs(math.remainder(u - v, math.tau))) + 1.0e-10, bound
                )

    def test_label_exclusion(self):
        w = inspection()
        for p in w["pictures"]:
            p["finds"][0]["true"] = "lost"
            p["finds"][0]["size"] = (100.0, 100.0, 100.0)
        clean = capture.observations(w)
        self.assertNotIn("'true'", str(clean))
        self.assertNotIn("'size'", str(clean))
        self.assertEqual(gate.decide(w), gate.decide(dict(w, pictures=clean)))

    def test_development_only(self):
        self.assertEqual(capture.DEV_SEEDS, tuple(range(6)))
        for illegal in (True, 6, -1, "1"):
            with self.assertRaises(ValueError):
                capture.run(illegal)


class ProjectInputs(unittest.TestCase):
    def test_memory_retains_old_evidence(self):
        import memory
        import seen

        m = memory.Memory()
        names = seen.Seen()
        frames = [
            picture(0.0, (-2.0, 0.0)),
            picture(0.2, (-1.7, 0.0), conf=0.16),
            picture(0.4, (-1.7, 0.0)),
            picture(0.6, (-1.7, 0.0)),
        ]
        for i, p in enumerate(frames):
            if i >= 2:
                p["finds"].clear()
            memory.take(m, [p])
            names.step(p["t"], p["xy"], p["yaw"], m.objects(p["t"]))
        rows = names.objects("ball")
        self.assertEqual(len(rows), 1)
        self.assertEqual(rows[0][3:], (0.81, 0.2))
        self.assertGreater(frames[-1]["t"], rows[0][4])

    def test_camera_model(self):
        import camera

        self.assertAlmostEqual(gate.LENS_X, float(camera.LENS[0]))
        self.assertAlmostEqual(gate.HALF_FOV, math.atan(camera.W / (2 * camera.F)))


if __name__ == "__main__":
    unittest.main()
