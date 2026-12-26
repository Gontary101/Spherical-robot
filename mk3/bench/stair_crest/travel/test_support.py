"""Known reaction impulses, phase transitions and a pinned replay program."""

import hashlib
import runpy
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import build_scan
import trace_force


class SupportCheck(unittest.TestCase):
    def test_build(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = build_scan.build(Path(tmp) / "control")
            build_scan.build_travel.verify(d)
            worker = (d / "support_worker.py").read_bytes()
            self.assertEqual(hashlib.sha256(worker).hexdigest(), build_scan.WORKER_SHA)
            with self.assertRaises(ValueError):
                build_scan.instrument(worker.decode())
            for revision in build_scan.build_travel.STAGES:
                with self.subTest(revision=revision):
                    other = build_scan.build(Path(tmp) / str(revision), revision)
                    build_scan.build_travel.verify(other, revision)
                    for name in ("support_worker.py", "support_scan.py"):
                        self.assertEqual(
                            (other / name).read_bytes(), (d / name).read_bytes()
                        )

    def test_support(self):
        n = 48
        r = np.zeros((n, 78))
        r[:, 18] = np.arange(n) * 0.002
        r[:, 23:27] = [1, 7, 2, 2]
        r[:, 49] = np.linspace(0, 0.06, n)
        r[:, 12] = np.linspace(3.5, 3.8, n)
        flight = SimpleNamespace(
            m=SimpleNamespace(body_mass=np.array([35.5])),
            nb=np.array([0.0, 0.01, 0.0, 0.0, 3.0]),
            Hr=np.zeros(8),
            Xr=np.zeros(8),
        )
        r[:, 62] = -100
        r[:, 65] = -100
        r[:, 68] = -25
        r[:, 71] = -25
        r[:, 74] = -50
        r[:, 77] = -50
        r[6:24, [68, 71]] = 0
        r[22:24, 26] = 0
        r[8:11, [62, 65]] = 0
        r[10, [74, 77]] = 0
        r[33, 35] = 1
        r[33, 60:78] = 0
        r[44:48, 26] = 0
        r[44:48, [68, 71]] = 0
        result = runpy.run_path(str(HERE / "support_scan.py.in"))["scan"](r, flight)
        self.assertEqual((result["ticks"], result["delay_ms"]), (n, 6))
        (step,) = result["steps"]
        self.assertEqual(
            (step["front_ms"], step["front_wheels_ms"], step["off_ms"], step["cross"]),
            (32, 6, 2, 47),
        )
        self.assertEqual(len(result["off"]), 2)
        self.assertEqual(result["off"][1][6], 0)
        (span,) = step["unloads"]
        self.assertEqual((span[:2], span[-3:]), ([6, 22], [3, 1, 1]))
        (trace,) = result["traces"]
        self.assertEqual(
            (trace["start"], trace["stop"], len(trace["samples"])), (6, 22, 24)
        )
        audit = {"dual_no_front_ms": 32, "transfers": [{"command_s": 0.044}]}
        result.update(label="example", seed=0)
        ex = trace_force.example(result, {"audit": audit})
        self.assertEqual(ex["observed_front_absence_ms"], 36)
        self.assertFalse(ex["left_censored"] or ex["right_censored"])
        self.assertEqual(ex["next_front_N"], 50)
        self.assertAlmostEqual(ex["impulse_Ns"]["wheels"], 13 * 0.002 * 200)
        self.assertAlmostEqual(ex["impulse_Ns"]["rear"], 15 * 0.002 * 100)
        self.assertAlmostEqual(ex["net_vertical_impulse_Ns"], 8.2 - 35.5 * 9.81 * 0.032)


if __name__ == "__main__":
    unittest.main()
