"""Contract checks for the study harness, independent of the simulator's success."""

import unittest
from types import SimpleNamespace

import ball_report
import capture
import evaluate
import scenarios


def log(w):
    return {
        "seed": 0,
        "windows": [w],
        "evaluation_only": {
            "at": (0.0, 0.0),
            "baseline": {
                "steps": [("_ball", w["done"], 3.0, "")],
                "looked_at": 1,
                "seconds": 3.0,
                "finished": False,
                "nearest": 1.1,
                "less": 0,
                "touches": [],
                "false": [],
                "found": None,
            },
        },
    }


def recording():
    nav = SimpleNamespace(
        p2m=(1.0, 0.0, 0.0, 0.0),
        sure=True,
        map=object(),
        seen=SimpleNamespace(objects=lambda cls: [(0.0, 0.0, None, 0.87, 0.0)]),
    )
    game = SimpleNamespace(
        nav=nav,
        sim=SimpleNamespace(t=0.0),
        _begin=lambda: None,
        _end=lambda ok, reason: None,
        phase="going",
        steps=[{"place": "_ball"}],
        i=0,
        mis=SimpleNamespace(step=lambda p: "unchanged"),
    )
    rows = []
    capture.instrument(game, rows)
    game._begin()
    return game, rows


class Study(unittest.TestCase):
    def test_map_between_start_and_end(self):
        for changed in (False, True):
            game, data = recording()
            for p in scenarios.inspection()["pictures"]:
                game.sim.t = p["t"]
                if changed:
                    game.nav.map = object()
                self.assertEqual(game.mis.step({"pictures": [p], "t": p["t"]}), "unchanged")
            game.phase = "there"
            game.t1 = 2.0
            game.sim.t = 3.0
            game._end(True)
            self.assertEqual(len(data), 1)
            self.assertEqual(ball_report.decide(data[0]).report, not changed)

    def test_failed_end(self):
        game, data = recording()
        game._end(False, "unreachable")
        self.assertIsNone(data[0]["arrival"])
        self.assertFalse(ball_report.decide(data[0]).report)

    def test_separate_ground_truth(self):
        data = log(scenarios.inspection())
        a = evaluate.row(data)
        data["evaluation_only"]["at"] = (30.0, 30.0)
        b = evaluate.row(data)
        self.assertEqual(a["shadow"], "matched")
        self.assertEqual(b["shadow"], "wrong")
        self.assertEqual(a["completed_attempts"][0]["xy"], b["completed_attempts"][0]["xy"])

    def test_full_attempt_count(self):
        data = log(scenarios.inspection())
        data["evaluation_only"]["baseline"]["steps"] = []
        with self.assertRaises(ValueError):
            evaluate.row(data)

    def test_partial(self):
        data = log(scenarios.inspection())
        data["evaluation_only"]["baseline"]["steps"] = []
        data["windows"] = []
        report = evaluate.row(data)
        self.assertEqual(report["incomplete"], 1)
        self.assertEqual(report["shadow"], "silent")


if __name__ == "__main__":
    unittest.main()
