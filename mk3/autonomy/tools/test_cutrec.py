"""Known-answer cuts of a synthetic full-physics recording."""
import copy
from pathlib import Path
import sys
import unittest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1] / "demo" / "film"))
import cutrec
import filmspec


def recording():
    n = 6
    frame = list(range(n))
    pose = list(range(7*n))
    speed = list(range(5*n))
    peaks = dict.fromkeys(("front15", "rear15", "sideF15", "sideR15", "across15", "alongF100",
                           "alongR100", "side100", "edge100", "hard100", "soft100"), 0.)
    event = dict(kind="wheel", part="wheelL", ratio=1500/1440, recording_s=.00525)
    return dict(hz=60, t=[.002, .018, .034, .05, .068, .084], tau=frame, mast=frame,
                w=frame, v=frame, pitch=frame, people=[[] for _ in frame],
                bodies={"base": pose}, dyn={"ball": pose, "chair": pose[:7]},
                way={"base": speed, "ball": speed}, geoms=frame,
                info=dict(mission="daily_round", candidate_mass_file="diagnostic"),
                say=[[0, "go"], [1, "wait"], [4, "turn"], [5, "stop"]],
                grid=[[0, {}]], points=[[0, []]], goal=[], path=[[4, []]],
                press={"wheelL": [.00525, 1500., 1600.], "wheelR": [.08125, 130., 200.]},
                forces=dict(samples=42, peaks=peaks, over=dict(tip=0, edge=0, wheel=1, blow=0),
                            events=[event]),
                touch={"at_start": [.05, .05, .001], "before": [.01, .04975, .005],
                       "inside": [.05025, .085, .002]},
                scrapes={"at_end": [.1, .1, .001]},
                fine={"ball": [[t]+[0]*12 for t in (0., .0495, .05025, .08, .099, .10, .12)]},
                dents={"ball": [[t]+[0]*7 for t in (.04, .049, .05025, .08, .105)]})


def cut(d, a=.05, b=.1, slim=False):
    return cutrec.cut(d, a, b, 100., "v1", "dir/run.json", slim)


class CutRecording(unittest.TestCase):
    def test_onsets_do_not_retrigger_or_inherit_an_earlier_crossing(self):
        d = recording()
        d["onsets"] = {"wheelL / street": [[.001, .052, 90., 2.], [.060, .09, 80., 1.]],
                       "tipR / kerb": [[.05, .06, 40., .4]]}
        c = cutrec.cut(d, .05, 5/60, 100., "v1", "run.json")
        self.assertEqual(c["onsets"], {"wheelL / street": [[.01, .033333, 80., 1.]],
                                       "tipR / kerb": [[0., .01, 40., .4]]})
        self.assertEqual(d["onsets"]["wheelL / street"][1][1], .09)
        d["onsets"]["wheelL / street"][1][0] = .045
        with self.assertRaisesRegex(ValueError, "contact onset"):
            cutrec.cut(d, .05, 5/60, 100., "v1", "run.json")

    def test_dynamic_and_static_poses(self):
        d = recording()
        original = copy.deepcopy(d)
        c = cut(d)
        self.assertEqual(d, original)
        self.assertEqual(c["t"], [0., .018, .034])
        self.assertEqual(c["dyn"]["ball"], d["dyn"]["ball"][21:])
        self.assertEqual(c["dyn"]["chair"], d["dyn"]["chair"])
        self.assertEqual(c["bodies"]["base"], d["bodies"]["base"][21:])
        self.assertEqual(c["way"]["ball"], d["way"]["ball"][15:])
        self.assertEqual(c["geoms"], d["geoms"])
        self.assertEqual(c["info"]["candidate_mass_file"], "diagnostic")

    def test_bad_rows_do_not_become_a_shorter_take(self):
        for key, name, size in (("dyn", "door_leaf", 7*8), ("way", "base", 4*6),
                                ("bodies", "base", 6*6)):
            with self.subTest(key=key):
                d = recording()
                d[key][name] = [0]*size
                with self.assertRaisesRegex(ValueError, name):
                    cut(d)
        d = recording()
        d["people"].pop()
        with self.assertRaisesRegex(ValueError, "people"):
            cut(d)

    def test_parent_coverage_and_event_clock(self):
        d = recording()
        c = cut(d)
        self.assertIsNone(filmspec.load_limits(c))
        self.assertEqual(c["forces"], d["forces"])
        self.assertEqual(c["info"]["cut"], dict(of="run.json", mission_s=[100.05, 100.1],
                                                recording_s=[.05, .1]))
        self.assertEqual(c["press"]["wheelL"], [-.04475, 1500., 1600.])
        self.assertEqual(c["press"]["wheelR"][0], .03125)
        c2 = cutrec.cut(c, 1/60, .05, 100.05, "v1", "second.json")
        self.assertEqual(c2["info"]["cut"]["recording_s"], [.066667, .1])
        self.assertEqual(c2["forces"]["events"][0]["recording_s"], .00525)
        self.assertIsNone(filmspec.load_limits(c2))
        d["forces"]["samples"] -= 1
        with self.assertRaisesRegex(ValueError, "parent"):
            cut(d)
        del d["forces"]
        self.assertIn("100 Hz", filmspec.load_limits(cut(d)))

    def test_parent_overload_is_never_hidden(self):
        d = recording()
        d["forces"]["peaks"]["alongF100"] = 601.
        self.assertIn("alongF100", filmspec.load_limits(cut(d)))

    def test_submillisecond_contacts_and_motion(self):
        c = cut(recording())
        self.assertEqual(c["touch"], dict(at_start=[0., 0., .001], inside=[.00025, .035, .002]))
        self.assertFalse(c["scrapes"])
        self.assertEqual([x[0] for x in c["fine"]["ball"]], [-.0005, .00025, .03, .049, .05, .07])
        self.assertEqual([x[0] for x in c["dents"]["ball"]], [-.001, .00025, .03])

    def test_sparse_state_and_slim(self):
        d = recording()
        c = cut(d, .05, 5/60)
        self.assertEqual(c["say"], [[0, "wait"], [1, "turn"]])
        self.assertEqual(c["path"], [[1, []]])
        self.assertEqual(c["grid"], [[0, {}]])
        self.assertEqual(c["points"], [[0, []]])
        self.assertEqual(cut(d, slim=True)["grid"], [])
        self.assertEqual(cut(d, slim=True)["points"], [])

    def test_motion_outside_the_clip_does_not_replace_the_rest_pose(self):
        d = recording()
        d["fine"]["ball"] = [[.01]+[0]*12, [.03]+[0]*12]
        self.assertEqual(cut(d)["fine"], {})
        d["fine"]["ball"].reverse()
        with self.assertRaisesRegex(ValueError, "unordered"):
            cut(d)

    def test_empty_or_invalid_interval(self):
        for a, b in ((.05, .05), (-1., .05), (.1, .05), (0., .2), (float("nan"), .1)):
            with self.assertRaises(ValueError):
                cut(recording(), a, b)


if __name__ == "__main__":
    unittest.main()
