"""Small cross-run substitutions must invalidate the film inventory."""
import copy
import unittest

import robot_frozen as rf


class Inventory(unittest.TestCase):
    def setUp(self):
        self.p = {n: str(i) * 64 for i, n in enumerate(rf.NAMES)}
        self.state = dict(commit="de12345", inputs={"mk3/spec.py": "s"},
                          steps={"build": dict(result="passed", evidence={"build.pkl": "b"})},
                          results={"mk3/out/" + n: sha[:16] for n, sha in self.p.items()})
        self.report = copy.deepcopy(self.state)
        self.report.update(verdict="FROZEN: commit de12345", files=self.report.pop("results"))
        self.seq = dict(commit="de12345", stuck=0, units={"robot": [{"what": "wheel"}]})

    def match(self, assembly="b"):
        rf.match(self.state, self.report, self.seq, {"mk3/spec.py": "s"}, assembly, self.p)

    def test_consistent(self):
        self.match()

    def test_other_mesh_or_list(self):
        for name in rf.NAMES:
            with self.subTest(name=name), self.assertRaises(ValueError):
                self.p[name] = "different"
                self.match()
            self.p[name] = str(rf.NAMES.index(name)) * 64

    def test_stale_order(self):
        self.seq["commit"] = "ee23456"
        with self.assertRaises(ValueError):
            self.match()

    def test_stuck_piece(self):
        self.seq["stuck"] = 1
        with self.assertRaises(ValueError):
            self.match()

    def test_other_build(self):
        with self.assertRaises(ValueError):
            self.match("other")

    def test_changed_sources(self):
        self.state["inputs"]["mk3/spec.py"] = self.report["inputs"]["mk3/spec.py"] = "new"
        with self.assertRaises(ValueError):
            self.match()

    def test_stale_receipt(self):
        self.state["steps"]["build"]["result"] = "failed"
        with self.assertRaises(ValueError):
            self.match()

    def test_prototype_is_not_a_freeze(self):
        self.report["verdict"] = "NOT FROZEN: assembly"
        with self.assertRaises(ValueError):
            self.match()


if __name__ == "__main__":
    unittest.main()
