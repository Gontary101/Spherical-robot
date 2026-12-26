"""The arm may move only after the trunnion and retaining screw have been fitted."""
import json
from pathlib import Path
import unittest

from tools.robot_cut import check_stages


class CutTests(unittest.TestCase):
    def setUp(self):
        plan = json.loads(Path(__file__).with_name("film_robot.json").read_bytes())
        self.shots = plan["shots"]
        self.arm = next(s["show"] for s in self.shots if s["id"] == "r_arm")
        self.sequence = {"units": {"robot": [
            {"what": "front arm", "parts": ["arm_act_F", "arm_hub_F", "arm_tube_F", "arm_tip_F",
                                           "arm_trunnion_F", "arm_detent_plunger_F0", "arm_detent_plunger_F1"]},
            {"what": "plate_R"},
            {"what": "left half with glued parts", "parts": ["plate_L"]},
            {"what": "arm_journal_F"},
            {"what": "arm_journal_screw_F"},
            {"what": "battery pack L"}]}}

    def test_complete(self):
        check_stages(self.shots, self.sequence)

    def test_missing_step(self):
        self.arm["until"] = "left half"
        with self.assertRaisesRegex(ValueError, "found 0"):
            check_stages(self.shots, self.sequence)

    def test_ambiguous_step(self):
        self.sequence["units"]["robot"].append({"what": "arm_journal_screw_F"})
        with self.assertRaisesRegex(ValueError, "found 2"):
            check_stages(self.shots, self.sequence)

    def test_plate_alone(self):
        self.arm["until"] = "left half with glued parts"
        with self.assertRaisesRegex(ValueError, "arm_journal_F"):
            check_stages(self.shots, self.sequence)

    def test_bare_step(self):
        self.arm["bare"] = True
        with self.assertRaisesRegex(ValueError, "arm_journal_screw_F"):
            check_stages(self.shots, self.sequence)

    def test_hidden_trunnion(self):
        self.arm["hide"].append("arm_trunnion_.*")
        with self.assertRaisesRegex(ValueError, "arm_trunnion_F"):
            check_stages(self.shots, self.sequence)
