"""Film observers are local to a take. Checkpointing must leave physics live."""
from pathlib import Path
import sys
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import play

play.sys_path_record()
import campus
from record import Recorder


class Checkpoint(unittest.TestCase):
    def test_alternate_traffic_in_a_fresh_interpreter(self):
        p = play.Play.__new__(play.Play)
        p.sim = SimpleNamespace(r=SimpleNamespace(m=None, d=None), tick=None)
        p.stage = play.Stage({}, [], True)
        p.stage.enable_actor_clearance()
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder, "take.state")
            p.keep(path)
            old = [p for p in sys.path if not p.startswith(play.Q.DEMO)]
            with patch.object(sys, "path", old.copy()), patch.dict(sys.modules):
                for name in ("world.actor_clearance", "world", "actor_clearance"):
                    sys.modules.pop(name, None)
                resumed = play.Play.load(path)
                self.assertEqual(sys.path, old)
                self.assertEqual(set(resumed.stage.actors.aisle_routes), {"person2", "person3"})

    def test_refined_contacts_after_resume(self):
        ball = dict(name="testball", solid=True, kind="ball", type="sphere", size=[.1],
                    pos=[.5, 0., .5], mass=.5, dyn=True, body="ball0",
                    body_pos=[.5, 0., .5], body_quat=[1., 0., 0., 0.])
        p = play.Play.__new__(play.Play)
        r = campus.robot([ball])
        live = Recorder(r, [ball])
        live.unpicklable = threading.Lock()  # keeping either bound method would fail the save
        p.sim = SimpleNamespace(r=r, tick=live.tick)
        r.step()
        p.sim.tick()
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder, "take.state")
            p.keep(path)
            resumed = play.Play.load(path)
        self.assertIs(p.sim.tick.__self__, live)
        self.assertIs(r.sample_contacts.__self__, live)
        self.assertIsNone(resumed.sim.tick)
        self.assertIsNone(resumed.sim.r.sample_contacts)
        # Both robots retry the next 2 ms as three substeps. Only accepted
        # samples count, and the resumed film starts its own clock.
        fresh = Recorder(resumed.sim.r, [ball])
        for recorder in (live, fresh):
            robot = recorder.r
            depth = iter([1.5 * campus.SINK, 0.])
            robot._depth = lambda: next(depth)
            robot.step()
            recorder.tick()
        self.assertEqual(live.out["forces"]["samples"], 4)
        self.assertEqual(fresh.out["forces"]["samples"], 3)
        self.assertAlmostEqual(fresh._forces.elapsed, .002)
        self.assertEqual(fresh.out["t"], [.002])

    def test_failed_save_restores_observers_and_take_ends_cleanly(self):
        p = play.Play.__new__(play.Play)
        p.full = True
        p.sim = SimpleNamespace(r=SimpleNamespace(sample_contacts=None, refined_samples=[]), tick=None)

        def record(*args):
            p.sim.tick = p.sim.r.sample_contacts = callback = object()
            with tempfile.TemporaryDirectory() as folder, patch("cloudpickle.dump", side_effect=OSError):
                with self.assertRaises(OSError):
                    p.keep(Path(folder, "failed.state"))
            self.assertIs(p.sim.tick, callback)
            self.assertIs(p.sim.r.sample_contacts, callback)

        p._run = record
        p.run(rec="unused")
        self.assertIsNone(p.sim.tick)
        self.assertIsNone(p.sim.r.sample_contacts)

    def test_old_robot_without_substeps_cannot_issue_film_loads(self):
        p = play.Play.__new__(play.Play)
        p.full = True
        p.sim = SimpleNamespace(r=SimpleNamespace(), tick=None)
        with self.assertRaisesRegex(ValueError, "refined contacts"):
            p.run(rec="unused")


if __name__ == "__main__":
    unittest.main()
