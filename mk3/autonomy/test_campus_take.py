"""Small deterministic tests without running any reserved mission."""
import hashlib
import json
import math
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
from campus_take import actor_types, checked_table, concerns, guide_scan, observe
from follow_air import KinematicAir
import model
from play import Stage


class Audit(unittest.TestCase):
    def test_independent_depth_draw(self):
        from campus_take import diagnostic_depth
        with self.assertRaises(ValueError):
            diagnostic_depth(-1)
        camera, event = diagnostic_depth(2)
        self.assertAlmostEqual(camera.gone, .14271313453136988)
        self.assertEqual(event["scale"], [1.0132817779250538, 1.0049426543179285])
        self.assertIsNone(camera.sun)
        self.assertEqual(event["glass_seed"], 2)

    def test_exact_cad_table(self):
        data = model.load_masses()
        kg = sum(row["mass"] for row in data.values())
        path = Mock()
        path.read_bytes.return_value = raw = json.dumps(dict(data, robot=dict(mass=kg))).encode()
        digest = hashlib.sha256(raw).hexdigest()
        self.assertEqual(checked_table(path, digest)["cad_kg"], kg)
        with self.assertRaisesRegex(ValueError, "SHA-256"):
            checked_table(path, "0" * 64)
        with patch.object(model, "load_masses", return_value=dict(data, tip=data["armF"])):
            with self.assertRaisesRegex(ValueError, "simulator"):
                checked_table(path, digest)

    def test_types_and_traffic(self):
        stage = Stage({}, [], True)
        stage.enable_actor_clearance()
        types = ["person"] * 8 + ["car", "barrier", "ball"]
        self.assertEqual(actor_types(stage.actors.specs), types)
        extra = [dict(kind="person", name="guide")]
        self.assertEqual(actor_types(stage.actors.specs + extra), types + ["person"])

    def test_recorded_overlays(self):
        sim = SimpleNamespace(r=SimpleNamespace(d=SimpleNamespace(time=.002)), s={}, k=1, t=.002, mast=0.)
        points = dict(points=[[1., 2., 3.]], grid=[0.], path=[1.])
        trial = SimpleNamespace(sim=sim, stage=SimpleNamespace(actors=SimpleNamespace(dyn=[])),
                                i=1, text="driving", _seen=lambda: points.copy())
        meter = SimpleNamespace(next=0., hz=60, tick=Mock(), out={"forces": {}},
                                _forces=SimpleNamespace(elapsed=.002))
        air = Mock()
        tick = observe(trial, meter, air, False, [2])
        tick()
        self.assertEqual(meter.tick.call_args.kwargs["points"], points["points"])
        trial.i = 2
        tick()
        self.assertNotIn("points", meter.tick.call_args.kwargs)
        self.assertIn("path", meter.tick.call_args.kwargs)
        meter.out.clear()
        with self.assertRaisesRegex(RuntimeError, "integration"):
            tick()

    def test_identity_isolation(self):
        report = dict(scans=0, fresh=0, stale=0, ambiguous=0, wrong=0, last_s=0.,
                      max_gap_s=0., smooth_scans=0, exceptions=[], arrival_age_s=[])
        specs = [dict(name=name, kind="person") for name in ("guide", "other")]
        actors = SimpleNamespace(specs=specs, dyn=[dict(here=True, p=[0., 1.]), dict(here=True, p=[0., 2.])])
        sim = SimpleNamespace(t=.1, s={"yaw": math.pi/2}, plane_xy=lambda: np.zeros(2),
                              ll=SimpleNamespace(smooth=False))
        nav = SimpleNamespace(people=[[9] + [0]*8], pos=np.zeros(3), yaw=0.)
        q = dict(id=9, t=.1, x=np.array([1., 0.]))
        trial = SimpleNamespace(sim=sim, nav=nav, stage=SimpleNamespace(actors=actors), mis=SimpleNamespace(person=q))
        guide_scan(trial, report)
        q["t"] = sim.t = .2
        q["x"][0] = 2.
        guide_scan(trial, report)
        actors.dyn[0]["p"][1] = 2.
        q["t"] = sim.t = .3
        guide_scan(trial, report)
        nav.people[0][8] = .1
        q["t"] = sim.t = .4
        guide_scan(trial, report)
        self.assertEqual([report[k] for k in ("scans", "fresh", "wrong", "ambiguous", "stale")], [4,3,1,1,1])
        self.assertEqual(report["last_s"], .3)
        score = dict(passed=True, touches=[], ways_mm={}, recorded_load_error=None)
        air = dict(chord_bound_m=.5, per_person={"guide": .5})
        self.assertIn("identity", concerns(score, air, report))
        self.assertEqual(concerns(score, air, None), [])
        self.assertIn("pedestrian separation", concerns(score, dict(air, chord_bound_m=math.nan), None))

    def test_crossed_chord(self):
        sim = SimpleNamespace(t=0., s={"yaw": 0.}, plane_xy=lambda: [0., 0.])
        actors = SimpleNamespace(specs=[dict(name="passer", kind="person", size=[.24])],
                                 dyn=[dict(here=True, p=[0., -1.])])
        air = KinematicAir(SimpleNamespace(sim=sim, stage=SimpleNamespace(actors=actors)))
        air()
        actors.dyn[0]["p"][1], sim.t = 1., .002
        air()
        self.assertGreater(air.summary["endpoint_m"], 0.)
        self.assertLess(air.summary["chord_bound_m"], 0.)
        sim.t = .1
        with self.assertRaises(ValueError):
            air()
