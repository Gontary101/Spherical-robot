import unittest
from types import SimpleNamespace

import numpy as np
from follow_confirmation import ConfirmedFollow, bodies, confirmed, restarted


class Compact(unittest.TestCase):
    def cloud(self, x, y, h, width):
        # Samples from the visible face of an upright round target.
        a, z = np.meshgrid(np.linspace(-1.25, 1.25, 11), np.linspace(0.1, h, 9))
        r = width * 0.5
        return np.column_stack((x - r * np.cos(a.ravel()), y + r * np.sin(a.ravel()), z.ravel()))

    def centres(self, pts):
        return bodies(pts, np.zeros(3), np.array([3.0, 0.0]))

    def test_compact(self):
        found = self.centres(self.cloud(3.0, 0.0, 1.3, 0.48))
        self.assertEqual(len(found), 1)
        self.assertLess(np.linalg.norm(found[0] - [3.0, 0.0]), 0.05)

    def test_short_and_narrow(self):
        self.assertFalse(self.centres(self.cloud(3.0, 0.0, 0.3, 0.48)))
        self.assertFalse(self.centres(self.cloud(3.0, 0.0, 1.3, 0.10)))
        self.assertFalse(self.centres(self.cloud(3.0, 0.0, 1.3, 1.0)))

    def test_two(self):
        self.assertEqual(
            len(self.centres(np.vstack([self.cloud(3.0, -0.4, 1.3, 0.48), self.cloud(3.0, 0.4, 1.3, 0.48)]))), 2
        )


class Restart(unittest.TestCase):
    def setUp(self):
        self.q = {"x": np.zeros(2), "v": np.array([0.85, 0]), "t": 10.0}
        self.k = SimpleNamespace(z0=np.array([0.4, 0.1]), t0=16.0, hits=6)
        self.row = (7, 1.0, 0.1, 0.8, 0.0, 0.1, 0.1, 0.25, 0.0)
        self.obs = [(10.0 + 0.1 * i, [np.array([0.32, 0.08])], []) for i in range(1, 60)]

        self.departure = [(16.0 + i * 0.1, [np.array([0.4 + 0.085 * i, 0.1])], []) for i in range(8)]

    def check(self, obs=None):
        return restarted(self.q, self.k, self.row, 16.7, (self.obs if obs is None else obs) + self.departure)

    def test_restart(self):
        self.assertTrue(self.check())

    def test_no_evidence(self):
        self.assertFalse(self.check([]))
        self.assertFalse(self.check(self.obs[35:]))
        self.assertFalse(self.check(self.obs[:-6]))
        self.assertFalse(self.check(self.obs[:10] + self.obs[27:]))

    def test_rival(self):
        self.obs[20][2].append(np.array([0.4, 0.45]))
        self.assertFalse(self.check())

    def test_two_bodies(self):
        self.obs[20][1].append(np.array([0.57, 0.21]))
        self.assertFalse(self.check())

    def test_static_still_there(self):
        self.departure[-1][1].append(np.array([0.42, 0.09]))
        self.assertFalse(self.check())

    def test_missed_departure(self):
        self.departure = []
        self.assertFalse(self.check())

    def test_measured(self):
        self.k.hits = 4
        self.assertFalse(self.check())
        self.k.hits = 6
        self.row = (*self.row[:-1], 0.1)
        self.assertFalse(self.check())

    def test_crossing(self):
        self.row = (7, 0.4, 0.7, 0.0, 0.8, 0.1, 0.1, 0.25, 0.0)
        self.assertFalse(self.check())

    def test_side_origin(self):
        self.k.z0 = np.array([0.4, 0.55])
        self.assertFalse(self.check())


class SameIdentifier(unittest.TestCase):
    def setUp(self):
        self.q = {"id": 5, "x": np.zeros(2), "v": np.array([0.85, 0.0]), "t": 10.0, "others": set()}
        self.first = (5, 0.15, 0.0, 0.85, 0.0, 0.04, 0.15, 0.24, 0.0)

    def test_continuous(self):
        self.assertTrue(confirmed(self.q, self.first, 10.1))

    def test_gap(self):
        self.assertFalse(confirmed(self.q, self.first, 10.2))
        self.assertTrue(confirmed(self.q, self.first, 10.3))

    def test_no_skip(self):
        self.assertFalse(confirmed(self.q, self.first, 10.2))
        self.assertFalse(confirmed(self.q, (*self.first[:-1], 0.1), 10.3))
        self.assertFalse(confirmed(self.q, self.first, 10.4))

    def test_discontinuous_motion(self):
        self.assertFalse(confirmed(self.q, self.first, 10.2))
        self.assertFalse(confirmed(self.q, (5, 1.0, *self.first[2:]), 10.3))
        self.assertFalse(confirmed(self.q, self.first, 10.4))
        self.assertTrue(confirmed(self.q, self.first, 10.5))

    def test_does_not_change_track(self):
        m = ConfirmedFollow(SimpleNamespace(tracker=SimpleNamespace(tracks=[]), prior=None))
        m.task = {"observations_only": True, "fixed_map": True}
        m.t = 10.2
        m.nav.people = [self.first]
        self.assertFalse(m._match(self.q, m.nav.people, True))
        self.assertEqual(self.q["t"], 10.0)
        self.assertEqual(m.nav.people, [self.first])
        m.t = 10.3
        self.assertEqual(m._match(self.q, m.nav.people, True), [self.first])

    def test_new_id_cannot_be_confirmed_by_same_id_gate(self):
        m = ConfirmedFollow(SimpleNamespace(tracker=SimpleNamespace(tracks=[]), prior=None))
        m.task = {"observations_only": True, "fixed_map": True}
        m.nav.people = [(6, *self.first[1:])]
        m.t = 15.0
        self.assertFalse(m._match(self.q, m.nav.people, True))

    def test_return_after_search_began(self):
        track = SimpleNamespace(id=5, z0=np.asarray(self.first[1:3]))
        nav = SimpleNamespace(tracker=SimpleNamespace(tracks=[track]), prior=None, people=[self.first])
        m = ConfirmedFollow(nav)
        m.task = {"observations_only": True, "fixed_map": True}
        for velocity in (0., .85):
            self.q["v"][0] = velocity
            for m.t in (11.3, 11.4, 28., 28.1):
                self.assertFalse(m._match(self.q, nav.people, True))
                self.assertEqual(self.q["t"], 10.)
                self.assertEqual(nav.people, [self.first])
        track.id = 7
        nav.people = [(7, *self.first[1:])]
        self.q["v"][:] = 0.
        self.assertFalse(m._match(self.q, nav.people, True))


if __name__ == "__main__":
    unittest.main()
