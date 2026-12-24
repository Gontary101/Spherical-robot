import math
from dataclasses import replace
from unittest import TestCase
from unittest.mock import Mock

from stair_survey import Edge, screen, surveyed_ascent


def flight(h=.1286, d=.320):
    return [Edge(.9+i*d, (i+1)*h, .001, .001) for i in range(7)]


class SurveyTests(TestCase):
    def setUp(self):
        self.factory = Mock()
        self.start = dict(axle_x=0., axle_error=.01, frame=(0., 0., 0., 0.), floor=0.)

    def test_passes_arguments_and_keeps_friction_test(self):
        data = flight()
        surveyed_ascent(self.factory, data, **self.start)
        self.factory.assert_called_once_with(.9, 1.22, .1286, .2572, 7,
                                             frame=self.start["frame"], test=True, floor=0.)

    def test_no_command_on_unseen_or_incompatible_sizes(self):
        for data in (flight()[:2], flight(.150, .300), flight(.170, .290), flight(.1286, .340)):
            with self.assertRaises(ValueError):
                surveyed_ascent(self.factory, data, **self.start)
        self.factory.assert_not_called()

    def test_late_step_and_cumulative_error(self):
        e = flight()
        e[5] = replace(e[5], z=e[5].z+.0041)
        self.assertEqual(screen(e, 0, 0).worst_z, 6)
        self.assertFalse(screen(e, 0, 0).in_family)
        self.assertFalse(screen(flight(.1296), 0, 0).in_family)

    def test_shared_x_origin_and_individual_uncertainty(self):
        data = flight()
        self.assertAlmostEqual(screen(data, 0, 0).horizontal_reserve, .003)
        data[0] = replace(data[0], dx=.0041)
        self.assertFalse(screen(data, 0, 0).in_family)
        shifted = [replace(e, x=e.x+5) for e in flight()]
        self.assertTrue(screen(shifted, 5, 0).in_family)

    def test_approach_and_floor(self):
        self.assertFalse(screen(flight(), .098, .002).in_family)
        with self.assertRaises(ValueError):
            surveyed_ascent(self.factory, flight(), **dict(self.start, floor=math.radians(1.1)))
        self.factory.assert_not_called()

    def test_invalid_or_unbounded(self):
        for e in (-.001, math.inf, math.nan):
            with self.assertRaises(ValueError):
                Edge(0., 0., e, 0.)
            with self.assertRaises(ValueError):
                screen(flight(), 0., e)
