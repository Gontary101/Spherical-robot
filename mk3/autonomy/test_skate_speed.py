"""Experimental rolling constraint. The controller has no default speed cap."""
import unittest
import numpy as np
from local_planner import LocalPlanner, bound_skate_speed, spec, T


class RollerVelocity(unittest.TestCase):
    def test_instantaneous_roller_speeds(self):
        rng = np.random.default_rng(42)
        inp = rng.normal(size=(500, T, 2))
        u = inp.copy()
        bound_skate_speed(u, .35)
        # Direct evaluation of contact velocities for both rollers as
        # the arm swings. Positive longitudinal speed rolls freely.
        for theta in np.linspace(-np.pi, np.pi, 17):
            x = .001 * (spec.PIVOT_X + spec.ARM_L*np.cos(theta))
            for y in spec.TIP_Y:
                back = np.minimum(u[..., 0] - .001*y*u[..., 1], 0.)
                self.assertLessEqual(np.max(np.hypot(back, x*u[..., 1])), .35+1e-14)
        np.testing.assert_allclose(inp[...,0]*u[...,1], inp[...,1]*u[...,0], atol=1e-14)
        self.assertTrue(np.all(np.abs(u) <= np.abs(inp)))

    def test_stop_forward_and_mixing(self):
        u = np.array([[0.,0.], [1.7,0.], [-.5,1.3], [0.,-1.6]])
        bound_skate_speed(u, .35)
        np.testing.assert_array_equal(u[:2], [[0.,0.], [1.7,0.]])
        v = np.linspace(0,1,11)[:,None]*u[2] + np.linspace(1,0,11)[:,None]*u[3]
        old = v.copy()
        bound_skate_speed(v, .35)
        np.testing.assert_allclose(v,old,rtol=1e-13,atol=1e-14)

    def test_opt_in_and_tighter_limits(self):
        a,b = LocalPlanner(0), LocalPlanner(0)
        self.assertIsNone(a.skate_speed)
        b.skate_speed = .35
        args = np.zeros(5), [], (-.5,2.,1.5), (-.12,.1,.2)
        U,V = a._candidates(*args), b._candidates(*args)
        np.testing.assert_array_equal(U[:,:5],V[:,:5])
        self.assertTrue(np.any(U!=V))
        bound_skate_speed(U, .35)
        np.testing.assert_array_equal(U,V)

    def test_invalid_budget(self):
        for v in (0.,-1.,np.inf,np.nan):
            with self.assertRaises(ValueError):
                bound_skate_speed(np.zeros((1,2)),v)
