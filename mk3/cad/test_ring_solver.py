"""Numerical and lifetime checks for rim factorizations."""
import gc
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
from scipy import sparse

import calc_ring as R


class Factorization(unittest.TestCase):
    def setUp(self):
        self.K = sparse.csr_matrix([[4., 1.], [0., 3.]])

    def test_multiple_solutions(self):
        solve = R.solver(self.K)
        for rhs in (np.eye(2), np.array([[9.], [5.]])):
            ans = solve(rhs)
            np.testing.assert_allclose(np.array([[4., 1.], [1., 3.]]) @ ans.reshape(rhs.shape),
                                       rhs, atol=1e-14)

    def test_lifetime(self):
        native = Mock()
        fake = SimpleNamespace(PyPardisoSolver=Mock(return_value=native))
        with patch.dict(sys.modules, pypardiso=fake):
            solve = R.solver(self.K)
            solve(np.eye(2))
            solve(np.eye(2))
            gc.collect()
            native.free_memory.assert_not_called()
            del solve
            gc.collect()
            native.free_memory.assert_called_once_with(everything=True)

    def test_newton_updates(self):
        native = [Mock(), Mock()]
        fake = SimpleNamespace(PyPardisoSolver=Mock(side_effect=native))
        with patch.dict(sys.modules, pypardiso=fake):
            for instance in native:
                R.solver(self.K)(np.eye(2))
                gc.collect()
                instance.free_memory.assert_called_once_with(everything=True)


if __name__ == "__main__":
    unittest.main()
