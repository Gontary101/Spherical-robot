"""Small geometric counterexamples for the face veto. No simulator or survey data."""
import unittest
import numpy as np
import loops as L
import slam


def sheet(y, angle=0., z=.0, dx=.0):
    """Scan an ideal vertical plane in its own local frame."""
    xyz = np.mgrid[-4.:4.:.08, .2:2.4:.08].reshape(2, -1).T
    P = np.column_stack((xyz[:,0], np.zeros(len(xyz)), xyz[:,1]))
    T = slam.turn(angle)
    T[:3, 3] = (dx, y, z)
    return T, (P - T[:3, 3]) @ T[:3, :3]


def piece(*scans):
    T, X = zip(*scans)
    p = L.Piece(T, X, 0, 0.)
    p.key = 0
    return p, L.flat(T[0])


def candidate(q, t):
    # Both planes aligned by construction, even when crossing the plane.
    a, Tq = q
    b, Tt = t
    M = L.inv(Tt) @ Tq
    _, _, close, opposed = L.checked_hits(a, b, M)
    lp = slam.loop(a, b, (M, None, .90, float(close.mean()), 170, 0), .20)
    return lp, int(opposed.sum())


class Geometry(unittest.TestCase):
    def test_reverse_traversal_is_not_the_reverse_face(self):
        same = piece(sheet(-2., np.pi, dx=1.))
        lp, n = candidate(same, piece(sheet(-3.)))
        self.assertTrue(lp["ok"])
        self.assertEqual(n, 0)

    def test_veto_when_surface_coincides_but_sides_are_opposite(self):
        for a in (0., .83, np.pi):
            with self.subTest(angle=a):
                t = piece(sheet(-2.2, -.22))
                q = piece(sheet(3., a, .12, dx=1.))
                lp, n = candidate(q, t)
                self.assertGreater(lp["share"], .9)
                self.assertGreater(n, 100)
                self.assertFalse(lp["ok"])
                self.assertLess(lp["face_share"], .1)

    def test_ambiguous_or_grazing_view_has_no_vote(self):
        for p, _ in (piece(sheet(.1)), piece(sheet(-3.),sheet(3.))):
            self.assertTrue(np.all(p.side == 0))

    def test_sign_flip_of_pca_does_not_change_physical_normal(self):
        T, P = sheet(-3.)
        p, _ = piece((T, P))
        class Reverse:
            points = p.cloud.points
            normals = lambda _: -p.cloud.normals()
        flip = L.observed_side(Reverse(), p.tree, [P], [np.array([0., 0., L.EYE_Z])])
        self.assertGreater(np.count_nonzero(flip), 100)
        np.testing.assert_array_equal(flip, -p.side)

    def test_low_lead_cannot_be_rescued_by_the_veto(self):
        q, _ = piece(sheet(2.))
        t, _ = piece(sheet(-2.))
        # A graph rival's original score must still disprove uniqueness even
        # when this candidate would have identical or opposite normals.
        from unittest.mock import patch
        with patch.object(L, "checked_hits", side_effect=AssertionError):
            self.assertFalse(slam.loop(q, t, (np.eye(4), None, .9, .9, 170, 0), .01)["ok"])


if __name__ == "__main__":
    unittest.main()
