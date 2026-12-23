"""One-piece side plate sensitivity study, geometric invariants."""
import unittest
import body as B
import calc_drop as D
import probe_monoblock as M


class Monoblock(unittest.TestCase):
    def test_bad_model(self):
        with self.assertRaises(ValueError):
            D.Frame(split_arch=True, monolithic=M.integrated)
        with self.assertRaises(ValueError):
            M.screen(0., 12, False)

    def test_runouts(self):
        taps = [B.cyl(1.25, (x, 59., z), (x, 66., z)) for x, z in B.arch_points()]
        plate = B.solid(B.side_plate().cut(*taps, B.at_polar(165, 235., 2.25, 59., 81.)).clean())
        for size, volume in [(12, 33040.04), (14, 32983.08)]:
            with self.subTest(runout=size):
                piece = M.integrated(plate, size)
                self.assertTrue(piece.isValid())
                self.assertEqual(len(piece.Solids()), 1)
                self.assertAlmostEqual(piece.Volume()-plate.Volume(), volume, delta=.05)
                self.assertAlmostEqual(piece.BoundingBox().ymax, 80., places=4)
                for angle in B.RIM_AT_ARCH:
                    head_path = B.at_polar(angle, 233.5, 3., 66., 130.)
                    self.assertLess(piece.intersect(head_path).Volume(), 1.e-5)


if __name__ == "__main__":
    unittest.main()
