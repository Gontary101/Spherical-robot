"""One-piece side plate sensitivity study, geometric invariants."""
import unittest
import body as B
import probe_monoblock as M


class Monoblock(unittest.TestCase):
    def test_bad_model(self):
        with self.assertRaisesRegex(ValueError, "runout"):
            M._arch(0, 242.5)
        with self.assertRaisesRegex(ValueError, "plate alone"):
            M.integrated(B.box(0.,2.,58.,66.,0.,1.))

    def test_runouts(self):
        taps = [B.cyl(1.25, (x, 59., z), (x, 66., z)) for x, z in M.historical_taps()]
        # Retain both historical regressions on their original blank.
        # The 244.5 mm plate uses a narrower channel and larger spoke roots.
        for radius, volumes in ((246., (33040.04,32983.08)), (244.5, (31449.94,31413.52))):
            plate = B.solid(B.side_plate(blank_radius=radius, crown=(9.,8.)).cut(
                *taps, B.at_polar(165, 235., 2.25, 59., 81.)).clean())
            for size, volume in zip((12,14), volumes):
                with self.subTest(runout=size, radius=radius):
                    piece = M.integrated(plate, size, blank_radius=radius)
                    self.assertTrue(piece.isValid())
                    self.assertEqual(len(piece.Solids()), 1)
                    if radius == 246.:
                        self.assertAlmostEqual(piece.Volume()-plate.Volume(), volume, delta=.05)
                    else:
                        from clearance_copy import volume as exact
                        self.assertAlmostEqual(exact(piece)-exact(plate), volume, delta=.05)
                    self.assertAlmostEqual(piece.BoundingBox().ymax, 80., places=4)
                    for angle in B.RIM_AT_ARCH:
                        head_path = B.at_polar(angle, 233.5, 3., 66., 130.)
                        self.assertLess(piece.intersect(head_path).Volume(), 1.e-5)


if __name__ == "__main__":
    unittest.main()
