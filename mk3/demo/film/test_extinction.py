"""Numerical transmission on measured distances, including views entering the square. No renders."""
import importlib.util
import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

GRADE = all(importlib.util.find_spec(m) for m in ("OpenEXR", "cv2", "PIL"))
if GRADE:
    import finish
    import air


@unittest.skipUnless(GRADE, "grading environment required")
class ExtinctionTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.enterContext(patch.object(finish.FS, "OUT", tmp.name))
        self.base = Path(tmp.name) / "raw/final/square_probe"
        self.base.mkdir(parents=True)
        self.shot = dict(scene="campus", id="square_probe")
        self.z = np.array([[0., .35, 1., 5., 30., 60., 100.]], np.float32)
        self.rgb = np.ones((*self.z.shape, 3), np.float32)
        self.light = self.rgb * np.float32(.012)
        self.enterContext(patch.object(finish, "exr", return_value=self.rgb))
        self.read = self.enterContext(patch.object(air, "read", return_value=(self.light, self.z)))
        self.between = self.enterContext(patch.object(air, "between", return_value=np.dstack((self.light, self.z))))
        self.enterContext(patch.object(air, "smooth", side_effect=lambda values, _: values))
        self.cam = self.enterContext(patch.object(finish.FS, "camera"))

    def save(self, k, rooms, direct):
        prefix = self.base / f"f{k:04d}"
        prefix.with_suffix(".json").write_text(json.dumps({"rooms": rooms}))
        prefix.with_suffix(".exr").touch()
        if direct:
            self.base.joinpath(f"f{k:04d}_mist.exr").touch()

    def camera(self, cosine):
        az, el = map(math.radians, (-140., 27.))
        y = np.array([-math.sin(az), math.cos(az), 0.])
        sun = np.array([math.cos(az)*math.cos(el), math.sin(az)*math.cos(el), math.sin(el)])
        z = -sun * cosine + y * math.sqrt(1.-cosine**2)
        x = np.cross(y, sun)
        self.cam.return_value = dict(R=np.column_stack((x, np.cross(z, x), z)))

    def check(self, fade, frame=0):
        v = finish.linear({}, self.shot, frame, "final")
        expected = self.rgb * np.exp(-.8 * fade * .0011 * np.minimum(self.z[..., None], 60.)) + .8 * self.light
        np.testing.assert_array_equal(v, expected.astype(np.float32))

    def test_constants(self):
        self.assertEqual(air.ROOMS["square"][6], .0011)
        self.assertEqual(air.DEPTH, 100.)
        self.assertEqual([air.L.SUN[k] for k in ("az", "el")], [-140., 27.])
        self.assertEqual(finish.FS.mist(self.shot), .8)
        self.assertEqual(finish.FS.mist(dict(self.shot, id="desk")), .6)

    def test_dry(self):
        for shot in [dict(self.shot, air=False), dict(self.shot, id="wide"), dict(self.shot, scene="studio")]:
            self.assertIs(finish.linear({}, shot, 1, "final"), self.rgb)
        self.save(2, [], False)
        self.assertIs(finish.linear({}, self.shot, 2, "final"), self.rgb)
        self.assertIs(air.apply(self.rgb, "absent", 0.), self.rgb)
        self.cam.assert_not_called()
        self.read.assert_not_called()
        self.between.assert_not_called()

    def test_direct_or_resumed(self):
        self.save(0, ["square"], True)
        for cosine, fade in ((.8, 1.), (.375, .5), (.25, 0.), (.51, 1.), (.375, .5)):
            self.camera(cosine)
            self.check(fade)
        self.between.assert_not_called()

    def test_unrelated_media(self):
        for rooms in [["lane"], ["lobby"], ["lobby", "square"]]:
            self.save(0, rooms, True)
            self.check(1.)
        self.cam.assert_not_called()

    def test_first_visible_frame(self):
        self.save(0, [], False)
        self.save(1, ["square"], False)
        self.camera(.375)
        with self.assertRaises(FileNotFoundError):
            finish.linear({}, self.shot, 1, "final")
        self.save(2, ["square"], True)
        self.check(.5, 1)
        self.between.assert_called_once()
        self.read.assert_not_called()


if __name__ == "__main__":
    unittest.main()
