"""Conservation, boundary, mesh and failure cases for the stationary computer."""
import unittest
from unittest.mock import patch

import numpy as np
import shapely

import thermal as T


class TestHeat(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.plate = shapely.Point(0.,0.).buffer(133.,quad_segs=60)
        cls.hole = shapely.Point(3.,100.).buffer(8.)
        cls.grid = dict(step=3.,layers=3)

    def test_isothermal_and_conservative(self):
        src = [((-22.5,22.5,78.5,118.5),0.,0.)]
        faces,air,res=T.solve(self.plate,src,fan=1.,ambient=31.,**self.grid)
        np.testing.assert_allclose([*faces,*air],31.,atol=1.e-7,rtol=0.)
        self.assertAlmostEqual(res,0.,places=7)

    def test_contact_and_reference_invariance(self):
        g = self.plate.difference(self.hole)
        regular = T.coupled(self.plate,25.,**self.grid)
        perforated = T.coupled(g,25.,**self.grid)
        warmer = T.coupled(g,25.,ambient=45.,**self.grid)
        self.assertGreater(perforated['face'],regular['face'])
        for key in perforated:
            change = 0. if key=='imbalance' else 5.
            self.assertAlmostEqual(warmer[key]-perforated[key],change,places=6)
        self.assertAlmostEqual(perforated['junction']-perforated['face'],25.*(.131+.05))
        self.assertAlmostEqual(perforated['imbalance'],0.,places=7)

    def test_reciprocity_without_air_advection(self):
        # Swap unit sources at the same two metal control volumes.
        cells = [(-1.,1.,-1.,1.),(-1.,1.,89.,91.)]
        def probe(one):
            src=[(rect,float(one==i),0.) for i,rect in enumerate(cells)]
            peaks,_,_=T.solve(self.plate,src,ambient=0.,step=3.)
            return peaks[1-one]
        self.assertAlmostEqual(probe(0),probe(1),places=9)

    def test_failure_state(self):
        a=T.coupled(self.plate,25.,**self.grid)
        b=T.coupled(self.plate,25.,fan=0.,**self.grid)
        self.assertGreater(b['housing'],T.T_J401)
        self.assertGreater(b['housing'],a['housing'])
        with patch.object(T,'FILM_M2K_W',T.FILM_M2K_W*10.):
            c=T.coupled(self.plate,25.,**self.grid)
        self.assertGreater(c['junction'],a['junction'])

    def test_envelope_uses_both_floors_and_every_registration(self):
        grids = ((4.,(0.,0.),2),(3.,(.5,1.),3))
        cases = [T.coupled(self.plate,25.,step=h,shift=s,layers=n,floor=f)
                 for h,s,n in grids for f in (True,False)]
        m=T.bounds(self.plate,25.,grids=grids)
        for key in ('face','junction','body','housing','plate'):
            self.assertAlmostEqual(m[key],max(c[key] for c in cases))
        self.assertLess(m['imbalance'],1.e-6)
        self.assertLess(abs(cases[3]['junction']-cases[1]['junction']),1.)
        self.assertNotEqual(np.argmax([q['housing'] for q in cases])%2,
                            np.argmax([q['junction'] for q in cases])%2)

    def test_rejects_bad_data(self):
        for kwargs in (dict(layers=0),dict(layers=1.5),dict(fan=-1.),dict(fan=np.nan),
                       dict(fan=1.,sealed=True),dict(k=0.),dict(h=np.inf)):
            with self.assertRaises(ValueError):
                T.coupled(self.plate,25.,step=4.,**kwargs)
        with self.assertRaises(ValueError):
            T.coupled(self.plate,-1.)
        with patch.object(T.B,'NX_HALF',19.):
            with self.assertRaises(ValueError):
                T.coupled(self.plate,25.,step=4.)


if __name__ == '__main__':
    unittest.main()
