"""Manufactured fields, independent adaptive integration, synthetic replay."""
import contextlib
import io
import json
import math
from pathlib import Path
import tempfile
import unittest

import numpy as np
from scipy.integrate import quad
from scipy.optimize import minimize_scalar

import ribbon as R


def stations():
    return np.array([[r-1.,r+1.,math.radians(a),.04]
                     for a in np.linspace(-40,220,29) for r in (257.,268.,283.5)])


def integral(dx, slopes, lam):
    """Integrate dy/dx with x as variable, inverting x(t) analytically."""
    p = slopes*lam
    def curve(x):
        # x = 249 + 9*z + 4*z**3, z = t - .5
        z = math.sqrt(3)*math.sinh(math.asinh((x-249)/(3*math.sqrt(3)))/3.)
        a = (3.-12.*z*z)/(9.+12.*z*z)
        return math.hypot(1.,a-p[1])-math.hypot(1.,a)
    widths = dx.copy()
    widths[1] -= 10.
    return (widths@(np.hypot(1.,p)-1.)+
            quad(curve,244.,254.,epsabs=1.e-13)[0])/math.hypot(1.,p[0])


class TestRibbon(unittest.TestCase):
    def setUp(self):
        self.st = stations()
        self.field = R.Field(self.st)

    def test_exact_linear_motion(self):
        # Constant metal tilt to first row, bend corresponding to same tilt
        # through all rows. Last short interval stays flat.
        for m in (-.04,0.,.04):
            data = dict(metal=np.tile(m*(self.field.x[2:5]-150),29))
            data['bend'] = data['metal'].copy()
            slopes = self.field.slopes(data,197.8,False)
            np.testing.assert_allclose(slopes,[m,m,m,m,0.],atol=2.e-15)
            z = R.travel(self.field.dx,slopes,False)
            answer = (self.field.x[-2]-R.START)*(1.-1./math.hypot(1.,m))
            self.assertAlmostEqual(z['end'],answer,12)
            self.assertTrue(z['end_lo']<=answer<=z['end_hi'])
            self.assertEqual(z['minimum'],0.)
            if m<0:
                np.testing.assert_allclose(self.field.slopes(data,197.8),0.)

    def test_direct_integral_and_trajectory(self):
        rng = np.random.default_rng(16)
        n = 0
        for slopes in ([0.,0.,0.,0.,0.], [0.,.1,0.,0.,0.],
                       [.02,.22,.15,-.12,0.], [.08,-.04,.01,.02,0.],
                       *rng.uniform(-.24,.24,(100,5))):
            s = np.array(slopes)
            s[-1] = 0.
            v = lambda lam: integral(self.field.dx,s,lam)
            z = R.travel(self.field.dx,s,True)
            ref = min(v(0.),v(1.),minimize_scalar(v,bounds=(0.,1.),
                      method='bounded',options={'xatol':1.e-11}).fun)
            for key,answer in (('end',v(1.)),('minimum',ref),('maximum',max(0.,v(1.)))):
                self.assertAlmostEqual(z[key],answer,10)
                self.assertTrue(z[key+'_lo']<=answer<=z[key+'_hi'])
            if z['end']>.01 and z['minimum']<-.01:
                n+=1
        self.assertGreater(n,0)

    def test_flat_and_shortening(self):
        z = R.travel(self.field.dx,[0.,.1,0.,0.,0.],True)
        self.assertLess(z['end'],-.1)
        self.assertEqual(z['at'],1.)
        self.assertGreater(self.field.proxy([0.,.1,0.,0.,0.]),0.)
        self.assertAlmostEqual(R.REF,10.25022471447967,12)
        self.assertLess(R.UNLOADED[0],R.REF)
        self.assertGreater(R.UNLOADED[1],R.REF)

    def test_corner(self):
        self.assertAlmostEqual(R.guide_test(self.field,[0.]*5,True)[0],0.,12)
        v = .15
        h = R.guide_test(self.field,[v,-v,-v,-v,0.],True)[0]
        self.assertAlmostEqual(h,5.*(math.hypot(1.,v)-1.),12)
        self.assertGreater(h,.04)

    def test_gate(self):
        rows=[dict(mode='outlet',side=side,minimum_lo=-.127,maximum_hi=.967)
              for side in ('L','R') for _ in range(480)]
        self.assertEqual(R.travel_failures(rows),0)
        rows[0]['maximum_hi']=.969
        rows[1]['minimum_lo']=float('nan')
        self.assertEqual(R.travel_failures(rows),2)
        with self.assertRaises(ValueError):
            R.travel_failures(rows[1:])

    def test_matrix(self):
        """Generate 480 columns in the expected format. No FEA data used."""
        rng = np.random.default_rng(2)
        data = dict(stations=self.st.tolist(),cases=[])
        for a,b,c,(d,e) in R.product(range(0,360,15),(107.5,130,142,155,190),
                           ('nominal','softest shell'), ((35.7,.22),(39.7,.20))):
            row=dict(turn=a,y=b,shell=c,M=d,h=e,N=[0.]*87,
                     bend=rng.uniform(-1.,4.,87).tolist(),metal=rng.uniform(-1.,2.,87).tolist())
            def proxy(angle):
                def angular(k):
                    return [np.interp(math.radians(angle),self.st[j::3,2],
                            np.maximum(0.,row[k][j::3])) for j in range(3)]
                m,b = np.array(angular('metal')),np.array(angular('bend'))
                w = np.interp(R.GRID,[150.,257.,268.,283.5],[0.,*m])
                w += np.interp(R.GRID,[238.,257.,268.,283.5],[0.,*(b-m)])
                return float(np.hypot(np.diff(R.GRID),np.diff(w)).sum()-np.ptp(R.GRID))
            row['stroke'] = {'-24.0':proxy(-24.),'-162.0':proxy(198.)}
            data['cases'].append(row)
        with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()):
            path = Path(tmp)/'synthetic.json'
            path.write_text(json.dumps(data))
            st,cases = R.read(path)
            R.archived_bounds(R.Field(st),cases)
            rows = R.replay(st,cases,path,Path(tmp)/'synthetic.csv')
            self.assertEqual(len(rows),2880)
            self.assertLess(max(abs(z['proxy']-z['archive_proxy']) for z in rows
                            if z['mode']=='bin'),1.e-10)
            self.assertTrue(any(z['end_hi']<0. for z in rows))


if __name__ == '__main__':
    unittest.main()
