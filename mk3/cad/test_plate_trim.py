"""Synthetic CAD and FE checks. No frame solve or wheel build."""
import unittest
import numpy as np
from plate_trim import Trim
from plate_gap import corrected,NEEDED
import trim_bounds as T


def side(r=245.,y=72.1):
    p=np.array([[r,y,0.],[r-.5,y,0.],[r-.5,y,.1],[r-.5,y+.2,0.]])
    edges=[(0,1),(1,2),(2,0),(0,3),(2,3),(1,3)]
    return np.vstack([p,[(p[i]+p[j])/2 for i,j in edges]])


def wall(r):
    return np.array([[r,72.],[r+1.,72.],[r,73.],[r+.5,72.],[r+.5,72.5],[r,72.5]])


def model(s,r,y):
    x=side(r,y)
    tet=np.arange(10)[None,:]
    f=T.harmonics(np.repeat(wall(s)[None,:,:],128,axis=0))
    tri=np.arange(6)[None,:]
    low,keep=T.shell_floor(f,tri,y+.2)
    b=T.separation(x,tet,low)
    return b[0],T.witnesses(x,tet,b,f,keep,0)


class Tests(unittest.TestCase):
    def test_radius_and_tangent(self):
        t=Trim(246.)
        for off in [0.,.75,1.5]:
            j=t.c+(t.h-off)*t.n
            mid=-np.degrees(np.arctan2(*j[::-1]))
            self.assertAlmostEqual(t.radius(mid,off),np.linalg.norm(j))
            self.assertAlmostEqual(t.radius(t.start,off),246.-off)
            self.assertAlmostEqual(t.radius(t.end,off),244.5-off)
            r=np.array([t.radius(x,off) for x in np.linspace(20.,50.,3001)])
            self.assertTrue(np.all(np.diff(r)<=1e-10))
            for a in [t.start,mid,t.end]:
                h=.00001
                self.assertLess(abs(t.radius(a-h,off)-2*t.radius(a,off)+t.radius(a+h,off))/h,2e-5)

    def test_corrected(self):
        self.assertAlmostEqual(corrected(.4),0.)
        self.assertAlmostEqual(corrected(NEEDED),.5)
        with self.assertRaises(ValueError):
            corrected(-.6)

    def test_tetra_order(self):
        p=side()
        # As in calc_drop.strain: 8 is (2,3), 9 is (1,3).
        p[8,0]+=1.
        c=T.controls(p)
        self.assertEqual(c[8,0],p[8,0]+1.)
        self.assertEqual(c[9,0],p[9,0])

    def test_gap(self):
        lo,w=model(246.,245.,72.)
        self.assertAlmostEqual(lo,1.,places=5)
        self.assertAlmostEqual(w[0],1.)
        self.assertIsNone(w[-1])

    def test_overlap_witness(self):
        lo,w=model(246.,246.1,72.1)
        self.assertLess(lo,0.)
        self.assertEqual(w[-1],0)

    def test_radial_negative_axial_separated(self):
        lo,w=model(246.,246.1,71.)
        self.assertLess(lo,0.)
        self.assertIsNone(w[-1])
        self.assertAlmostEqual(w[0],np.hypot(.8,.4))

    def test_multiple_shell_triangles(self):
        p=np.vstack([wall(246.),wall(250.),wall(235.)+[0.,80.]])
        f=T.harmonics(np.repeat(p[None,:,:],128,axis=0))
        low,tri=T.shell_floor(f,np.arange(18).reshape(3,6),72.)
        self.assertAlmostEqual(low.min(),246.,places=5)
        self.assertEqual(len(tri),2)

    def test_quadratic_bulge(self):
        p=wall(246.)
        p[5,0]-=.2
        f=T.harmonics(np.repeat(p[None,:,:],128,axis=0))
        low,_=T.shell_floor(f,np.arange(6)[None,:],72.)
        self.assertAlmostEqual(low.min(),245.6,places=5)
        self.assertTrue(T.interior(np.array([245.9,72.5]),p))
        self.assertFalse(T.interior(np.array([245.7,72.5]),p))

    def test_reject_high_frequency(self):
        p=np.repeat(wall(246.)[None,:,:],128,axis=0)
        p[:,0,0]+=np.sin(2*np.pi*41*np.arange(128)/128)
        with self.assertRaises(ValueError):
            T.harmonics(p)

    def test_angular_interval_and_wrap(self):
        p=np.repeat(wall(246.)[None,:,:],128,axis=0)
        p[:,:,0]+=np.cos(2*np.pi*40*np.arange(128)/128)[:,None]
        f=T.harmonics(p)
        low,_=T.shell_floor(f,np.arange(6)[None,:],72.,n=721)
        self.assertLessEqual(low.min(),245.)
        self.assertGreater(low.min(),244.97)
        x=side()
        outline=np.full(3600,250.)
        outline[-1]=245.2
        self.assertAlmostEqual(T.separation(x,np.arange(10)[None,:],outline)[0],.2,places=5)


if __name__=="__main__":
    unittest.main()
