"""Experimental tangent relief on both sides of the belly. Dimensions in mm."""
import math

import numpy as np


class Trim:
    def __init__(self, r, depth=1.5, start=27., end=35.):
        """Two tangent circular arcs of equal radius join r to r-depth."""
        self.r, self.inner = r, r-depth
        self.start, self.end = start, end
        a, b = np.radians([start, end])
        self.e, self.f = np.array([math.cos(a), -math.sin(a)]), np.array([math.cos(b), -math.sin(b)])
        k = 2.*(1.-math.cos(b-a))
        # Norm of (r-h)*e - (r-depth+h)*f must be 2h.
        h = np.roots([k, depth*(4.-k), -k*r*self.inner-depth**2]).max()
        self.c, self.d, self.h = (r-h)*self.e, (self.inner+h)*self.f, h
        self.n = (self.d-self.c)/(2*h)
        self.mid = -math.degrees(math.atan2(*(self.c+h*self.n)[::-1]))
        assert 0. < start < self.mid < end < 90. and h > 1.5 and abs(self.n@self.n-1.)<1e-10

    def radius(self, angle, offset=0.):
        """Radius of the straight wall, or its inward parallel at a bevel layer."""
        if angle <= self.start:
            return self.r-offset
        if angle >= self.end:
            return self.inner-offset
        a = math.radians(angle)
        v = np.array([math.cos(a), -math.sin(a)])
        mid = self.c+(self.h-offset)*self.n
        if angle < -math.degrees(math.atan2(*mid[::-1])):
            c, s = self.c, 1
        else:
            c, s = self.d, -1
        return float(c@v+s*math.sqrt((c@v)**2-c@c+(self.h-s*offset)**2))

    def outline(self, y, offset):
        """Exact two arcs either side of the belly. The plate blank clips off the bottom."""
        import cadquery as cq
        a = self.radius(0.,offset)*self.e
        m = self.c+(self.h-offset)*self.n
        b = self.radius(90.,offset)*self.f

        def bisect(c, r, v):
            return c+r*v/np.linalg.norm(v)

        p = bisect(self.c, self.h-offset, self.e+self.n)
        q = bisect(self.d, -self.h-offset, self.f+self.n)
        rev = np.array([-1.,1.])
        return (cq.Workplane("XZ", origin=(0,y,0)).moveTo(*a)
                .threePointArc(tuple(p),tuple(m)).threePointArc(tuple(q),tuple(b))
                .threePointArc((0.,-self.inner+offset),tuple(b*rev))
                .threePointArc(tuple(q*rev),tuple(m*rev)).threePointArc(tuple(p*rev),tuple(a*rev))
                .threePointArc((0.,self.r-offset),tuple(a)).close().val())

    def envelope(self, ymin, y0, y1, fillet=1.5):
        """Keep the original faceted R1.5 return around the printed rim's seat."""
        import cadquery as cq
        wires = [self.outline(y0+fillet*(1.-math.cos(t)),fillet*(1.-math.sin(t)))
                 for t in np.radians(np.arange(0.,91.,15.))]
        return cq.Solid.makeLoft([self.outline(ymin,fillet)]+wires+[self.outline(y1,0.)],ruled=True)
