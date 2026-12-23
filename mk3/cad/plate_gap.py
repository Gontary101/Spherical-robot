"""Static plate against a loaded local PA11 strip. No frame or hub-seat motion."""
import math
import sys
import numpy as np
from plate_trim import Trim

R, BELLY = 246., 181.
TARGET, SAMP = .5, .4
NEEDED = math.hypot(TARGET,SAMP)


def corrected(raw):
    if raw < 0:
        raise ValueError("A signed overlap is not a point distance")
    return math.sqrt(max(raw*raw-SAMP*SAMP,0.))


def shell(p):
    """Landed shell coordinates have only 40 harmonics. Reconstruct them at any angle."""
    m = p["moved"]
    assert m.shape == (128,11,2) and np.isfinite(m).all()
    assert np.allclose(p["angles"],np.arange(128)*360/128)
    coeff = np.fft.rfft(m,axis=0)/128.
    assert abs(coeff[41:]).max()<1e-10
    coeff = coeff[:41]
    coeff[1:] *= 2.
    order = np.arange(41)

    def evaluate(a):
        return (np.exp(-1j*np.outer(np.radians(a),order)) @ coeff.reshape(41,-1)).real.reshape(-1,11,2)

    # Convert radial values on quadratic edges to Bernstein controls.
    # Their convex hull contains the true interpolating polynomial.
    controls = coeff[:,:,0].copy()
    controls[:,1::2] = 2*controls[:,1::2]-.5*(controls[:,:-1:2]+controls[:,2::2])
    curvature = (order**2 @ np.abs(controls)).max()
    # Independent direct solver comparison at the physical stock belly angle.
    check = evaluate(math.degrees(math.asin(BELLY/R)))[0]
    assert np.max(abs(check-p["direct"])) < 1e-8
    return evaluate,curvature


def cap(trim,a):
    """Upper bound on stationary plate radius at downward angle a."""
    if a <= 0. or a >= 90.:
        return R
    return min(R if trim is None else trim.radius(a),BELLY/math.sin(math.radians(a)))


def bound(p,trim=None,step=.1,spread=.6):
    """Euclidean lower bound against two adjacent faces, independent of axial gap.

    For angular difference >= spread the lateral separation alone is at
    least r_shell*sin(spread). Otherwise use the largest plate radius within
    that many degrees. The plate cap decreases throughout the front quadrant.
    """
    evaluate,curvature = shell(p)
    angles = np.linspace(-180.,180.,round(360/step)+1)
    r = evaluate(angles)[:,:,0]
    r[:,1::2] = 2*r[:,1::2]-.5*(r[:,:-1:2]+r[:,2::2])
    lower = r.min(axis=1)
    # A twice differentiable function is within max|f''|*h^2/8 of its secant.
    err = curvature*math.radians(angles[1]-angles[0])**2/8. + 1e-8
    lo = np.minimum(lower[:-1],lower[1:])-err
    plate = np.array([cap(trim,l-spread) if l-spread>=0. and h+spread<=90. else R
                      for l,h in zip(angles,angles[1:])])
    gap = lo-plate
    k = gap.argmin()
    far = lo.min()*math.sin(math.radians(spread))
    return min(gap[k],far),angles[k],err,far


def main(filename):
    p = np.load(filename)
    t = Trim(R)
    print("static plates / archived f92753b wheel only, pitch 45, y=155")
    print("target corrected",TARGET,"raw",NEEDED)
    evaluate,_ = shell(p)
    for trim in [None,t]:
        print("stock" if trim is None else "relieved")
        for step in [.1,.025]:
            raw,a,err,far=bound(p,trim,step)
            print(f"  step {step}, lower raw {raw:.6f}, corrected {corrected(raw):.6f}, interval at {-a:.3f} deg, "
                  f"interpolation allowance {err:.7f}, angular bound {far:.5f}, margin over raw requirement {raw-NEEDED:.5f}")
        stop = math.degrees(math.asin(BELLY/(t.inner if trim else R)))
        for a in [27.,30.,33.,36.,39.,42.,45.,47.37251967,stop,48.]:
            v = evaluate(a)[0,int(p["corner"])]
            radius = cap(trim,a)
            radial = v[0]-radius
            print(f"  {-a:9.5f} PA11 ({v[0]:.5f},{v[1]:.5f}) plate <= {radius:.5f}, "
                  f"radial {radial:.5f}, corrected radial {corrected(radial):.5f}")


if __name__=="__main__":
    main(sys.argv[1])
