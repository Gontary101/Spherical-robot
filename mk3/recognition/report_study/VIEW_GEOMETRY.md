# One uncertain centre shared by two exposures

This exploratory diagnostic was added **after** observing the refusal
on development seed 4. It does not replace the decision in
`ball_report.py`. The two observations may share one world position
only if the reported object is stationary and the registrations are
consistent. Different physical objects can defeat that assumption.

## Why the first bound loses otherwise useful views

The initial check subtracts the maximum bearing error at each lens
separately. Those maxima may require different target positions.
For seed 4 the two final raw scores are both 0.949. The earlier picture
at 8.2 s and the final one at 12.4 s give a 0.388 m axle baseline.
The nominal separation is 12.011°. The two separate bearing bounds
reduce it to 2.064°. Minimising over one common disk instead gives
10.306°. The difference changes the geometric test at the original 5°
threshold. This example was used to develop the calculation, so the
change is not independent validation.

## Minimum over a disk

Move the origin to the midpoint of the two lenses and align the
horizontal axis with their chord. The lenses have coordinates (−a, 0)
and (a, 0). The uncertain target lies in a disk of radius r about (x, y).
If a lens belongs to the disk, return zero because the bearing can be
undefined. Coincident lenses provide no angular separation.

At target (X, Y), the cross-product magnitude of the vectors to the two
lenses equals 2a|Y|. Their dot product equals X² + Y² − a². For
0 < α < π the angular separation is at least α exactly when

    f(X,Y) = 2a |Y| cos α − (X² + Y² − a²) sin α ≥ 0.

Indeed f is the product of the two ranges and the sine of the difference
between the actual angle and α. That difference lies strictly between
−π and π. The sign of f therefore gives the comparison.

Consider the upper half-plane and the reflected lower half-plane
separately. Their disk centres are (x, q), for q equal to y and −y.
Skip empty intersections. On either clipped disk f is concave, so its
minimum occurs at an extreme point. Along the straight cut at Y = 0
the end points suffice. The circular boundary has points

    X = x + r u,   Y = q + r v,   u² + v² = 1,   Y ≥ 0.

Substitution makes f a constant plus a linear form on the unit circle.

    C = 2a q cos α − (x² + q² + r² − a²) sin α
    f = C + 2r [−x sin α · u + (a cos α − q sin α) · v]

Let L be the norm of the two coefficients in brackets. For L = 0 use C.
Otherwise try the direction opposite that coefficient vector. If the
point remains in the half-plane, the minimum is C − 2rL. If it lies
outside, the remaining minimum is at the arc end with greatest |X|.
There |X| equals |x| + √(r² − q²) and f equals (a² − X²) sin α.

The lower result from the two half-planes tests α on the whole disk.
Fifty bisection steps on [0, π] locate the minimum in floating point.
The formula describes exact geometry under the assumptions. The
implementation is numerical and uses no interval-arithmetic proof.

## A separate uncertainty for each camera position

Suppose each lens position in the same frame has Euclidean error at
most e. Write d₁, d₂ for its nominal distances from the disk centre.
If both dᵢ − r exceed e, the additional bearing loss is bounded by

    asin(e / (d₁ − r)) + asin(e / (d₂ − r)).

The diagnostic computes the largest e certified by this **sufficient**
bound with a 5° target. The pair above tolerates 0.04866 m under the
model. This does not measure odometry accuracy. Passing this sensitivity
test cannot certify registration, an object's class, the 10 cm target
disk or the existence of a safe route.

## Checks and reproducibility

`test_view_audit.py` compares 120 nonsingular configurations with
16 384 direct evaluations on each disk boundary. It checks analytic
symmetric cases, collinearity, singularities and rigid transformations.
The finite-grid discrepancy is bounded with the maximum bearing change
per metre, 1 / (dᵢ − r), and a nearest-point arc of at most πr / 16 384.
An extra 65 536-angle scan on the seed-4 pair gave 10.3061396417°,
against 10.3061396414° from the disk calculation.

```bash
python3 -B -m unittest -v test_view_audit
python3 -B view_audit.py dev angles-replay.json
```

All non-geometric checks and the admissible earlier pictures come from
the frozen rule. `exploratory_xy` uses only the last measured centre
and the final registration. The scoring code then compares it to the
separate label. The code has no access to the planner or actuator commands.
Both policies still accept the scripted two-view physical lookalike.
