# Signed travel of the experimental LED feed

This study concerns the historical experiment in `swarm/jointfeed`. It combines **244.5 mm drilled plate CAD** with a **246 mm support reference** in the mechanical model (`calc_ring.R_PLATE`), a 238 mm interpolation root, revised PA12 sectors and the original **−0.30 to +0.90 mm** slider stops. The newer geometry on `codex/mk3-guided` requires its own loads and travel checks. All distances below are in mm.

## Replay with station fields

The separate replay retained 87 metal and 87 total displacements for each of the 480 landings. The station table matches exactly. The largest absolute differences from the previous archive are 6.97 × 10⁻⁸ N in individual reactions and 3.08 × 10⁻¹⁰ mm in reconstructed scalar stroke. The latter exceeds the 10⁻¹⁰ mm numerical guard. The two data sets remain distinct. The widest numerical enclosure in the replay is 8.79 × 10⁻⁷ mm.

| Placement, clipped field | Minimum radial stroke, mm | Maximum, mm | Negative at full load | Negative during proportional loading |
|---|---:|---:|---:|---:|
| L, −24° | 0 | +0.76702327 | 0 | 0 |
| R, 198° bin | −0.01094830 | +0.59054065 | 9 | 116 |
| R, 197.8° outlet | −0.01102242 | +0.58967332 | 9 | 116 |

The maximum on L occurs at pitch 60° and offset 142 mm. On R it occurs at 285° and 130 mm. Both use the softest shell and 39.7 kg. The R minimum is at 285°, 155 mm, nominal shell, 35.7 kg. At 197.8° its most negative value occurs at λ = 0.129506. The same case finishes at **+0.48119 mm**. Using signed displacements without clipping leaves the extrema unchanged at the printed precision and gives 26 negative R endpoints and 117 negative paths. Negative counts require the upper numerical bound to be strictly negative.

Neither hand reaches a nominal stop or comes within 0.05 mm of one in this model. In the thermal and assembly scenario below, **27 left cases exceed the allowed stroke** and none on R. L requires at least **1.31102 mm** of travel after optimal re-centring. At nominal zero its limiting temperature change is about 11.04 K under the assumed differential expansion. At the positive extreme the sum including assembly and thermal movement exceeds the physical stop by 0.08902 mm before end reserve. The largest lower bounds on the guide half-gap at interior knots were 0.00640 L and 0.00886 R at the drawing angles. Neither reaches 0.04. Bond transitions and actual guide curvature remain open.

## What follows from the earlier scalar archive alone

The left slider needs at least **0.73424 mm** of positive radial travel in the interpolation used by the clearance study. The upper bound on the same peak is 0.77501 mm. The lower witness is the 60° pitch at lateral offset 142 mm, softest shell, 39.7 kg, 0.20 m drop. These bounds use only the station locations and the clipped scalar results in `load-fast/partition-matched.json`.

The pins allow −0.30 to +0.90. The prototype's `LED_FLEX.md` requires 0.05 end reserve, specifies assembly zero to ±0.03 and illustrates a differential expansion of 80 ppm/K over 60 mm for a 40 K change. Taking that excursion **in both directions**, independently of the landing, gives 0.192 thermal movement and a total allowance of 0.272 per end. The remaining interval is **−0.028 to +0.628**. Between 25 and 27 of the 480 left cases exceed the upper limit under these assumptions. With rest included, even re-centring the slider would require at least 0.73424 + 2 × 0.272 = **1.27824** total travel against 1.20 available. At the nominal zero the upper bound on allowable positive thermal excursion is 17.87 K under this same expansion model.

At the lower witness the worst positive sum before end reserve exceeds the physical stop by at least 0.05624. The 0.20 N tension limit would elastically extend 64.3 mm of two continuous 0.55 × 0.018 copper traces by only 0.00591 at 110 GPa, even ignoring the laminate stiffness and initial preload. Do not rely on elastic stretching to make up the difference. Confirm the actual expansion, temperatures, zero setting, relative motion of the supports, drag and stiffness before sizing any replacement. Changing travel also changes contact wipe, return force and slot clearance.

On the rear side the old scalar alone bounds signed travel only to **[−0.10152, +1.27098]**. The positive end is unresolved by those data. For example, a separate bound of 1 mm on the first interpolated metal displacement at 198° would imply an upper bound of +0.84694 in the clipped model. That is a sufficient condition, not an observed displacement.

## Path and sign convention

Local X is radial and local Y points outwards on each hand. The loaded neutral line has ordinate `y0(x) − λ w(x)`. The field w points inward. λ goes from zero to one along a proportional interpolation of one solved load case. This checks intermediate shapes on that path only. Real contact switching and dynamic overshoot require a time history.

The straight L and curved R ribbon centre lines run from 220.4 to 284.7. On R the cubic begins at 244 and ends at 254. Its coordinates relative to its start, read from `light_flex._strip`, are

    y(t) = 6t² − 4t³
    x(t) = 12t − y(t)             0 ≤ t ≤ 1

The unloaded arc measures 10.25022471 over its 10 mm projection. The unloaded total lengths are 64.30000000 L and 64.55022471 R. The direction of the 2 mm rise is the same in the right plate's local drawing after the assembly half-turn.

Each row radius R1, R2, R3 is the mean of the corresponding station midpoints. The archived radii are 256.96849, 267.99346, 283.54954. Interpolate the station fields in angle after clipping each inward displacement to zero from below, as in `probe_interfaces.displacements`. Let m be the first interpolated metal value and b1 through b3 the total bend values. The slopes of w on successive intervals divided at 238, R1, R2, R3 are

    s0 = m / (R1 − 150)
    s1 = (b1 − 88 s0) / (R1 − 238)
    s2 = (b2 − b1) / (R2 − R1)
    s3 = (b3 − b2) / (R3 − R2)
    s4 = 0

The ramp is entirely inside the s1 interval. Define `e(p) = hypot(1,p) − 1`. Every straight portion of width d contributes `d e(λs)` to the length change F. Replace the 10 mm projected ramp portion by `A(λs1) − A(0)`, where

    A(p) = integral from 0 to 1 of hypot(x′, y′ − p x′) dt

The result can be negative even though the old proxy cannot. With an inextensible ribbon, fixed tip and slider translating in radial X on the first inclined interval, the required **radial** stroke is `S = F / hypot(1, λs0)`. The CSV also records F at full load as `delta` in case motion is measured along the inclined feed. This model fixes the support radii and omits in-plane shortening, adhesive shear, ribbon tension, play and torsion. Actual slider displacement can differ.

## Numerical checks and bounds

For the archive-only test let q be the old polygonal excess over the straight projection. By the chord inequality the continuous flat excess E is at least q. Cells wholly inside each non-flat interval cover 17.6, 18.9, 10.9 and 15.5 respectively. Their contributions alone bound E from above by 1.01146543 q, using the largest ratio of interval width to covered width. Since the first interval contributes 17.6 e(s0), the full L radial stroke is at least `q / (1 + q/17.6)`. These estimates include no thermal term.

For R, add `D(p) = A(p) − A(0) − 10 e(p)` to the flat excess. D decreases with p because the nominal ramp slope is nonnegative and the derivative of e is increasing. The 18.9 mm of full cells on the s1 interval imply `|s1| ≤ 0.285494` over the archive. Evaluating D at the negative bound gives the conservative upper limit. For the lower limit, use a tangent at p = 0.104779 to the convex length change over the entire interval from 238 to R1 and drop all other nonnegative terms. Dividing by the slider scale cannot increase the magnitude of a negative value. The optional 1 mm metal condition follows from b1 ≥ 0 and the expression for s1.

With the two full fields, split each Bézier into 1,024 subarcs. The sums of chord lengths and control polygon lengths bound the arc from below and above. Subtract the opposite bounds for the unloaded arc. A separate 24-point Gauss rule estimates F. The enclosures bound discretisation in real arithmetic with a 10⁻¹⁰ mm roundoff guard in the code. They do not bound CAD tolerances, material uncertainty or floating-point errors by directed rounding.

The maximum stroke along a proportional path occurs at an endpoint. F is convex with F(0) = 0. The sign of S′ is that of `(1 + c λ²) F′ − c λ F`, with c = s0². Its derivative is nonnegative because F″ ≥ 0 and λ F′ ≥ F. Locate the minimum by bisection where necessary. A tangent to the lower chord approximation of F, divided by the slider scale and minimised analytically, bounds the true minimum from below. Evaluating the upper control length at the candidate bounds it from above. The code checks every enclosure to within 0.000002 mm.

## Curvature and the guide

On the open ramp the shear by p leaves the curvature numerator unchanged. With u = |1 − 2t|, the radius is at least `(9 + 3u²)³ / (144u)`, minimised at u² = 0.6. Thus **11.2936 mm** is a lower bound on this smooth portion for any s1. The target is 10 mm. The web interpolation also creates slope jumps at its knots. The arc result cannot qualify these corners, the saddle, the mouth or the bonded tip.

The optional guide test estimates the minimum vertical half-gap needed for a centre line of radius at least 10 to round each interior corner, under the same fixed-X interpolation. Reflect a peak into a valley. At the knot the actual tangent angle must lie either below or above the midpoint of the two guide angles. On at least one outgoing side the sine of the tangent then starts no higher than its corresponding midpoint value u. Since the derivative of this sine along X equals signed curvature, rise over distance d cannot exceed `R [sqrt(1 − u²) − sqrt(1 − (u + d/R)²)]` up to tangency. Compare this with the straight guide rise, allowing twice the half-gap for simultaneous shifts at the knot and at d. Use the smaller of the two side bounds and stop before another knot, ramp or guide end. A result above 0.04 means the idealised centre line cannot fit that vertical corridor with a 10 mm radius. A smaller value leaves fit unresolved. The actual guide may smooth out the interpolated jumps or deform its bore. The final row is outside the guide and within the nominal bond.

## Reproduction

Run in the extracted study archive with Python, NumPy and SciPy. The first command uses only the older scalar series. The second requires both station fields per case, saved directly from `calc_room.stop`.

```sh
cd ribbon
python ribbon.py ../load-fast/partition-matched.json
python ribbon.py ../load-fast/partition-matched.json ../load-contact/matched-matched.json --out results.csv
python -m unittest -v test_ribbon
```

The `bin` series uses −24° and 198° to match the old bins. Compare the archived station table, all 87 reactions per case and both old scalar strokes before transferring any conclusions. The `outlet` series uses −24° and 197.8° as drawn. The `unclipped` series retains signed station displacements at the drawing angles to assess sensitivity to the clearance model's clipping. Each series has two rows per landing. A negative `minimum` may occur before full load even with positive `end`. The five tests include analytic linear motion, negative travel, a rounded corner, independent adaptive integration in radial coordinates and a synthetic 480-case replay. Synthetic fields provide software checks only.
