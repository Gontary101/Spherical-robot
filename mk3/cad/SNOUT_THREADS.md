# Wheel spindle screws in the front housing of the RS04

The five W5 screws hold the stationary spindle (snout) through the wheel
plate. The mounting faces, hole locations, screws and torque in the model
are unchanged. This corrects the housing check and leaves the frozen
b30959c recording and CAD evidence separate.

## Which length and material to use

The unrecessed W5 socket head bears on the 6 mm flange. A 5 mm plate separates
the flange from the drive face. The M4 × 16 class 10.9 screw therefore enters
the housing by **16 − 6 − 5 = 5 mm**. The nominal limit for a purchased M4
hole is 6 mm. The generated tap-drill hole also includes an allowance for
runout. Neither number establishes the effective load-bearing length.
`wheel.SNOUT` defines the stack for W5 assembly and for both strength checks.
The geometric test passes both flanges, the motor solids and a local plate
coupon through the CAD joint kernel and reads all ten measured grips.

| Tapped part | Project shear assumption | Use |
|---|---:|---|
| Stationary RS04 housing | 0.6 × 170 = 102 MPa | W1 countersunk M4 and W5 socket head M4 |
| Rotating RS04 output | 0.6 × 276 = 165.6 MPa | Shaft M5 |
| 7075-T6 hub | 0.6 × 503 = 301.8 MPa | Hub M5 |

The RS04 housing and output properties require vendor confirmation. The
previous W5 impact calculation used 6 mm at 186 MPa instead of the housing
assumption used during tightening. This inflated predicted resistance
from 4,807 to 10,518 N per screw. The geometry allows at most 5 mm of
nominal penetration at the stated dimensions. Chamfers, incomplete threads
and tolerance losses can reduce it.

## Sensitivity

The original b30959c `calc_wheel.log` reports a separating demand of
4,455.8 N per screw at a 0.22 m drop, contact 130 mm from the mid-plane.
The project uses shear area 0.75 π d L, effective engagement L and torque
2.9 N·m. The installation force P follows T = K d P. K is the nut factor.
A fraction C of the separating demand Q increases screw tension before
separation. The remaining face compression is P − (1 − C) Q until contact
opens. The idealized screw demand is max(P + C Q, Q). Once contact opens,
the model neglects prying, redistribution and dynamics.

| Effective L, mm | K | C | Installation factor | Impact factor |
|---:|---:|---:|---:|---:|
| 5.00 | 0.20 | 0 | 1.326 | 1.079 |
| 4.75 | 0.20 | 0 | 1.260 | 1.025 |
| 4.50 | 0.20 | 0 | 1.193 | 0.971 |
| 5.00 | 0.20 | 0.20 | 1.326 | 1.064 |
| 5.00 | 0.20 | 0.30 | 1.326 | 0.969 |
| 5.00 | 0.18 | 0.20 | 1.193 | 0.977 |

The project still requires **1.25** for thread shear on tightening and
**1.00** under the specified exceptional impact. The original max(P, Q)
screen is the **minimum possible screw demand** in this model, corresponding
to C = 0. Passing this screen alone cannot release the joint. The table is a
parameter study. It establishes no manufacturing tolerances.

At K = 0.20, nominal P is 3,625 N. At least 4.714 mm effective engagement
is needed for tightening. The impact screen alone needs 4.635 mm at C = 0.
At the full 5 mm, the impact force requires C ≤ 0.265. Maintaining face
compression at that force would additionally require C ≥ 0.186.
The two bounds depend on retained clamp load. Do not select torque or
approve an impact height from this calculation.

Only the external load scales with the force through the disc and star.
The corrected height interpolation uses the limit on Q while keeping P
fixed. Where the load can never open the joint, that orientation contributes
no thread-driven height limit unless tightening already overloads it.
The reported height remains conditional on all other model assumptions.

## Before releasing hardware

1. Obtain the actual housing material, proof data, tap depth, runout and
   permissible torques from the vendor. Check screw length and remaining
   clearance to the bottom on both sides.
2. Measure effective engagement and the torque–tension distribution on
   the actual finishes and locking compound. Measure retained clamp after
   temperature cycling and repeated loading.
3. Instrument the five screws under combined radial, axial and tilting
   loads. Identify separation, slip and thread stripping. Reassess bolt
   and housing stress, preload loss and redistribution with those data.

Run the checks from `mk3/cad` with the project environment.

```bash
python -B -m unittest -v test_snout_joint test_snout_seat test_cap
python -B calc_wheel.py
```

The first test file alone uses only the Python standard library. The other
tests use CAD solids and the numerical wheel module. The full command also
solves the shell model. Results on contacts, arms, the printed rim or the
film require their own checks.

### Replayed wheel calculation

The full local run returned 114 checks above or at their requested factors,
compared with 112 in the original log. The separating demand stayed at
4,455.8 N. The nominal W5 thread factor changed from 2.36 to 1.08. The
interpolated thread-only limits now round to 26 cm and 23 cm for 35.7 kg and
39.7 kg. The historical 60 cm values were clipped at the top of the height
grid. The first nominal limit across the wheel model remains the inner bearing
at 22.6 cm and 20.6 cm. These predictions still use the original bearing check,
which does not provide the recommended 1.5 static factor under shock. They
are not permissible operating heights.
