# How GYRA Mk3 load limits were chosen

At `5fb922b` the limits combine **predicted loads**, **component calculations** and **project decisions**. A simulation passing them tells us which loads it encountered. Hardware capacity and service life still require testing. The initial Mk3 snapshot `6cbfab2` already contains most of these numbers, so some original choices can only be reconstructed.

## Arm loads

| Quantity | Basis and scope |
|---|---|
| 383 N repeated, both tips | The [earlier LC7 table](freeze.md) put the full weight on one tip wheel. The [earlier 39 kg mass](../cad/calc_wheel.py) gives 382.59 N. The controller retained 383 N. [Current LC7](../cad/iface.py) uses (35.7 + 4) × 9.81 = **389.457 N**. Rear roller gaps can put the entire tip load on one wheel. |
| 515 N once, front only | [Arm calculation, `weight()`](../cad/calc_arm.py) records 19 simulated kerbs. The 15 Hz peak was 514 N on the outer front wheel at a 100 mm kerb, 20° approach and 4 kg cargo. LC7b rounds up to 515 N. Rear peak was 231 N. Rear stays capped at 383 N. |
| 80 N front, 90 N rear sideways at 15 Hz | The kerb sample peaked at 79 N sideways and had only 38 N sideways at the 514 N peak. LC7 combines 80 N with full weight. [Plate calculations](../cad/calc_plate.py) use 90 N for LC7 and LC7b. [Historical guidance](../../HANDOFF.md) calls 80 N the target and 90 N the allowance. No separate rear failure calculation establishes exactly 90 N. |
| 300 N across the arm in its plane at 15 Hz | LC5 takes 120 N·m actuator torque divided by a 0.400 m lever. Axial force can be larger. |
| 600 N front, 570 N rear along the arm at 100 Hz | LC8 uses saved stair landings. The [flexible replay](../cad/calc_land.py) models the tread and joints at 0.05 ms. For each landing, [`landing()`](../cad/calc_arm.py) scales the simulated 100 Hz root force by (available factor / required factor)^(1/1.3), assuming force scales with impact speed to power 1.3. Replaying [the table](../cad/land.json) gives minima of **605.3 N** at the front wheel clamp and **574.7 N** at the rear trunnion with the outer roller over a gap. These round down to the operating limits. The stair controller aimed for 515 N at the root. |
| 250 N repeated, 500 N maximum sideways at 100 Hz | The [earlier impact study](../cad/README.md) used 11 variants of one fall and the trunnion bearing to justify 260/520 N, allowing possible bearing dents at the upper value. [Control](control.md) and [stairs](stairs.md) lowered these to 250/500 N for the actuator bearing. The exact conversion to tip force is undocumented. The 61810 bearing variant and rating remain assumptions. |
| Short in-plane transverse blows at 100 Hz | Above 60 N·m motor torque the pair is 350/420 N. At or below 60 N·m it is 480/570 N. The same impact study cites tube bending near screw holes and flange slip. The inner wheel also counts a repeated event if sideways force magnitude / 250 + in-plane resultant / 570 exceeds one, with forces in N. |

**The margin depends on the load combination.** In `calc_arm.weight()`, the LC7 trunnion factor is 2,240 / 1,528.7 = 1.465 against 1.50 required. Changing only the lateral input from 80 to 90 N gives 1.354. A single clutch gives 1.213 against 1.30. The code accepts both original exceptions. LC7b generally requires 1.20. LC8 uses 1.20 for several structural checks and 1.00 against static bearing ratings. Three [overloaded landings](load_path.md) are excluded from the passing rows.

### Exact envelope for the trunnion and tip clutches

The current sizing point uses 35.7 kg plus 4.0 kg of cargo. At 9.81 m/s² this gives
**389.457 N**. The earlier 383 N target in the controller remains a separate use case.
Two supports carry the rigid shaft in the hand calculation. The RS04 reaction centre
is assumed at 27 mm, the middle of the 7 mm trunnion at 62 mm. The separation is
35 mm. Wheel centre coordinates of 46 and −20 mm give a maximum offset of 47 mm.

Let P denote force in the arm plane, H the magnitude of the side force, L the
arm length and R the tip radius. The moment normal to the shaft has a fixed
term of magnitude HL and a rotating term of magnitude |P(y−27) ± HR|. Its
upper bound is attained with the in-plane load along the arm and the
adverse lateral sign. The actuator torque about the shaft is then zero.
At the inner wheel the exact maximum trunnion reaction in this model is

    F_max = (47 P + 440 H) / 35

with lengths in millimetres. This bound holds for every permitted angle.
The [unit tests](../cad/test_arm_envelope.py) reconstruct the contact moment from
the three-dimensional vectors and compare both signs and the axial endpoint.
Other checks, such as tube stress, retain their own angle sampling.

| Quantity | Current combination | Consequence at the specified factor |
|---|---:|---|
| Trunnion at P = 389.457 N and H = 80 N | 1,528.699 N | C₀ ≥ 2,293.05 N for 1.50, versus 2,240 N listed |
| Maximum H at P = 389.457 N | 77.187 N | Existing C₀ and 1.50 |
| Maximum P at H = 80 N | 363.121 N | Existing C₀ and 1.50 |
| Friction torque at μ = 0.9 and R = 40 mm | 14.02045 N·m | 18.22659 N·m per clutch if either alone must give 1.30 |
| Two nominal 17 N·m clutches | 2.425 at equal split | At 2.00 the more loaded clutch can carry at most 60.626% |

The single-clutch friction coefficient at factor 1.00 is **1.09126** and at
1.30 it is **0.83943**. Rounding the former upward to 1.1 overstates capacity.
The 2.47 value in the old diagnostic was based on an earlier load. The calculation
now reports the limits from the same forces as the check.

Both exceptions are still recorded. The inequalities above give conditional
sizing boundaries. No new controller limit follows from them. Verify the support
reaction centre, installed clearance, grip and engagement of both freewheels on
a test rig before relying on the two-bearing model or on equal sharing.
The bearing model for LC8 includes different transient assumptions.

## Main wheels and printed rim

The [wheel specification](../cad/README.md) distinguishes 20,000 applications from one exceptional contact per upright wheel. It permits up to 3 ms of smoothing. A nominal recalculation with [`calc_wheel.ground()`](../cad/calc_wheel.py), calling [`sink(load, kind)` then `stress()`](../cad/tyre.py) at each load, gives the following.

| Contact | Repeated | Exceptional | Design basis |
|---|---:|---:|---|
| Flat | 1,440 N | 2,180 N | PA11 shell beside the crown. At 1,440 N the 20,000-cycle fatigue factor is 31.57 / 24.02 = **1.31** against 1.15 required. At 2,180 N the strength factor is 54 / 36.48 = **1.48**. The source tabulates the limits without solving for these exact cutoffs. |
| Edge | 600 N | 820 N | The solid TPU rib controls. At 600 N the estimated tearing energy is 0.45 kJ/m² for a 0.1 mm flaw. At 820 N the model leaves 1.03 mm of rubber against a 0.70 mm target. The 900 N reserve case leaves 0.90 mm. Printed TPU still needs bench tests. |

**170 N at the rim** is a concentrated frame load at radius 267 mm in [`calc_drop.py`](../cad/calc_drop.py). Its comment cites 49 N nominal, 91 N cold with poor tolerances and a 50% allowance for stretching. That gives 136.5 N and leaves the additional reserve to 170 N unexplained. [`calc_room.hardest()`](../cad/calc_room.py) compares the cold reaction with this bound. Local PA12 strain depends on the [pressure distribution](pre_render.md) and requires a separate check.

## Which signal is checked

- [Current mission scoring](../autonomy/play.py) and [recording checks](../demo/film/filmspec.py) use 80/90 N front/rear sideways. The mission score alone misses short blows. [Recordings](../demo/record.py) use the filtered in-plane tip resultant at 15 Hz, tip contact components and wheel loads at 100 Hz. Each category permits at most one excursion over its repeated threshold per recording, with a separate absolute ceiling. This counting rule cannot establish fatigue life.
- [Frozen stairs](../stairs/next/cl.py) apply 80 N sideways to both tips, the full filtered tip vector and a separate per-wheel check. [Their implementation](../stairs/next/roll.py) still uses 260/520 N sideways and evaluates axial impacts at the arm root. The recorder measures tip contact. Compare the same signal, location and bandwidth before interpreting different pass counts.

### Front skate boss and M8 engagement

The adhesive lap and the screw engagement describe different interfaces. The
countersunk M8 × 25 starts at the flush head face. On the outer wheel 14.00 mm
of cap and web leave 11.00 mm in the steel shaft. On the inner wheel the boss
stands 0.05 mm proud in the nominal assembly. That extra grip leaves 10.95 mm.
The two rear joints have 12.15 mm each. The check continues to credit the
smaller historical 10.50 mm on the rear pair. [The stack test](../cad/test_tip_stack.py)
cuts these four actual joints with the CAD kernel. Geometric engagement is an
upper bound on fully formed threads. Check lead-in, runout and tap depth.

In the front shaft the shorter engagement gives a simple thread-shear factor of
2.025 against a 1.50 requirement, down from 2.209 with the adhesive length.
The cylindrical bond has diameter 15 mm. Under the uniform shear approximation
its effective length in mm must satisfy

    L ≥ SF × hypot(1000 T / 7.5, H) / (π × 15 × τ).

Here T is in N·m, H in N and τ in MPa. At the centred LC7 contact, T = 14.02045,
H = 80, SF = 1.50 and τ = 5 give **11.91182 mm**. The machined boss is 12 mm long.
The original instruction permitting a 0.40 mm projection could leave only
11.60 mm on the shaft. The updated instruction restricts the projection to
0.05–0.08 mm and independently requires at least 11.92 mm of effective lap.
The nominal CAD volume and fastener placements are unchanged. This adds a
separate process check to the 110 earlier hand calculations.

This narrow window requires an installed gauge measurement and process trials.
Only 0.03 mm separates the nominal overlap from the process requirement.
Chamfers, voids, slip, peel, off-centre contact and fatigue may invalidate the
uniform stress model. At nominal overlap an adverse longitudinal offset of
about 0.116 mm already uses the remaining torque margin. A larger clutch
rating by itself cannot improve this bond. No release for manufacture follows
from the nominal calculation.

### Stow retention and release

The **nominal stow detent misses the 5 g target**. The original maximum used an
ideal sharp edge at the 3.7 mm radius, multiplied a single plunger peak by the
sum of the two levers, included 0.8 N·m of pivot friction, and used the front
arm without its fasteners. The new [contact model](../cad/arm_detent.py) evaluates
both levers at the same angle and follows the actual turned pin specification.

Combining the drilled, fastened bodies gives first moments of 0.302592 and
0.304322 kg·m for the front and rear. The transverse load case is governed by
the latter, 5 × 9.81 × 0.304322 = **14.927 N·m**. The assembly test recovers these
moments from 33 and 39 moving parts. Each pin has radius 4 mm. The turned nose
has a 0.30 mm, 45° chamfer. The modelled stock cylinder is retained as a second
case, since the mesh in the film has no chamfer.

For a plunger at radius d = 64 or 76 mm, pin offset o = 6.45330 mm and angle q
from the folded stop, the axes are separated by

    D = hypot(d (cos q − 1), o − d sin q).

Let B denote pin radius, c chamfer width, R ball radius and j axial depth along
the chamfer. The active point maximises the lift of the ball. Writing
r = max(0, D − B + c − j), maximise √(R² − r²) − j on 0 ≤ j ≤ c. The solution
is j = clamp(D − B + c − R/√2, 0, c). The two endpoints cover the flat nose
and the cylindrical edge. Differentiate along the real path to transform
the 57–104 N spring law into torque. With zero friction this torque is the
angular derivative of the spring energy. With sliding friction, the contact
normal and the full slip direction give different opening and closing torques.

| Pin case | Holding torque at stow, no friction | Opening peak, μ = 0.12 | Minimum closing factor |
|---|---:|---:|---:|
| Unchamfered Ø8 in the film | 12.865 N·m | 16.820 N·m | 1.166 |
| Turned Ø8 with 0.30 mm chamfer | 11.463 N·m | 14.986 N·m | 1.446 |

Even adding the former 0.8 N·m contribution leaves both cases below the target.
A fictitious sharp edge at 3.7 mm starts unloaded and peaks only after the arm
moves. The calculation now reports the initial resistance and samples one
simultaneous path every 0.0002° to 13°. It checks separation at the far end.
[Tests](../cad/test_arm_detent.py) independently sample the chamfer, verify
virtual work by finite differences and repeat the extrema at half the grid
spacing. The opening and folding margins are quasistatic estimates. The 5 g
equivalent torque alone cannot predict escape under a timed impact.

This is a new adverse result on unchanged nominal geometry. The earlier
110-line calculation and the separate geometry checks predate the change.
There are now 111 rows with the added boss process check. Two existing LC7
exceptions remain, and the detent is a third shortfall with **no exception**.
The candidate in `GYRA-Verrouillage-52.zip` needs a separately tested spring,
indexed pin profile and measured gaps. Keep it out of the committed stock assembly
until opening, closing and retention have been measured under load.
