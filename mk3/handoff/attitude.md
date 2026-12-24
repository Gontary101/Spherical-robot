# Two-wheel travel with both arms clear

**Development calculation, smooth straight floor.** The 35.5804 kg CAD table and raised mast put the folded CG 19.18 mm below the axle and 0.04 mm forward. The model's rolling resistance calls for **3.82 mm forward** at steady speed on level ground. That requires 11.37° nose up with both arms folded. Lowering the mast reduces this to 10.44°. Moving only the front arm within the folded guard to 0.22 rad reaches just 1.03 mm forward.

## Use the arms as counterweights

After opening both arms with the mast down under `control/arms.order`, raise the mast. With angles in radians from stow, use **qF = 1.95 + d, qR = 1.95 − d**, keeping |d| ≤ 0.77. A positive d moves the front tip forward and the rear tip upward. Each row describes a settled posture. Varying d in motion adds inertial torques.

| Condition on level ground | d | Forward acceleration at zero pitch (m/s²) |
|---|---:|---:|
| Rest, CG centered | 0.0034 | 0 at rest |
| Accelerate | 0.7700 | +0.128 |
| Accelerate gently | 0.6670 | +0.100 |
| Cruise | 0.3402 | 0 |
| Brake gently | −0.2433 | −0.200 |
| Brake | −0.7700 | −0.361 |

At zero pitch the steady forward grade range is −2.31° to +0.82°. Allowing 5° of pitch each way widens the level acceleration interval to −0.408 through +0.174 m/s². At zero pitch and the strongest listed braking, constant deceleration from 0.5, 1 and 2 m/s takes 0.35, 1.38 and 5.53 m. These estimates omit reaction time, arm motion and settling. They cannot serve as stopping guarantees.

A sweep of 309 postures passed the ordering guard and showed no arm or mast penetration in MuJoCo. Gravity required at most 2.99 N m per arm. At zero pitch each tip clears the floor by at least 244 mm. Allow the tips to sweep to ±625 mm along the travel axis and 735 mm above the floor. Check LiDAR and camera obstruction, overhead clearance, people and obstacles throughout that volume. Keeping only the front arm extended can reach +0.382 m/s², but the raised mast blocks switching which arm is stowed.

## Compact options

- Both arms low at 3.18 rad give 68 mm tip clearance and a 34.51 mm CG drop. Cruise still takes 6.43° nose up. Pitch and uneven ground reduce clearance.
- With arms folded, a secured 1.398 kg load centered at x = +100 mm, z = −134 mm in the front drawer would trim forward cruising. This uses almost all of the drawer's 1.5 kg allowance. The model treats the load as rigid. Check actual fit and restraint. At ±5° the available acceleration is only about ±0.064 m/s². The trim biases parking and reverse travel.
- Moving the existing 5.35 kg of cells forward by 25 mm gives the same first moment for cruise. A 1° ascent needs 59 mm. The crescent packs are fixed to posts, bonded and wired in crowded bays (`cad/body.py`). A moving pack requires mechanical redesign.

## Calculation

Let x and z be the whole-robot CG in world axes relative to the axle, positive forward and upward. For uphill angle h write zₙ = z cos h − x sin h. Angular momentum about the ground contact line gives

    a = g (x − R sin h − b cos h) / (R + zₙ + J/(M R))

Here R = 0.295 m, J = 0.4843052 kg m² for the two wheels, and b = 0.00382 m is the saturated forward rolling resistance lever from the wheel geoms. Reverse the sign of b for reverse travel. Static friction at rest differs. Internal motor losses affect required torque. Relative joint armature cancels in the whole-body moment equation, verified against MuJoCo's mass matrix. At 0.5 and 2 m/s the wheels turn at 16.2 and 64.7 rpm, requiring about 1.70 and 1.80 N m each for level cruise in this model. Speed alone gives no safe limit. The calculation excludes turning, shocks, slip and control delays. Rolling resistance and CG need measurement.

## Short simulation check

Four 5 s runs started already rolling, with constant wheel torque and arm position control. At initial speeds 0.5 and 2 m/s, peak absolute pitch was 0.30° and 0.47° with the open cruise split, and 0.59° and 0.43° with folded arms and drawer trim. Speed drift reached 0.104 m/s. A speed regulator and tests of launch, transitions and stops are still needed to qualify these postures.

Reproduce from the repository root with `.venv/bin/python -B ../scratch/attitude/envelope.py ../scratch/phase3/mass_properties.json`. The workspace evidence is `../scratch/attitude/envelope.log`. Mass table SHA-256 begins `5698285755351ff1`.
