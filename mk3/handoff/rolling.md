# Straight two-wheel run and braking

**Closed course, level asphalt, no payload.** The guided campus take starts at rest with the mast up. The leg tips carry load before the lift. The robot drives and stops on its two main tyres alone. The bench reserves a known clear strip from (−1.05, −45.5) towards increasing y in the static campus. It has no obstacle avoidance, traffic, people or unknown edges. Never use these speeds on an unsurveyed route.

## Reproduce

Use the repository Python environment and run the following from the root with a fresh output directory. The reference run used Python 3.13.5, MuJoCo 4.2.0, NumPy 2.5.3 and SciPy 1.18.1. The last geometry checks need the matching guided `robot.glb` and `robot.json` in `mk3/out` or the directory named by `ROBOT`. The joint check also needs python-fcl.

```sh
unset GYRA_MK3_MASSES
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMBA_NUM_THREADS=1
p=mk3/bench/rolling
python "$p/tests.py" -v
python -u "$p/take.py" run --seed 1
python -u "$p/audit.py" run
python -u "$p/clearance.py" run
python -u "$p/framing.py" run
python -u "$p/sensitivity.py" variants
FILM_OUT=run/film python -u mk3/demo/film/joints.py run/rolling.json
```

The nominal run uses `campus.robot`, 35.5804 kg from the guided model at `30a80e1`, the standard tyre law 2.4 best, effective drive tyre friction 0.9 and a 2 ms integration step. All physical objects in `campus.geoms()` are present. The campus solids fingerprint is `c4d776f242a5`. The friction of the asphalt geom is 0.8. The tyre's higher priority sets the contact coefficient.

The dedicated controller uses a separate design model for its free-rolling gains. For each tick it sees only the delayed inertial vertical, angular rates, accelerometer and encoders. It discards the synthetic localization fix and absolute heading. The initial local heading is zero. Gyro integration supplies subsequent headings. The existing estimator serves the supported phase. WBC lifts both arms over two seconds with the ordering guard. At 4 s the existing FreeRoll regulator takes over. Its speed feedback uses relative wheel speed and pitch rate. The reference starts at 5 s with 0.08 m/s² acceleration, a 2 m/s plateau from 32 to 35 s and 0.28 m/s² deceleration. Acceleration changes over two seconds at each end. The final reference is stationary with both arms raised.

## Nominal evidence

| Quantity | Observed |
| --- | --- |
| First speed of 1.95 m/s | 30.362 s from the start, 25.362 s from the command |
| Cruise minimum, mean, maximum | 1.9951, 2.0054, 2.0207 m/s |
| Maximum absolute pitch and roll over 52 s | 0.840° and 0.084° |
| Path length and maximum lateral drift | 42.498 m and 88.9 mm |
| Speed at brake command, furthest excursion from there | 1.9954 m/s and 9.307 m |
| Integrated forward and reverse travel after brake | 9.325 m and 93 mm |
| Continuously below 0.02 m/s | From 48.292 s, 13.292 s after brake |
| Final second | At most 0.0093 m/s, pitch within 0.451° |
| Last tip load and two-wheel check | Last nonzero normal at 1.022 s, then both tyres loaded on all 24,000 free-control steps |
| Left and right tyre normals during free control | 116–246 N and 111–241 N, lighter side at least 39.78% |
| Maximum tangential to normal ratio per wheel | 0.071, based on the resultant at each tyre |
| Peak 100 Hz left and right wheel load, entire run | 434.90 and 431.98 N during settling, no overloads |
| Closest simulated free tip, minimum joint angle | 295.23 mm, 1.315 rad against the 1.15 rad mast guard |
| Rigid CAD floor clearance while balancing | 268.0 mm at the arms, 62.77 mm at the central body |
| Minimum fore-aft separation from the mast | 98.99 mm over all balancing samples |
| Electrical drive energy | 586.67 J or 0.163 Wh, including 48.21 J copper loss |
| Peak drive power, C7 two-pack model | 39.73 W, 0.826 A peak, 47.946 V minimum |

The energy integral adds positive shaft work and copper loss. Negative shaft work of 8.94 J has no regeneration credit. Computers, mast, sensors, power electronics and other consumers are outside this model. C7's original voltage and current law at the same shaft speeds gave exactly the same four output torques at all 26,000 steps. No motor clipped. The observed RMS speed error was 2.45 mm/s and maximum pitch estimation error 0.306°. Sensor delay of 5 ms becomes 6 ms on the sample grid. Replay on a shared logical CPU took 0.13 ms median and 4.64 ms at the 99th percentile per control tick. Hardware deadlines remain unverified.

## Evidence layout

The unmodified Recorder file is `rolling.json`, with 3,121 samples at 60 Hz. `raw.npz` holds 26,000 rows. The loop records packets, estimates and commands before comparing any output. The scoring history is separate from controller inputs. `checksums.json` binds both files. `candidate/` contains the exact control, specification and simulation sources for separate release review.

| Array | Columns in order |
| --- | --- |
| imu | Sensor timestamp, measured vertical in body axes, gyro xyz, acceleration xyz, wheel rates L/R, front/rear arm positions and rates, mast |
| observed | Estimated speed, pitch, roll, yaw rate, swing, pitch rate, integrated heading |
| reference | Forward speed, acceleration, yaw rate |
| command, applied, post_speed | Four values in left wheel, right wheel, front arm, rear arm order |
| position, velocity | Pre-step base xyz and quaternion wxyz or linear and body-angular rates, then four motor angles or rates |
| force | Left, right, front, front inner, rear, rear inner. World xyz resultant and summed normal in N |
| tip_gap | Height above asphalt of each of the four rollers less its model radius |
| checks | Cumulative electrical joules, arm interference, bound on loose-object displacement, mast height |
| boxes, names | Initial collision bounds and corresponding object names, excluding asphalt and robot |

The audit regenerates commands, estimates and references from the 17-field packet stream with exact equality. It checks all motion and contact samples, reconstructs energy and loaded battery limits, compares compiled inertias and source hashes, and applies the film's trajectory, load, edge and claim tests. Geometric checks use the guided GLB with SHA-256 `a4467415e009dd582fcfd89079451c39b436850da741e1f99893b5dc9be7b6f2`. Full-rate support functions include measured roll and pitch. Bounding the spinning tip meshes at any angle gives an overall 626.64 mm radius. The 630 mm screening radius leaves 369 mm to the nearest reserved lane boundary after a conservative allowance for loose objects.

## Proposed film insertion

`shot.json` describes a 16 s closed-course demonstration at 24 fps. The first frame at 33.5 s reads 2.005 m/s. Brake begins at zero-based frame 36. The last twelve frames stay below 0.02 m/s. A 15 s cut ended during residual motion and exceeded that limit. The longer shot preserves the full stop. The camera travels beside the robot and turns from slightly ahead to slightly behind it as speed falls. The proposed overlay uses measured speed. Avoid describing the manoeuvre as emergency braking or autonomous street travel.

The bench supplies `film/baked.json`, `film/cameras.csv` and `film/exposures.csv` for assembly review. Each exposure is checked at opening, centre and close against CAD silhouettes. At all 1,152 sampled camera instants, the outer robot silhouette clears every frame edge by at least 178 px, with at least 115 px of projected separation between each tip and both tyre silhouettes. The box enclosing the viewing path and the robot clears the nearest modeled obstacle by 2.05 m. Dressing, camera visibility in the Blender scene and self-collision between samples still need independent checks. No shared film or scene file is edited. Final use needs a separately approved release of the candidate, frozen CAD, matching campus, the joint tests, loose-leaf and full camera verification. The current `filmspec.fit` still reports missing frozen CAD.

## Steady limits

The additional sensitivity script isolates the same asphalt box for separate diagnostic runs. For each end of the allowed arm split it computes the pitch-axis moment after eliminating the drive torque as in [the free-roll derivation](free_roll.md). With saturated rolling resistance and zero pitch, steady forward travel in this attitude family admits approximately −0.3563 to +0.1223 m/s². At the requested acceleration, only 0.486 N m remains at the positive split limit. An extra opposing force at axle height of 1.65 N exhausts that idealized reserve. The braking side has 0.876 N m or 2.97 N. These figures assume level ground and fixed shape. Arm accelerations, grades and mass-position errors all change the available moment.
