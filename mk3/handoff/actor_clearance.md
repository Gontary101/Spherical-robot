# Café aisle and roadworks on the daily round

**The original recording still contains visible intersections.** A separate offline trial changes the traffic rules for two walkers and the car. It clears the checked obstacles on all 83,220 frames and the specified interpolations between them. The robot, football, other actors, geometry and collision filters are unchanged. The trial is a separate set of numerical tracks. The live mission keeps its original rules by default. The optional `--actor-clearance` mode implements the proposal using current scene positions.

## What was measured

The source is the continuous seed 0 diagnostic from 9ff2d14, 1,387 s at nominal 60 Hz. The trace is read from the compact round JSON, including the recorder's own time column. The original 10 Hz warnings reached 296 mm for a chair and 225 mm for the ball. Rechecking the geometry at the recorder's higher rate finds deeper intersections. These overlaps do not represent physical compression. In `quarterworld.hands_off`, a body moved by the scene does not impart unlimited impulse to loose objects. The robot can still see and contact moving actors.

| Pair | Original worst sampled overlap, mm | First overlap over 2 mm, s | Trial lower bound on gap, mm |
|---|---:|---:|---:|
| Person 3 and chair 10 | 299.52 | 408.268 | 224.20 |
| Person 3 and chair 11 | 296.49 | 409.084 | 702.05 |
| Person 3 and chair 31 | 293.70 | 422.750 | 1,016.75 |
| Person 3 and table 1 | 111.96 | 417.568 | 736.19 |
| Person 3 and ramp wall 3 | 300.00 | 411.334 | 225.57 |
| Person 3 and rail 20 | 261.00 | 411.450 | 291.66 |
| Person 3 and rail 01 | 56.99 | 505.218 | 206.99 |
| Person 2 and rail 01 | 258.00 | 17.150 | 106.19 |
| Car and football | 226.67 | 393.584 | 1,296.47 |

The 505.218 s crossing falls outside the earlier 500 s review. Both walkers also overlap the southern rail post and foot in the original trace. The smallest trial gaps to any fixed projection are 81.93 mm for Person 2 and 183.00 mm for Person 3, both to the foot of rail post 02. The car's smallest fixed gap is 600 mm to a parked vehicle.

## Traffic proposal

The 1.005 m passage between the café furniture and the ramp wall cannot take a 0.480 m walker alongside a 0.637 m robot even before arm clearance. A second conflict occurs at the southern end of the walking route. Sidestepping around other people can put a walker through the railing.

* Keep both walkers' original destinations, initial delays, maximum walking speeds and three-second pauses at each end. Round their intermediate corners with circular arcs of nominal radius 0.95 m, cut back by at most 47% of either adjacent segment. Use arc chords no longer than 4 mm. Advance the signed path coordinate at 50 Hz with a 1.2 m/s² tangential acceleration limit, braking distance at the next state and a return speed target capped at 0.7 m/s.
* Person 3 waits 1.9 m outside the café passage if the robot is in the approach area. If blocked after entering, the walker can retrace the same path. Person 2 similarly waits outside the east corner of the transverse lane. Each requires one clear second. The rectangles and wait distances in `Walker.step` are site-specific design choices. No trigger depends on the time of a recorded collision.
* The shared ends have spatial priority rules. Person 3 enters the southern spur when Person 2 is across the terrace. Person 2 enters its own southern spur when Person 4 is well to the north. These rules use only current positions. Different arrival schedules could require other wait points or lead to a long wait.
* Move the driver's final target 3 m farther from the mouth of the square, from y = −2 to −5 m. Use the existing crossing priority, 6 m/s cruise and braking law. Start on the 20 ms tick containing the recorded first appearance. The vehicle stops at y = −5.00961 m. Peak deceleration is 2.731 m/s². The original ball runs into the stationary car for 136 samples between 393.584 and 395.834 s. The trial leaves a sampled minimum of 1.30087 m.

Persons 2 and 3 complete 49 and 64 one-way traversals. Their peak speeds are 1.15 and 1.20 m/s. The maximum norms of the second position differences divided by the squared time step are 1.461 and 1.520 m/s², including turns. Their minimum mutual clearance is 0.61958 m. Their minimum gaps to the remaining recorded pedestrians are 0.33332 and 2.21999 m. The car remains at least 2.62302 m from the other walkers and 2.83989 m from the robot under disk bounds.

## Geometry and limits

The recorded walker is a 0.24 m radius, 1.74 m tall upright cylinder placed at the recorded ground height. MuJoCo computes signed distances to the listed primitive groups with the eight recorded chair poses. The moving ball centre follows its recorded quaternion and the local offset of 0.11002 m. Its radius is 0.10994 m. Its signed separation from the car uses the finite box with half sizes 0.90, 2.20 and 0.66 m.

The trial checks the horizontal projection of every one of the 2,497 non-ground collision primitives other than the football. It encloses each by the projected corners of an oriented box. These checks use the recorded chair poses and the nominal poses of the remaining scenery, including loose props other than the football. Each complete marked path is checked with a further half-step of travel, 11.5 or 12 mm, to cover straight interpolation between successive actor samples. The car sweeps a rectangle. A positive planar distance bounds three-dimensional clearance for those shapes regardless of vertical motion.

For moving pairs, merge all timestamps of both piecewise-linear centre tracks. Minimise squared relative distance along each segment. For the ball and vehicle, enclose each segment of the relative centre by its coordinate intervals before applying the signed distance to the box. A conservative disk of radius 0.57546 m encloses the planner's robot circles for every yaw. It leaves 1.80679 and 0.58012 m to Persons 2 and 3. Using the recorded yaw and separate planner circles gives 1.85815 and 0.83689 m. The latter calculation deducts the rotation interpolation error bound `|offset| × (change in yaw)² / 8` per chord using the largest angular increment. The barrier and dog ball are checked on their active spans.

These are collision primitives and interpolated positions. They cannot establish clearance for animated limbs, clothing, mirrors, detailed robot solids, motion between unrecorded integration steps, or props that move from the assumed poses. A different traffic pattern affects the robot's sensors and possibly the football after the throw. The trial does not qualify the original footage, fix its load excursions or establish a new mission score. A new closed-loop run and geometry and force checks on its own recording remain necessary.

## Live mission option

Select the option explicitly to change the two walkers' motion and the stopping line before the car comes on stage. Both walkers take their priority decisions from the same snapshot at the start of each actor update. The robot position comes from the current simulator. No track, schedule of recorded incidents or future sensor return is read. The option gives the coordinated roles to Persons 2 and 3 irrespective of their original attention draw. Person 4 retains its normal policy. The existing robot controller and the collision filters and checks remain in place.

The two walkers also check proposed steps against the robot outline and the other actors. A step approaching within 0.70 m of another actor's centre or worsening a negative robot avoidance margin is held. This emergency stop can exceed the normal acceleration limit. The `actor clearance` event logs the activation time, the driver's target and separate emergency hold counts in **actor steps**. A long wait may indicate deadlock. Check the complete simulation for new interactions, including a robot entering a passage from behind and an early return by a walker with priority. The offline measurements above cannot qualify a different closed-loop trajectory.

For a fresh full mission use

```sh
python mk3/autonomy/play.py daily_round --full --actor-clearance --seed 0 --rec /tmp/cafe-round.json --out /tmp/cafe-round-score.json
```

For a local comparison against a trusted existing checkpoint use

```sh
python mk3/autonomy/play.py daily_round --actor-clearance --go-on /workspace/scratch/swarm/mission/ckpt/daily_round_0400.state --until 420 --rec /tmp/cafe-window.json --out /tmp/cafe-window-score.json
```

In Python, call `p.stage.enable_actor_clearance(p.sim.t)` on the loaded Play instance before `p.run(...)`. The mode is part of a newly saved checkpoint. Reapplying the option is idempotent. Activation recognises both orientations of legacy waypoint lists and projects each current walker onto the rounded route. A 1.5 s cubic correction matches the current position and velocity and vanishes with zero derivative on the new route. It pauses during a legacy wait. The correction may leave the marked path, particularly after an earlier sidestep. Recheck clearance and speed while joining.

At 400 s the ball has already crossed the car. A car already present keeps its existing target, here y = −2.00 m. No vehicle is moved backwards and no earlier warnings are cleared. Use a fresh run or a checkpoint before car entry to evaluate the new stopping line. A new recording of a resumed run covers only that interval.

### Short simulation and direct window checks

The following command starts the navigation stack and actors from scratch without using an earlier recording.

```sh
python mk3/autonomy/play.py daily_round --actor-clearance --leg cafe,library_door --until 12 --rec /tmp/cafe-kin.json --out /tmp/cafe-kin-score.json
```

In the 12 s kinematic run the robot covered 3.3 m at a maximum of 0.50 m/s. No contacts, falls or emergency holds were counted. The library door had not been reached. The kinematic simulator omits the physical ball throw and does not compute landing forces. Its 5 Hz robot track cannot support a full-physics clearance check. With the new option disabled, positions and velocities of all 11 actor slots matched dce7010 exactly for 1,500 actor updates each under the two daily round keys for seeds 0 and 1. This comparison used identical synthetic robot inputs in both programs.

For a **full-physics** recording of the café episode, check the positions actually stored for all the actors. The following pair of commands compares an original 400–440 s interval with a recording begun from the 400 s checkpoint. The timestamps of the second recording start near zero. Adjust the first interval if a different stop time is used.

```sh
python mk3/demo/world/actor_clearance_check.py /workspace/GYRA-tournee-diagnostic.json.gz --out /tmp/cafe-original --recorded-window --interval 400 440
python mk3/demo/world/actor_clearance_check.py /tmp/cafe-window.json --out /tmp/cafe-resumed --recorded-window
```

This mode reads the recorded walker, vehicle and ball tracks directly and writes `window-clearance.json`. It never generates a replacement track. It requires the eight pedestrians and the vehicle to be active throughout the window and the chairs to have one stored pose each. It checks all segments of the recorded walker paths with an additional 1 mm allowance against fixed projections. The car uses its recorded swept rectangle with the same allowance. Motion checks use the recorded positions without a rounding allowance. A nonpositive conservative bound triggers review even where the orientation-dependent planner circles give a positive gap. An actual historical overlap requires a signed witness.

### Results from the 400–440 s checkpoint

The local trial `actors_400_440_0.35.json` used the option above and **also** set `p.nav.local.skate_speed = 0.35` before running. The plain CLI example does not set that limit. The earlier reference has 2,400 samples from 400.018 to 440.000 s. The new recorder began a separate frame clock and has 2,401 samples from 0.002 to 40.000 s. The comparison uses extrema within each interval.

The six original negative pairs against chair 10, chair 11, chair 31, table 1, the ramp wall and rail 20 are absent in the new recording. The smallest projected gaps for Persons 2 and 3 are 92.00 and 214.67 mm respectively at the foot of rail post 02. Person 3 stays at least 1.96356 m from chair 10 and 2.31178 m from the robot under the disk bound. After 4.534 s of local time this walker is stationary at (11.509, 0.102) until the window ends. This establishes waiting only. Person 2 briefly exceeds its normal 1.15 m/s walking speed during the join. The recorded maximum is 1.170 m/s at 0.084 s, with 21 samples above the normal speed up to 0.334 s.

The robot travelled 6.8154 m but remained on mission step index 9. Its base moved from (14.966, 2.211) to (15.574, 2.315). The robot still had difficulty progressing through the café after the pedestrian yielded. This interval does not revisit the car–ball event or qualify a complete round.

## Reproduction of the offline trial

From the repository root in the project virtual environment, run

```sh
python mk3/demo/world/actor_clearance_test.py -v
python mk3/demo/world/actor_clearance_check.py /workspace/GYRA-tournee-diagnostic.json.gz --out /tmp/gyra-actors
```

The tests cover both directions with early and late blockage, both priority rules, corner rounding, the driver's crossing policy, a collision between samples and sphere versus box distances. Additional live tests cover opting in, serialising the stage, changing policy during a reversed leg, keeping a parked car in place and stopping defensively. A 28 s interaction test advances all eleven actor slots at 50 Hz. A simple kinematic robot slows for people ahead as it travels west. Person 3 waits outside the passage and continues after the robot leaves. That test uses no recorded positions and does not run the navigation stack.

The second command streams the original compact JSON or its gzip equivalent. It writes `clearance.json` in metres and seconds and a separate `trial.npz` with the 50 Hz clock, walker XY tracks, signed speeds, car XY and traversal counts. The car coordinates are NaN before it enters the scene. The script returns a nonzero status on a nonpositive candidate bound for a checked pair. Historical intersections remain in the report.
