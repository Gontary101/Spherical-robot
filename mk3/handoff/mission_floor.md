# Tracking on a surveyed synthetic floor

[mission_floor.py](../autonomy/mission_floor.py) separates a speed-envelope issue from a passing and tracking issue. Both engines use the existing fixtures in [test_mission.py](../autonomy/test_mission.py). The world seed selects the sensor perturbations. The path, pedestrian schedule, 50 ms command delay, startup, test hooks, task duration, contacts and acceptance functions stay in place.

## Scope of the floor information

On unverified ground the ordinary forward limit is 0.5 m/s. The provisional-localization test requires exceeding 0.7 m/s **after** confirmation. Merely confirming the pose cannot establish the absence of small steps ahead.

The alternative here is an explicit test-fixture contract. Before starting a surveyed run, the generator must supply the synthetic level mission plane with no height field or steps and only vertical wall boxes spanning the floor to at least 0.75 m. This check is specific to the generator. An arbitrary imported world would require a separate survey and validation process. The only terrain information supplied to control by this experiment is the flat-floor authorization. The controller receives no pedestrian truth, wall geometry, future waypoints or simulator pose.

At each scan on that plane, authorize the existing `LowLevel.smooth` mode and give the local planner the same 2.0 m/s forward ceiling only once startup has completed, localization is confirmed (`sure is True`) and no sensor is flagged deaf. Otherwise request ordinary ground limits again. This profile also selects the low level's **20 mm** known-floor noise threshold in place of **12 mm**. The smooth flag ages out in the low level. The benchmark does not change the reverse cap, planner gates, global field costs, or the logic for missing sensors, people and edges. A nominally flat-looking scan in the field provides no such authorization. The authorization expires in 0.3 s of low-level updates. MuJoCo runs the low level at 500 Hz. In KinSim the age advances in `allowed`, which is skipped while stopped. The harness therefore writes authorization on **every** scan including a negative response when a condition fails. The local ceiling is also set on each scan. This assumes synchronous execution, separate from a real transmission watchdog.

KinSim prescribes wheel motion with limited acceleration and gives no evidence about slip or structural loads. The optional full simulation uses the existing robot, ground friction, torque limits, slip estimation and contact model. Add `--loads` to apply the independent `play.Loads` checks, including the 15 Hz filtered front/rear lateral limits of 80/90 N. This synthetic mission is unrelated to the film's `round` recordings. Those shots use the campus and ordinary navigation tasks. The separate `follow_me` mission has no planned shot.

## Which waypoint to request

See [follow_safe.md](follow_safe.md) for the observation clock, corner association and committed passing side. The `projected` policy uses these same hypotheses throughout. For a fresh hit at x and robot position r, let e be the unit vector from x to r. If a distinct walker is passing or no passage is active, project the nominal goal g onto the near side of the tangent at the following radius

    g' = g + max(0, KEEP − (g − x) · e) e.

This avoids relying on the guide continuing to move through a half-second lead when their smoothed velocity has yet to reflect a stop. During a crossing with a different walker, let b be the committed waypoint and n the unit normal from the predicted crossing to b. Use

    g'' = g' − min(0, (g' − b) · n) n.

This retains progress parallel to the walking line. With no fresh guide or with the guide coming towards the robot, use b alone for an active passage. Release a deliberate wait at a reached waypoint with a fresh progress window, so the escape logic counts attempts to reach the next objective. A stop still takes precedence. Goals go through the ordinary tracking deadband and affect later commands.

These sequential projections suggest destinations. The second can undo the first for conflicting directions. Neither establishes that the path is clear or that a pedestrian will continue on that line. Occlusion, simultaneous conflicts, inability to move sideways quickly and mistaken identities remain risks.

## Checking a parked goal again

An early MuJoCo replay of `turn` stopped at a waypoint selected around 8.7 s. On the first pass at 13.7 s, the guide was measured about 0.24 m closer to that waypoint than the initial secant predicted. On the return at 17.8 s, this discrepancy reached 0.31 m. The robot's speed was below 1 mm/s. Its yaw was about 111° and measured air fell to **0.783 m**. Faster braking alone cannot solve the conflict once parked.

For a fresh hit of the guide who is the subject of the committed passage, `revalidated` revisits the margin. Keep the same side and normal n. For the most recent three measured centres xᵢ in the existing 0.8 s window, update

    b ← b + n max(0, KEEP + 0.20 m − medianᵢ (b − xᵢ) · n).

Two observations must support an outward move. Repeating the same observation set cannot accumulate displacement. A single bystander track, a prediction or a change to the incoming command cannot trigger this update. As before, only the ordinary planners and command gates can move the robot.

On the first KinSim replay, movement of that goal after the robot had waited there since 14.5 s triggered a false no-progress escape at 19.8 s. The mean guide distance became 3.060 m. The experiment now clears the progress history when a passing goal has actually reached the navigation state `arrived`. This preserves ordinary no-progress detection while moving. On seed 5 the corrected replay gave 1.153 m minimum air including substeps, 2.752 m mean and 2.039 m final distance.

## Development checks

A fixed passing goal on the surveyed crossing left 1.02 m of air but lost time waiting and missed the mean-distance requirement at 3.25 m. Retaining progress along the passing line without the stopping projection left just 0.78 m of air after the guide stopped. The following table covers one development seed (5) with both projections, before the parked-goal update and progress fix. Values are KinSim diagnostics only. Each pass still requires the original no-contact criterion.

| Drive | Air including substeps, m | Mean from 8 s, m | End, m | Fresh / scans |
| --- | ---: | ---: | ---: | ---: |
| follow | 1.0127 | 2.5034 | 2.0914 | 272 / 322 |
| turn | 1.0709 | 2.6858 | 1.9994 | 314 / 322 |
| cross | 1.0033 | 2.3886 | 1.8175 | 286 / 342 |

No stale renewal or ambiguous or wrong confirmation was detected by the proxy in these three runs. In `provisional`, maximum measured speed in the provisional window was 0.4998 m/s, the stop and map-discard checks held, and the maximum after restoration was 1.5780 m/s. These diagnostics say nothing about unverified floors, real guide identity or allowable mechanical loads.

## Full simulation of the turnaround

The same final `revalidated` policy and surveyed setting were used on three noise seeds. The checks include the original mission and `play.Loads` criteria. All three passed both. Distances are in metres, lateral forces in newtons.

| Seed | Minimum air including substeps | Mean after 8 s | Final | Front lateral | Rear lateral |
| --- | ---: | ---: | ---: | ---: | ---: |
| 5 | 1.1713 | 2.9879 | 2.0501 | 77 | 7 |
| 6 | 0.9883 | 2.7861 | 2.0020 | 59 | 7 |
| 7 | 1.1055 | 2.8539 | 2.0186 | 58 | 7 |

The 12 mm mean-distance margin on seed 5 is small. This exercise cannot establish real-world robustness. A separate seed 5 trial of all four missions, with the parked-goal update but before the progress fix, passed both the mission and `play.Loads` criteria. It did not exercise the film recorder's 100 Hz checks or the full wheel-force history.

## Reproduction

Run in the simulation environment from the repository root. Ordinary invocations without experiment options retain the original behavior. Specifying a floor, policy or seeds selects the four experimental drives, or name a subset before the options. The experiment defaults are unknown ground, historical policy and seed 5. For this mode trace messages go to stderr and JSON records to stdout. The JSON `passed` field comes from the original mission check. Exit status 1 reports a mission failure or, with `--loads`, a mechanical limit violation listed in `loads.beyond`.

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m pytest -q mk3/autonomy/test_mission_floor.py mk3/autonomy/test_follow_age.py mk3/autonomy/test_follow_safe.py
python mk3/autonomy/test_mission.py --floor unknown --policy history
python mk3/autonomy/test_mission.py --floor surveyed --policy corner
python mk3/autonomy/test_mission.py --floor surveyed --policy projected --seeds 5 6 7
python mk3/autonomy/test_mission.py turn --floor surveyed --policy revalidated --full --loads --seeds 5 6 7
```

`history` uses the ordinary association and observation clock. `corner` uses fresh observations and the fixed passing waypoint. The original follow checks require no contact, at least 0.80 m of air at every scan, mean distance to the intended guide under 3 m from sample 80 onward, and final distance under 3 m. The original trace prints a different mean covering startup too. JSON also reports air including 10 or 20 ms KinSim substeps or 2 ms full simulation steps, and fresh, stale, ambiguous and wrong confirmations by the geometric proxy in [follow_safe.md](follow_safe.md). A timeout shortens the record. The original provisional test checks actual speed in its early and late windows, standstill commands with the map discarded during loss, no contact and completion of the patrol.
