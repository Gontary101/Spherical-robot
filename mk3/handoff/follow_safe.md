# Leaving room at the search waypoint

The [earlier observation-clock study](research.md) found a regression in the `cross` drive. The robot loses its guide at 4.6 s, reaches its search waypoint around 23.1 s and waits there. Another pedestrian comes back along the side of the robot. At 29.7 s, when the search times out, the clearance is still falling. It has reached 0.73 m. In `Autonomy._behave`, reaching a goal returns a hold command before running the local trajectory planner. Making the planner price nearby people more heavily cannot by itself move a parked robot out of their way.

[follow_safe.py](../autonomy/follow_safe.py) contains two simulation experiments. Neither changes `Mission` or any default. Both need an explicit request for `follow(observations_only=True)`. The original navigation command, terrain checks, stationary-guide stop and loss timers remain in force. A waypoint requested after a scan affects the following planning ticks.

## Where to wait

`GuardedMission` uses each confirmed person's last 0.8 s of measured positions. At least five hits spanning half a second and a secant speed above 0.35 m/s are required. For current robot position r, pedestrian position x and velocity v, put

    τ = (r − x) · v / ‖v‖².

If τ is positive and the distance from r to x + min(τ, 3 s) v is less than KEEP (1.75 m), the present waiting place lies in the walker's predicted path. Select the smallest τ. For a unit normal n to v and lateral offset b = (r − x) · n, request

    g = r + (sign(b) (KEEP + 0.20 m) − b) n.

This is the nearest point outside a strip around the walking line. The tie at zero uses the left normal to v. The extra 0.20 m covers the arrival tolerance. Keep the same side and waypoint until 0.6 s past the predicted closest approach. Continue waiting while the walker was seen within the last 0.8 s and remains within KEEP of the predicted crossing point x + τ v. Releasing on time alone gave only 0.63 m on the return leg of `turn`.

This model predicts a conflict at the current position. It does not certify the motion to the new waypoint, choose among simultaneous conflicts while committed, verify that the nearer side is reachable or account for abrupt changes of speed. A missed track can end the wait, a stopped person can prolong it indefinitely and odometry errors can shift the strip. The ordinary planner still decides how to drive.

## A separate test of identity

`CornerMission` adds a fallback when the ordinary reassignment rule yields no match after a loss of 3 to 8 s. If the guide was last seen at x moving at v, and a new track began at z moving at u, fit one turn and an unknown pause by solving

    [v u] [a b]ᵀ = z − x,     a ≥ 0, b ≥ 0, a + b ≤ time from last hit to birth.

The residual time is the pause. The magnitude of the sine of the turn angle must exceed 0.5. The old speed must be at least 0.35 m/s, and the ratio of new to old speed between 2/3 and 3/2. Estimate u from at least six hits with a span of 0.6 s or more and at least 0.5 m displacement. Require all previously excluded IDs to be freshly accounted for and exactly one other fresh candidate. Only a current hit can renew the guide clock.

This is a kinematic compatibility check. Someone else starting from the same point after the real guide leaves would pass it too. Existing same-ID swaps are also unaddressed. The model cannot resolve indistinguishable histories. The crossing test contains just one other walker. Use separate wrong-guide and coverage measurements before considering any wider use.

## Seed 5 diagnostic drives

These are development runs on the same simulated paths that exposed the failure. No independent qualification or physical test has been done. The first four runs isolate the waiting rule with the observation clock fixed in both conditions. Distances are in metres. The mean here covers **the entire active mission**, including the initial turn.

| Drive | Waiting rule | Least air | Seconds under 0.80 m | Mean distance | End distance |
| --- | --- | ---: | ---: | ---: | ---: |
| cross | Original (`age`) | 0.73 | 0.2 | 5.69 | 6.69 |
| cross | Projected (`pass`) | 0.89 | 0.0 | 5.63 | 6.05 |
| turn | Original (`age`) | 0.49 | 3.3 | 3.10 | 2.02 |
| turn | Projected (`pass`) | 0.98 | 0.0 | 3.55 | 2.60 |

On `cross`, the new waypoint is requested around 25.8 s. The robot stops near (0.82, −0.22) m. Air at the 29.7 s timeout grows to 1.45 m. The closest pass now occurs earlier, at 18.1 s. Both policies lose the guide. On `turn`, making room increases the following distance. All four runs fail at least one original criterion.

**A timeout censors the closest approach.** On `cross`, compare the same 342 samples at 10 Hz. Continue to feed scans and let the mission idle after giving up. The original observation-only run falls from a minimum of 0.7295 m at abandonment to 0.4697 m over the full horizon. With the passing waypoint the minimum stays at 0.8892 m. Both confirm the guide on 40 measured scans. There are no false renewals.

The combined policy (`corner`) adds the new association test in both scenarios. On `cross` it recovers a fresh track at 10.9 s. The local planner without a skate speed limit gives a final distance of 2.02 m and 1.20 m of minimum air. The 3.40 m mean after 8 s still exceeds the acceptance limit.

## Interaction with the local planner

The 0.35 m/s optional skate limit constrains command sequences before they are scored. A candidate at the outer arm station therefore has |ω| ≤ 0.35 / (0.185 + 0.400) = 0.598 rad/s. Even ignoring the reverse component, a quarter turn at that command limit takes at least π × 0.585 / 0.70 s (about 2.63 s). This bound concerns planned angular commands. Other behaviours, actual velocity, steering while translating and the eventual pedestrian gap require separate checks.

The same combined policy runs in all four trials below. Air is measured over the **entire requested horizon**. The first distance column is the mean after 8 s until task termination. The second is the distance at task termination. Fresh counts are measured guide confirmations over all requested scans, including those after a timeout in the denominator.

| Drive | Skate limit (m/s) | Least air (m) | Mean (m) | End (m) | Fresh / scans |
| --- | ---: | ---: | ---: | ---: | ---: |
| cross | Off | 1.2037 | 3.3989 | 2.0183 | 272 / 342 |
| cross | 0.35 | 0.8680 | 6.1918 | 6.4524 | 40 / 342 |
| turn | Off | 0.9799 | 3.1706 | 2.5976 | 314 / 322 |
| turn | 0.35 | 0.6793 | 3.3779 | 3.2302 | 313 / 322 |

All four runs fail the original distance criterion. They contain zero contacts, false renewals, ambiguous fresh confirmations or wrong fresh confirmations by the proxy below. The lack of wrong confirmations in the limited `cross` run needs context. It never recovers its guide and gives up at 29.7 s with 1.0166 m of air. The 0.35 m/s limit also leaves `turn` below 0.80 m for 2.2 s, with a minimum at 13.8 s. These paired traces show the interaction of motion, visibility and planning. They do not isolate which sensor or association decision caused the loss.

Keep both changes experimental. A next test should price the time needed to reach either side under the actual candidate speed limits. Compare both against a stop on identical held-out passages with reversals, occlusions, walls and competing tracks. A disappearing pedestrian can still be in the way.

## Relation to prior work

[Fiorini and Shiller (1998)](https://doi.org/10.1177/027836499801700706) select commands in velocity space using relative motion. Here the closest-approach test asks whether **zero robot velocity** is in the finite-horizon velocity obstacle for the KEEP disc. Projection chooses a spatial waypoint, so the existing robot planner retains control of acceleration and ground constraints. The simulated gains must be checked independently.

[Reid (1979)](https://doi.org/10.1109/TAC.1979.1102177) provides a reference for maintaining multiple association hypotheses. The single-turn fit above tests one candidate and commits immediately. A stronger experiment would keep both “guide turned” and “new pedestrian” alive, score future innovations and permit abstention. Neither citation validates these parameters or this robot.

## Reproduction

Run from the root with the simulation environment active.

```sh
python -m pytest -q mk3/autonomy/test_follow_age.py mk3/autonomy/test_follow_safe.py
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python mk3/autonomy/follow_safe_bench.py --cases cross turn --policies age pass corner --seeds 5
python mk3/autonomy/follow_safe_bench.py --cases cross turn --policies corner --seeds 5 --skate-speed 0.35
```

The [benchmark](../autonomy/follow_safe_bench.py) reuses the paths and timing of [test_mission.py](../autonomy/test_mission.py). `history` is the historical default, `age` the observation-only switch, `pass` the passing waypoint and `corner` both changes. Supply multiple seeds for paired sensor-noise tests. The optional `--skate-speed` applies a local planner limit to this trial alone. The default simulator is KinSim. Use `--full` for the separate MuJoCo experiment.

The script emits one JSON record per run. It scores air to the nearest pedestrian at 10 Hz using the ball and all arm discs. It also measures axle distance to the intended guide. As in the original fixture, a pass requires no contact, minimum air ≥ 0.80 m, mean distance after 8 s < 3 m and final distance < 3 m. The mission's own “done” message only means the requested time elapsed. `air_through_T_m` includes the idle interval following an early failure. A fresh confirmation counts as wrong when the estimated centre, aligned at the robot pose, lies within 0.5 m of exactly one walker and that walker is the bystander. Multiple or zero nearby centres count as ambiguous. This is a geometric proxy on simulated scans. The samples share history.
