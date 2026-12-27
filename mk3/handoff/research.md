# What can the robot infer before acting?

These are diagnostic calculations for the [pre-render review](pre_render.md). The three study archives in the review bundle contain scripts, test inputs, units and results. The only navigation changes in this round are the calibration gate and the guide observation clock. The historical controller, release criteria, route recording and stair proof are unchanged.

## LiDAR mounting and map repeatability

A small rotation of a point x relative to optical centre c changes its world height by e_zᵀ R (δθ × (x − c)) to first order. Differencing the height of the same patch at two headings cancels its unknown elevation. Projecting the rows off the constant column also removes a relative height offset. Fit the two tilt components with those rows and inspect the smaller singular value divided by √n. A stationary sensor has essentially no leverage here. In this example the weaker direction goes from 0.000072 m/rad to 1.899 m/rad during a turn. A level floor alone does not determine yaw.

The mapping study fits a tilt on overlapping patches during 4.4–6.4 s of the simulated round. At 10 cm per cell it finds +0.4420° and +0.2589°. Over 6.5–14.5 s, the 95th percentile of absolute relative height error on held-out cells changes from 35.71 to 22.09 mm on 44,757 point pairs. Reversing the cell split gives 36.17 and 22.28 mm. Over 12.5–14.5 s alone the improvement shrinks to 27.98 versus 27.46 mm. Fitting the slopes again at each scan gives 13.81 mm over the longer test window, using the training part of each new scan. This assumes continued visibility of the reference. Repeated points from a cell are correlated. The study uses simulated attitude and recorded visualization layers on the starting patch. It establishes local repeatability only.

The optional [shared-sweep experiment](../slam/SWEEPS.md) feeds both branches the same timed returns and perturbation. Its paired projection isolates mounting error from overall map error. With a fixed mounting and points within 3 m, the vertical P95 fell from 21.77 mm to 1.16 mm. After a sudden +1° pitch change it rose from 35.31 mm to 40.52 mm if the old estimate was still used. The conflict monitor stops seven development trials with 0.5° to 1° tilt changes after calibration. It missed a −0.35° roll change and a +1° yaw change. Release timing, small changes, independent yaw observability and safe recovery after an alert remain open. No film trajectory uses this experiment.

## People, predictions and identity

An unobserved constant-velocity track is a prediction conditional on earlier data. Treating every prediction as a fresh observation resets the loss timer by construction. In the experimental `Mission.follow(observations_only=True)` the age in column 8 of `Tracker.people()` must now be zero to acquire, confirm or reassign a guide. The tracker assigns the same clock value to a current hit and its current scan. A coasted ID stays in collision avoidance. Once the existing loss timeout expires, a stationary guide hidden from view causes the navigation goal to be cleared. A moving guide can still trigger the existing search. Clearing a goal affects later planning ticks. Braking distance must be checked separately.

The tracking study compares 37 cases per version without driving. Across 12 paired occlusions, improper renewals at ages of at least one second fall from 600 to zero for LiDAR and from 72 to zero with recognition. The 12 unobstructed controls retain all 480 correct final decisions. In the occluded pairs, the final 480 decisions still select the same side, including with high recognition confidence. The `unsure` branch in the recognition experiment deliberately permits slow approach. The clock fix alone does not resolve identity.

In the long single-person occlusion the LiDAR variant gives up at 28.9 s. The old policy recovers 24 of 40 final decisions after a long stale pursuit. In the separate driving surrogate the original and revised versions both fail all three `follow turn cross` checks. Final distance in the corridor grows from 5.47 to 7.82 m. In the head-on turn the minimum clearance remains 0.49 m. In the crossing the minimum falls from 1.19 to 0.73 m against a target of 0.80 m. **Keep the observation-only policy opt-in.** Revision 0b2928b was the isolated experiment with the gate on. The default retains the historical behaviour and its observation-age error pending a controller that can safely handle the earlier loss of a target. The study does not justify deploying either controller.

For two indistinguishable people hidden while they exchange places or stay put, the two observation histories can be identical. Equal priors then imply a minimum error of 1/2 for any forced binary selection, independently of the tracker. Confidence thresholds cannot supply the missing information. Evaluate a third action, abstention, using separate wrong-guide rate, coverage, time to reacquire and distance travelled while uncertain. A low marker could add information, subject to visibility, reflectivity and permission from the guide. It has not been tested.

## Stairs and the instant of rear release

Use the [C6 simulation](stairs.md) and its archived seeds. In the sagittal section on an interior uniform step, let h and d denote rise and going, ρ = 294.5 mm the compressed wheel radius, r = 9 mm the nosing radius, B = ρ + r and a the angle from the vertical. Relative to the riser and upper tread, the axle is at (r − B sin a, B cos a − r). With a 40 mm rear tip on the lower tread, even zero edge buffer and unrestricted body pitch require

    (d + 40 + r − B sin a)² + (B cos a − r + 2h − 40)² ≤ (185 + 400)²    [mm²].

On the 128.6 × 320 mm flight, even the latest feasible release leaves the wheel contact at least 68.74 mm ahead of the axle. A bound on forward centre-of-mass offset over the historical C6 parameter box is 63.88 mm. Gravity therefore raises the nose about that contact. With friction ≤ 0.85, a front support on the next tread contributes at least [d − 0.85(h + r)] times its upward force in the same direction. Internal torques cannot cancel the net external moment. This excludes a static hold just after release with those point contacts. Deformation, a support couple, another contact or a changed geometry requires a new calculation.

A useful control problem is to compute the set of states that can still stop while braced and the set with a feasible dynamic transfer to the next tread. Propagate uncertainty in measured speed, pitch, tread geometry and motor torque. Authorize release only from states with a verified transfer and allow refusal while still braced. The distinction matters because a warning evaluated after the command cannot save an infeasible transfer.

On replay of seed 33286 the measured release speed was 0.506 m/s and the simulated speed 0.469 m/s. At retreat the axle was still 34.05 mm short of the riser. The previously quoted positive distance combined odometry and a ground-truth riser. The five known problematic releases on the small flight are detected 5/5 on the first decimated log sample by the retrospective pitch/rate and speed rule, 4/5 at the command, 2/5 at 50 ms lead and 0/5 at 100 ms lead. This is a timing counterexample from selected failures. No new blind qualification has run.

## Small regression checks

Run from the root with the simulation and CAD environments installed.

```sh
python -m pytest -q mk3/autonomy/test_mount_gate.py mk3/autonomy/test_follow_age.py
python mk3/autonomy/test_mission.py follow turn cross
python -m pytest -q mk3/cad/test_clearance_copy.py
```

The mission script prints its own verdict for each scenario. Check the printed metrics even on process exit zero.

## A costly detour at the market

The recorded step from the market to the west end of the lane (step 18) took 412.7 s and 187.1 m. The nominal empty-survey route from `Play.way` between the two waypoints is 13.929 m (straight chord 13.800 m). These two lengths have different information sets. In the mission a barrier actually appears across the lane, and the simulator removes it once the robot takes another route or after 40 s. A planner away from the lane cannot infer its disappearance from an elapsed timer alone. Do not feed the event script to navigation.

A decision to study is whether to stay where the obstruction can be safely observed. Under the restricted hypothesis of an exogenous clearing time U observable from a stationary safe position, put S(t) = P(U > t | current data). Let d be remaining time via the open lane and D the detour time, both fixed forecasts at that position. Waiting at most τ, then committing to the detour if still blocked, costs in expectation

    J(τ) = ∫₀^τ S(t) dt + d + S(τ) (D − d).

This follows by splitting the travel cost on U ≤ τ and adding E[min(U,τ)]. For a differentiable survival curve the marginal cost is S(τ) [1 − h(τ)(D − d)] with h = −S′/S. Search endpoints and all candidate minima, including jumps. A local derivative alone need not give the optimum. In the limiting case of a permanent barrier J = τ + D. Under an exponential residual lifetime the two endpoint choices have costs D and d + E[U]. This supplies falsifiable tests for a planner.

The current scenario explicitly couples the barrier to robot motion. It violates the exogenous model once the robot moves. A proper experiment must separate spontaneous departures from those caused by yielding, treat loss of visibility as censored data, and compare safe waiting, re-observation and immediate rerouting on the same held-out missions. Track delays, effort, human clearances and abandonment. The current trace cannot establish the time a waiting policy would have saved.
