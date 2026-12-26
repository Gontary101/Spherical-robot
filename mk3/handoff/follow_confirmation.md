# Confirming a guide after an interruption

Use these experimental switches independently on fresh runs. All are off by default. See [association](follow_association.md) for the survey requirement, visibility request and continuity across successful stops. Keep the scene fixed when comparing controllers.

```sh
python mk3/autonomy/play.py follow_me --seed 0 --follow-policy confirmed --continuous-follow --cooperative-guide --actor-clearance --out /tmp/confirmed.json
python mk3/autonomy/play.py follow_me --seed 0 --follow-policy confirmed --continuous-follow --cooperative-guide --actor-clearance --full --out /tmp/confirmed-full.json
python -m pytest -q mk3/autonomy/test_follow_confirmation.py mk3/autonomy/test_ride_feedback.py mk3/autonomy/test_cooperative_guide.py mk3/autonomy/test_continuous_follow.py
```

## Controller

The current confirmed policy rejects a returning identifier after the 1.2 s search threshold. A new identifier near a stationary guide's last location also needs more evidence than proximity after that threshold. Motion-based hypotheses for a previously moving guide retain their existing checks. This may leave the robot waiting through a genuine return. Collision avoidance keeps the tracks. In an earlier full development run with an occupied-corner detour, a passer-by inherited the guide's old tracker ID after 18.1 s without a confirmation. Requiring two consecutive centres on return had been insufficient.

[`confirmed`](../autonomy/follow_confirmation.py) extends `visible`. A gap of at least 150 ms between measurements of the same identifier at a 10 Hz scan rate requires a second fresh centre on the following scan. The allowed displacement in metres is 2 Δt + 3 √2 × 0.05, with Δt in seconds. This allows rapid walking and independent 5 cm range errors as a design assumption. Systematic centroid error and two similar people remain risks. A prediction never refreshes the sighting clock. Delaying a return can cost one genuine observation.

A separate hypothesis handles someone stopping long enough to drop out of the moving tracks and walking again. A new measured track may qualify if the old identifier is absent and the new one starts within 60 cm of the last sighting, ahead and less than 40 cm off axis. It must move at least 50 cm, at a comparable speed and in the previous direction. The test needs at least five hits and 0.4 to 1.2 s of motion evidence. A contradictory survey, a previously excluded identifier, competing tracks near the stop or a second nearby body can veto it.

During the gap, the controller retains compact vertical clusters from calibrated LiDAR in the odometry frame. It needs at least ten such observations over at least one second near the inferred stop, support on at least 60% of the intervening scan opportunities, and further support while the new track is moving. A cluster left behind after departure can veto the match. Clusters alone never extend the loss timer. This is a geometric test on simulated range data. Poles and partially occluded passers can resemble a standing person. Real camera association, calibration, localization drift, map changes and human shape variation still need independent validation.

## Scene

`--cooperative-guide` includes the guide's separate furniture survey. The guide starts 1.8 m from the axle on the side of the first destination. When walking away at range d, it limits speed to max(0, (3.32 − d) / 0.8) m/s. Beyond 2.6 m it waits if the next step would leave a clear line around a corner. These are existing actor rules from the development trials below. The robot sees no guide identifier, actor route, pause flag or private furniture map. The scene log reports the starting position, waiting time and pacing time. These last two can overlap. `--actor-clearance` separately selects [the alternative traffic](actor_clearance.md). A cooperative run cannot establish performance behind an arbitrary walker.

## Optional KinSim feedback

`--kin-ride-limits` reports the latest same-direction low-level ride speed bound in the following sensor packet. KinSim bypasses the full physics ride estimator. Without this correction, a command near 0.49 m/s and actual motion near 0.13 m/s on a rough ramp can be mistaken for an obstruction even though the low level limited speed. The experimental report only tightens a declared limit and expires with the next motion interval. No full-physics run uses this switch.

The existing stalled-wheel detector counts only requests above 0.15 m/s after limits. A true stall when the cap is lower still falls outside that detector. The tests include this limitation. The independent proximity gates and timeout remain in effect. Use paired trials and monitor real contacts.

In one paired 32 s development window from a common state at 40 s, the corrected reporting removed the apparent stall at 53.4 s and gave 320 fresh observations instead of 269. A separate complete feedback trial with the original association before same-ID delay failed after the third stop. The last fresh guide measurement came at 121.0 s and the mission lost the guide at 146.1 s. Minimum projected air to a passer was 10.95 cm at the rear arm. The reporting change alone does not solve the campus task.

## Development evidence

A paired KinSim restart at 120 s isolated the pause hypothesis in an earlier scene on campus f14735758857, seed 0. The baseline and candidate agreed through 128.0 s. The first association changed at 128.1 s, the first command at 128.2 s and the first pose at 128.3 s. The longest gap fell from 15.3 to 7.2 s. The official right fraction rose from 0.881 to 0.949. One ambiguous observation remained and minimum air in the complete run was only 11.48 cm. This result is specific to the earlier scene.

The following three KinSim trials used the same cooperative scene, campus fingerprint `f14735758857`, seed 0, continuous order and alternative traffic. The ride feedback switch was off. The experimental harness used an earlier visibility implementation and counted current observations at 10 Hz. Its assessment aligns the measured centre at the simulated robot pose and asks for exactly one person within 50 cm. Play uses its own registration, a 70 cm distance and a timing window. The scores are different.

| Trial | Stops reached | Fresh scans | Ambiguous fresh scans | Longest gap including startup | Play right | Minimum projected gap on scans |
| --- | --- | --- | --- | --- | --- | --- |
| First, before same-ID delay | 4/4 | 1472/1519 | 0 | 3.5 s | 0.999 | 19.30 cm |
| Repeat with passive substep sampling | 4/4 | 1314/1547 | 1 | 19.5 s | 0.859 | 19.90 cm |
| Same-ID delay | 4/4 | 1471/1519 | 0 | 3.5 s | 0.998 | 19.34 cm |

The first and third trials have identical commands through 143.1 s. The third delayed a correct return by one scan at 143.1 s. In the second trial a lone return at 135.1 s was 80 cm from the guide and the last usable track never resumed. Applying the new rule to the saved observations would reject that return. The second trajectory had already diverged numerically. These trials cannot attribute the full improvement to the delay or establish repeatability.

On the delayed run all four arrivals had a fresh sighting. The mean axle distance after 8 s was 2.864 m. The guide paused at corners for 27.71 s and had a speed restriction for 116.43 s. There were no reported contacts, yet the minimum projected gap to another person at KinSim substeps was only 19.33 cm. On 214 scans the gap was below 80 cm. This falls short of that margin in the [synthetic benchmark](follow_safe.md).

A separate local replay of the last leg tested breaking cost ties by predicted passer clearance. Over the common 100 to 148 s interval the smallest sampled substep gap changed from 19.33 to 19.65 cm. Fresh observations fell from 468 to 391 out of 481 and the last sighting preceded arrival by 9 s. The option was dropped. Play can credit reaching a waypoint after losing sight. Read observation age and proximity along with the arrival score.

None of these trials certifies a film take, the safety of a crosswalk or physical loads. A complete MuJoCo replay needs refined contacts, force limits, arm and wheel proximity and a separate recording audit.
