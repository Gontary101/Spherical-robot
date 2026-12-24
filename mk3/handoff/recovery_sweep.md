# Swept arm checks near a drop

`--inspect-recovery-sweep` on [Play](../autonomy/play.py) enables an extra check on prolonged rim recovery. The default remains off. The switch is independent of drop inspection, tracking policy, actor staging and KinSim feedback. A restart can turn it on explicitly. The event log records when it began.

```sh
python mk3/autonomy/play.py follow_me --seed 0 --inspect-recovery-sweep --out /tmp/checked-recovery.json
python -m pytest -q mk3/autonomy/test_rim_sweep.py
```

[The check](../autonomy/rim_sweep.py) reads a moving window of 96 × 96 cells at 5 cm in the robot's odometry frame. It needs a finite fused height, a recorded impact, a return more than 15 cm above the sensed ground and positive net evidence after free rays. Estimated ground alone supplies no obstacle evidence. This filter reads no survey, simulator geometry, actor pose or absolute localization.

A single minimum for the whole robot can hide loss of space at the opposite end. The filter estimates a signed distance field and checks each of the five planning discs independently. Its target for each disc is 2 cm or the initial estimated gap if smaller. A projected overlap may stay level or decrease. The check interpolates each segment so that disc centres travel at most 10 mm between tests. It checks the recovery manoeuvre as well as a delayed braking continuation. For a pivot it also evaluates a stationary start so an apparent retreat due to velocity noise cannot authorize the turn. The original checks on unknown terrain, obstacles, movers and drops remain active.

Cell boundaries, bilinear interpolation, stale returns, pose error, missing returns, discrete samples and the disc approximation prevent any guarantee of physical clearance. The robot can remain stopped when it cannot identify a safe exit. The check cannot grant permission to cross unknown ground.

## Development replay

A failing KinSim follow mission on campus `f14735758857`, seed 0, was resumed from 100 s with this check. The first 146 commands agree within 10⁻¹⁰ with the original trace. At 114.6 s a +0.15 rad/s command became zero. At both 120.7 and 130.7 s the new check would reject +0.4 rad/s and allow −0.4 rad/s. At the second instant the estimated rear tip gaps at relative yaw −0.08, 0 and +0.08 rad were +41, +9 and −18 mm.

Two recorded contacts of the rear roller against the ramp wall at 120.99 and 130.77 s disappeared. No contact was recorded through the end at 140.5 s. The guide had already been lost before the restart. Only the first stop succeeded. The fraction following the correct person remained 0.474, including 34 fresh observations associated with another passer during the failed mission. The replay supports the additional check in this situation. It does not establish a safe escape, successful route or full-physics performance.
