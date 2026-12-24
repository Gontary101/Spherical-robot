# Following a guide through an occlusion

The default follow order is unchanged. The options below are simulation experiments. Use a current survey of fixed obstacles for `registered` and `visible`. Keep the [guide route](guide_clearance.md) and [other actors](actor_clearance.md) identical when comparing policies. Those two options change the scene independently of the robot.

## Reproduce a comparison

Run from the repository root in the simulation environment. Each command starts a new kinematic run.

```sh
python mk3/autonomy/play.py follow_me --seed 0 --guide-clearance --actor-clearance --follow-policy measured --out /tmp/guide-measured.json
python mk3/autonomy/play.py follow_me --seed 0 --guide-clearance --actor-clearance --follow-policy registered --out /tmp/guide-registered.json
python mk3/autonomy/play.py follow_me --seed 0 --guide-clearance --actor-clearance --follow-policy visible --out /tmp/guide-visible.json
python mk3/autonomy/play.py follow_me --seed 0 --guide-clearance --actor-clearance --follow-policy visible --continuous-follow --out /tmp/guide-continuous.json
```

Omit both `--follow-policy` and `--continuous-follow` for the historical controller. Use `--full` for separate MuJoCo trials. A resumed checkpoint retains its original policy and history. The mission score logs the selected options. Read each step result before interpreting the aggregate tracking score. The harness can start another step after a failure, selecting the closest person afresh.

## Which observations count

- **Measured.** The guide clock advances only on a fresh LiDAR track. A predicted track remains available to collision avoidance. See the [earlier crossing regression](follow_safe.md).
- **Registered.** A measured centre that projects into an occupied cell of the fixed survey cannot confirm the guide. The transform is the robot's current `nav.p2m` in the same frame as the map. A missing, provisional or out-of-bounds registration provides no veto. Two successive contradictory measurements invalidate the identifier for this order. A later centroid on the edge of the same obstacle cannot restore it. A coasted prediction is never a contradiction. Use `Mission.follow(observations_only=True, fixed_map=True)` to isolate the single-frame veto without revocation or delayed association.
- **Visible.** This includes the registered policy and adds a choice of following position. A jump over 0.8 m between recent trail samples can make interpolating the missing section unsafe as a guide to visibility. If the ordinary target is obscured, test the near semicircle at the same 1.75 m following distance, in ten-degree increments. The static clearance calculation reserves the robot ball radius plus half a grid cell diagonal. It cannot certify the arms, moving people, terrain, or even the path to the selected position. The ordinary planners and command gates still decide the motion. If the new track is estimated stationary after a second of observations, the controller can request a turn towards that position for up to three seconds. Loss of a stationary guide still requests a stop.
- **Continuous follow.** When two consecutive steps ask for the same guide and the first succeeds, preserve the current order, including its observation time, excluded identifiers and search state. The staged guide receives the next destination. The robot receives no guide identity or waypoint coordinates. A blocked next route cancels the order. The arrival conditions and score are unchanged. An erroneous choice can also persist across steps.

### Delayed confirmation

A moving person can reappear within three seconds but only later accumulate enough measurements to be classified as a pedestrian. [The registered policy](../autonomy/follow_association.py) compares a track's birth time and first measured position to the last trusted sighting. It runs the delayed test between 3.0 and 4.2 s after loss. At birth, the expected centre is the last position plus the last velocity times the smaller of the gap and 1.5 s. The acceptance radius in metres is 0.5 plus 0.6 times the gap in seconds. Exactly one previously unexcluded track may have a plausible birth, including alternatives that are now coasting. A previously unknown track already present before the loss blocks this test.

The candidate must be fresh. Its birth must fall within the original three seconds. Require at least five hits, 0.4 to 1.2 s of history and 0.5 m of displacement both across the gap and after birth. Both average speeds must be between two thirds and three halves of the prior speed, which must be at least 0.35 m/s. Direction cosines against the prior velocity must reach 0.9 across the gap and 0.8 afterwards. These are experimental motion assumptions. A person with a similar trajectory can pass the same checks. A sharp turn, a long occlusion, a stationary guide or inaccurate registration can defeat them. No threshold dispenses with the 25 s loss timeout.

## Development evidence and remaining failures

In a kinematic seed 0 development run with the two scene options, the clear sighting at 46.0 s was followed by a track that attached to the fixed cabinet near the ramp. The registered centre veto alone rejected 258 of 259 incorrect measurements of this identifier through the end of the bookshop step, retaining all 427 correct measurements. A single erroneous measurement at 49.0 s still refreshed the clock. These counts use a 0.5 m diagnostic threshold after aligning the measured relative centre using the simulated robot pose. The controller never sees that alignment. The official score uses its own 0.7 m criterion and its own timing.

A second run with revocation but with every new track treated as competing missed 201 valid guide observations before failing at 71.1 s. The birth test excluded a pedestrian whose first measurement was too far away to match the guide. In a third run the registered policy accepted the guide again at 49.4 s, with 3 cm centre error. The first detection came 2.6 s after loss, followed by 0.8 s to confirmation. The robot lost sight again at 54.1 s and failed at 79.1 s. No accepted fresh centre exceeded the diagnostic tolerance before that failure. Correct association alone does not ensure a successful route.

A separate controlled replay used an earlier guide route, altered pedestrian traffic only from 40 s, and a common checkpoint at 66 s following reacquisition. On the 110 scans through 76.9 s, selecting a visible position gave 24 fresh confirmations. Adding a three-second orientation request from 66 s gave 103. All of these confirmations met the diagnostic tolerance. The smallest sampled air gap to people fell from 67.0 to 59.6 cm. In that branch the bookshop step succeeded at 87.1 s. The ordinary restart immediately chose a nearby passer-by at 87.2 s even though the original guide remained visible. Replaying the same 102 scans from 77 s to 87.1 s and keeping the order through the transition preserved the guide instead. These are development windows with staged interventions. They do not establish end-to-end reliability or mechanical safety.

The simulated pedestrians are simple collision bodies. Reaching a film-ready result still requires a complete sensor-driven trajectory with consistent localization, map provenance, association through crossings, and checks on the actual physical recording, including all force and contact gates. The 10 Hz capsule clearances above omit events between scans. No real-camera recognition or unique human identification has been established.
