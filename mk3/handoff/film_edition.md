# Gravité · Engineering simulation edition

The editorial decision of 27 December 2026 permits a complete simulation film
while hardware release and mission robustness remain open. The film uses the
approved shot list and describes the conditions of each trial on screen.
The manufacturing gates, limits on contact and statistical tests remain
unchanged. [Production instructions and exact inputs](../demo/film/tools/cinema/README.md)
are independent of the historical freeze procedure.

## The cut

Seven studio studies present all the parts laid out in the workshop, assembly,
the independent wheel drives, arm mechanism, two battery packs, transparent
shell and axial section. The remaining 15 shots cover deployment, the campus,
a crossing, lowered kerb, pedestrians, perception, free rolling with raised
arms, ramp, stairs, lateral impact, self-righting, terrace, library, guide
following in the market and the closing workshop view.

| First frame | Chapter | What the viewer sees |
| ---: | --- | --- |
| 0 | Conception | 1,261 parts, 454 joints and 35 cables in the selected inventory |
| 607 | Déploiement | The folded mechanism opening |
| 727 | Navigation | Separate camera views of measured simulation excerpts |
| 1,459 | Équilibre | About 2 m/s on a closed course with the arms off the ground |
| 1,843 | Franchissement | An 8 degree ramp and the last three rises of a seven-step flight |
| 2,275 | Stabilité | Lateral perturbation and a separate controlled recovery |
| 2,534 | En ville | Terrace, library, cooperative tracking, then the end title |

The full cut is 3,043 images in 1920 × 1080 at 24 Hz. Numbers on the HUD
refer to the active recording. The short bench clips are animated from the
assembly kinematics. They establish the order, fit and motion seen on
screen. They do not measure installation time, demonstrate tool access or
replace the checks on installed material, torque, fatigue or strength.

## What was measured

* **Geometry.** The picture source is the 854c76f export, identified at
  the time of export and checked by hash. The remote mesher had an
  unpacked source archive. It could not independently read a Git revision.
  The b30959c inventory was rebuilt separately. Its mass correction affects
  the battery entries. The study distinguishes the surface used by the
  renderer from the inertia data used by the controller.
* **Assembly.** The first correction moved the right belt panel and
  the left battery floor around obstacles. The second correction changes the
  approach of the right drawer, four runners, its label and screw `act_L9`.
  It keeps the start and end poses, the camera and the installation times.
  The [trajectory comparison](../demo/film/tools/cinema/compare.json)
  identifies the seven changed paths out of 1,038. Only `r_assembly`
  requires the new motion. The other six studio views use the same surfaces
  and poses. Their first renders remain usable.
  The build check reports zero faults and zero tolerated contacts at its
  tested resolution. The extra [pair checks](../demo/film/tools/cinema/paths.json)
  compare the previous plan (`film` in this diagnostic file) with the
  one selected for delivery (`revised`). The
  [dense check](../demo/film/tools/cinema/shutter.json) and
  [Blender check](../demo/film/tools/cinema/blender_exposure.json)
  cover the 24 critical exposure intervals of four historical pairs.
  They do not prove continuous clearance for every moving surface.
* **Walking routes.** Seven excerpts are retained from an earlier tour.
  A short-duration effort exceedance elsewhere in that run is still in
  the source history. The sequence of cuts cannot establish a full
  autonomous circuit. The market scene uses the separate G42B cooperative
  guide, from 3 to 9 s. Further attempts, including failures under sensor
  changes, belong in [the mission record](campus_take.md).
* **Stairs.** The photographed simulation uses the unaltered seven-riser
  33001 recording from the 35B driver in the guided model, 35.5804 kg,
  beginning at simulation time 19 s for a 10 s cut. A separate playback
  with b30959c inertias, 35.686142 kg, is a sensitivity test. There is no
  splice between models. The 129 mm caption rounds the nominal 900/7 mm
  rise. All seven steps are simulated before selecting the last three.
* **Recovery.** The selected getup is the 60 N·m wheel-limited replay
  with the airborne brake and a surveyed heading. The edit starts at
  0.47 s. See [the recovery bench](../bench/getup_power/) for the limits
  on direction, map availability and battery state.
* **Sound.** The original score, ambiences and effects were made with Sound.
  The mechanical layers are interpretations timed to the simulated motion.
  They are unsuitable for predicting acoustic emissions from a prototype.
  The stereo master is at 48 kHz. Each image occupies 2,000 sample frames,
  and the assembly journal follows the final corrected piece trajectories.

A valid final programme has its own video and audio audit. It cannot change
the result of [CAD freeze](freeze.md) or any failed controller test.

### Market shot, revision 48

A [full mesh check](../demo/film/tools/cinema/observations/lane/) found
59 contact and gait errors in the first version. The corrected pass records
zero at the original limits over all 144 frames. The camera, robot history
and duration are unchanged. The selection applies only to the six seconds
of the guided market take. Keep the two check reports with their own
program and inventory digests.

### Pedestrian shots, revision 51

The edit moves the lowered-kerb camera 20 cm along the horizontal axis.
The crossing with pedestrians now starts 4.75 s into the same recording
and includes the avoidance manoeuvre. These two changes preserve the
22 shot durations, all 3,043 film timestamps and the 14 source recordings.
The mix uses the revised view and source times for spatial sound.
The six pedestrian shots share the updated stride. The market slope still
uses its own isolated pass. Two pieces of litter under the robot were
removed from the crossing set after verifying the source mesh. No street
contact in the dynamics log has been removed.

### Set corrections, revision 52

Two camera-specific passes correct problems found in the complete movement
checks. The [wide shot](../demo/film/tools/cinema/observations/wide/) had
508 reports across 35 frames. Reconstructing both pavement transitions
from the physical ground and using a smaller sedge in one planter clears
all 156 frames. In the [library](../demo/film/tools/cinema/observations/desk/)
the first 63 frames looked toward an unmodelled parked car through the
fixed windows. Two opaque library signs remove that sightline. All
149 frames pass the original check. Camera paths, robot motion, contact
limits, timing and the score are unchanged. These observations refer to
the selected shots with the stated shutter samples.

The crossing also translates the controller's detour message on local
frames 112 to 155. [Caption tracks](../demo/film/tools/cinema/subtitles/)
are available in French and English. The engineering reports track the
underlying test versions separately from these editorial changes.
