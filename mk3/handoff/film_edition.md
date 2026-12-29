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

## Delivered film

The 29 December 2026 release uses the [production checkout at 43d4384](https://github.com/Gontary101/Spherical-robot/tree/43d43841b35e94f8cbc9fc8efeaf50b82e448119/mk3/demo/film/tools/cinema).
The download names below distinguish the original cut from its smaller
distribution copy. The media and receipts are kept outside the repository.

| File | Bytes | SHA-256 |
| --- | ---: | --- |
| `GYRA-Mk3-Gravite.mp4` | 542,529,312 | `6abe9c134f64d7ba2802ff1cfa838d4fe5442562f5ef5e342e4450d4d2c4870b` |
| `GYRA-Mk3-Gravite.html` | 15,531,534 | `94c18d7b13e523c80f2713b07ca6a0d15c4f51dd4cd81ade23aa8cddb45e379b` |
| `GYRA-Controle-film.zip` | 1,102,147 | `4418c9c19e7e6949e3e12b7ad3f1eded72e85d4cae7aa4c8afa776c74654c389` |
| `GYRA-Raccord-sense.zip` | 23,288 | `b128e32a40da4596916d6a91de8ea6b011fc31cb48b4c54c961897cfb2eeafc7` |
| `GYRA-Gravite-1080p-leger.mp4` | 95,959,465 | `8dc3aab26f9674853cc626fa1823b59bbfb2e5724dee5c4108408a3ad929acbe` |
| `GYRA-Gravite-Projection.zip` | 103,024,799 | `3c71f119042bd2e90acb0870a837004696fd5d333c5c09f80407483f75cf38c2` |
| `GYRA-Gravite-Images.zip` | 34,331,866 | `d9fb27ec1cfb4725095a58d3636629264b64c338ddaab411f315780344c95700` |

### Picture and sound

The 22 graded segments decode to the same 3,043 pictures as the master.
An independent FFmpeg pass verified the YUV 4:2:0 digest, presentation
time and duration of each image. The film runs for 3,043/24 seconds at
1,920 × 1,080 with BT.709 signalling. The 48 kHz stereo mix contains
6,086,000 sample frames. Its integrated level is −16.0 LUFS and peak is
−2.9 dBTP. All 5,945 AAC packets match the reference encode. All 1,034
active correlation windows peaked at zero lag. The comparison checks the
mix against the soundtrack in the master.

The [volume report](../demo/film/tools/cinema/layers/RERENDER.md) accounts
for 222 CPU and 275 GPU layers. The retakes supplied 177 new layers on
`rolling` and 97 on `zebra`. One comparison to the initial 10-sample
crossing control remains above its limit at 12 Hz. The full-frame
temporal P99 for 0→2 was 5.1444 against a limit of 5 levels. Both
displayed transitions at 24 Hz passed the same control. With the
independent 256-sample CPU reference, the 0→2 result was 1.7874 and the
two displayed transitions each scored 1. Preserve both measurements.

### Playback and verification

* Place the original MP4 and HTML in the same directory. The player
  carries the French and English captions. The SRT and WebVTT tracks
  also work with an external viewer. The MP4 has seven chapter marks.
* For a split transfer, open `GYRA-Reunir.html` locally and select the six
  `GYRA.part*` files. The page checks each part before assembling a local
  download. The rebuilt MP4 must have the first digest in the table.
* The projection ZIP contains the lighter video, the same AAC packets,
  a matching player, subtitle files and credits. It is self-contained.
* The images ZIP includes 22 Full HD stills and five native 4K renders.
  The two deployment views are frames 696 and 694 respectively. The
  remaining four pairs use identical camera times. See `Reperes.tsv`.
* Follow `LIRE.md` in the control archive to check the receipts and
  `VERIFIER.md` to decode every picture. The [player check](../demo/film/tools/cinema/projection/README.md#reproduire-le-lecteur-du-master)
  rebuilds the HTML using its embedded images and the same receipts.
  The separate `sense` archive documents the distributed render boundary.

These results apply to the simulation film. The engineering limitations
and the distinction between the selected trials above still apply.
