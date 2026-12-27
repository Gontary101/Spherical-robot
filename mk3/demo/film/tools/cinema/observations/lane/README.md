# Market walk, six seconds

Two independent scene builds used the Blender 5.0.1 mesh check over all
144 frames with a 0.30 shutter. The [first run](first/verify_lane.json)
recorded 59 violations. The [second](revised/verify_lane.json) recorded zero.
The files retain the witness positions, tolerances and worst contacts. The
identical geometry checker, take, lens, tyre range (0.09–2.4 mm), lowest
chassis part, ground clearance (63.1 mm) and scene coverage can be checked
with `python -B -m unittest test_produce` in the cinema directory.

The original source pose approached a straight leg. Its knee direction
became ill-conditioned because the hip, knee and ankle were nearly collinear.
The revised solve projects the forward direction into the plane orthogonal
to the leg, smooths the angle there and preserves segment lengths. The foot
constraint evaluates the actual skinned shoe points on the surveyed incline.
The horizontal correction is continuous through swing. Timing, torso paths
in plan, robot motion and framing are fixed. In the diagnostic projection the
left knee of walker 7 had moved 45.38 pixels from frame 141.15 to 141.85.
The revised displacement is 4.04 pixels at the same camera and resolution.

The fixed support surface and the 60 Hz walk samples are specific to this
pass. `produce.py` builds an isolated tree for it from the ordinary manifest,
verifies the single-file change against the market manifest and discards the
tree after rendering. The film ledger requires the separate image program.
The body's gait solve is an animation constraint. These checks do not model
loads on the walkers, establish identity recognition, or establish that a
longer autonomous mission passed.
