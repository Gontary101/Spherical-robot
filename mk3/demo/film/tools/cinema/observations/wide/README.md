# The two edges of the stone pavement

The [first mesh pass](first/verify_wide.json) returned 508 alerts on
35 of the 156 frames. A single contact can give several alerts at different
places on the same part. The 505 alerts related to the road included both
the first encounter of the shells and the later crossing of the rear arm.
At the two ends of the stone lane, the simulated flat approach stops before
the first stone. The original drawing extended the slab across the interval.

The dedicated [paving pass](../../paving.patch) recovers the top of the
flat approach (120 mm), the bed below it (108 mm) and the edge of each
tilted first stone from the recorded physical boxes. The two gaps to the
median stone edges are 259.5 and 245.0 mm. The small sand joints are
about 3 mm wide. The drawing and the surface sampled by the tyre solver
use the same profiles. The update covers 352 vertices of the slabs,
127 of the bed and 11,809 of the sand. No wheel or body pose changed.

The other three alerts corresponded to a pedestrian's arm in a sedge at
frames 125, 127 and 128. A smaller specimen at the same root keeps the
same wind and the same pedestrian. The size factor changes from 0.95 to
0.60 for this plant only. This is a set change confined to the wide shot.

The [new pass](revised/verify_wide.json) found zero alerts. The estimated
tyre deformation range changed from 2.09–7.16 to 2.04–3.64 mm and the
minimum body clearance from 50.4 to 61.9 mm because the reference ground
changed. The exposure fraction remains 0.5. Both passes keep the same
take, camera, contact thresholds and exclusions for joined surfaces.
These are checks of the shot geometry. The dynamics of the take are
recorded independently.
