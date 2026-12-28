# A fixed sign in the library

The mission physics includes a parked car that the Blender town does not
draw. In the [original shot](first/verify_desk.json) the checker could
see its location through two fixed panes in frames 0 to 62 inclusive.
The other 86 frames already passed. A change of lens would also change
the apparent motion in the scene.

The [library pass](../../library.patch) places opaque information signs on
the room side of the glass, 0.5 mm off the face. The panels measure
653 by 360 mm each. They start 840 mm above the floor and finish at
1,200 mm. The small book emblem sits on top of each printed panel.
The script checks the four vertices and material of each glass face
before building the sign. Neither panel touches the swinging door.

The sightline check covers 4,854 sampled rays towards the parked car.
The [new animated scene check](revised/verify_desk.json) uses the original
32 mm camera, 149 frames and shutter fraction 0.5. The same test for
the missing car is active. The new pass has zero alerts, with no change
to the underlying pedestrian or robot tracks. The car is still absent
from the artist's town model. This treatment is specific to the sightlines
of the selected edit. Moving the camera requires a fresh check.

Another campus camera, at the low kerb, can point towards these two
panes. The terrace wall lies between the lens and the sign. The wall
intercepted all 4,884 sampled rays in that shot. The other eleven campus
cameras kept this entrance outside their sampled fields of view.
