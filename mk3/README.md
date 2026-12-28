# GYRA Mk3

**CAD and simulation only. Nothing has been built or measured.** See the [verification report](handoff/verification.md)
for the current model, recovery failures and outstanding mechanical checks.
Earlier scores refer to their original models.

[Gravité](handoff/film_edition.md) brings together the assembly and selected
motion trials in a 22-shot film. [Production and verification](demo/film/tools/cinema/)
include the score, source identities, before-and-after mesh reports,
picture and audio checks, and French and English subtitles. The selected
trials span several controller and inertia revisions.

A 629 mm ball that rights itself with the power off: two hemispheres with chevron rubber tread turn on a slim stationary body
that carries the battery, computer, cameras and a LiDAR on a periscope. Two arms fold inside the ball; deployed, they stand on
the ground fore and aft, so drive and brake torque react on the ground instead of on a hanging mass. `spec.py` holds every
governing dimension.

    uv pip install -r mk3/requirements.txt                 # Python 3.13; see HANDOFF.md for the whole set-up
    python mk3/cad/assemble.py                             # builds the CAD        (contract: cad/README.md)
    python mk3/cad/checks.py                               # its verification
    python mk3/bench/righting.py                           # random falls, motors off / on
    python mk3/bench/lowlevel.py stops kerbs               # driving, kerbs, slopes
    python mk3/autonomy/play.py no_stairs --until 60       # a mission in the fast simulation; --full: full physics

How exactly one look tells the height of a low edge (simulated Mid-360 and D435i with all their faults, elevation map of 5 cm cells, 760,000 looks at
steps of 8 to 40 mm against the true ground; `autonomy/tools/edgelook.py`):

| distance | scatter (one standard deviation) | reads |
|---|---|---|
| up to 2.2 m | 5 mm | right for 20 mm edges; up to 9 mm too high for lower ones, 2 to 4 mm too low for 26 to 40 mm |
| 2.2 to 3.0 m | 10 mm | 0 to 12 mm too high, most for the lowest |
| 3.0 to 3.5 m | 16 mm | 7 to 22 mm too high, most for the lowest |

So nothing about a step of 35 mm may be decided from beyond 2.2 m, nor from a single look.

State, open work and rules: [HANDOFF.md](../HANDOFF.md).
