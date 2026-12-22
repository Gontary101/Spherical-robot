# GYRA Mk3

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

State, open work and rules: [HANDOFF.md](../HANDOFF.md).
