# GYRA Mk3

A 629 mm ball that rights itself with the power off: two hemispheres with chevron rubber tread turn on a slim stationary body
that carries the battery, computer, cameras and a LiDAR on a periscope. Two arms fold inside the ball; deployed, they stand on
the ground fore and aft, so drive and brake torque react on the ground instead of on a hanging mass. `spec.py` holds every
governing dimension.

    python mk3/bench/righting.py    # 100 random drops, motors off / on
    python mk3/bench/proto.py       # stops, grades, turning on slopes
    python mk3/bench/climb.py       # kerbs, stairs
    python mk3/cad/assemble.py      # build CAD        (contract: cad/README.md)
    python mk3/cad/checks.py        # its verification
