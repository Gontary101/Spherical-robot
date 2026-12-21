# GYRA Mk3

Split sphere with arms: two fat tyres with clear domes make a ball that rights itself with the power off; a stationary body
between them; two arms that fold inside the ball and, deployed, stand on the ground fore and aft, so drive and brake torque
react on the ground instead of on a hanging mass. `spec.py` holds every governing dimension.

    python mk3/bench/righting.py    # 100 random drops, motors off / on
    python mk3/bench/proto.py       # stops, grades, turning on slopes
    python mk3/bench/climb.py       # kerbs, stairs
    python mk3/cad/assemble.py      # build CAD        (contract: cad/README.md)
    python mk3/cad/checks.py        # its verification
