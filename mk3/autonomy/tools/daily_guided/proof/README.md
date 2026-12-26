# Daily-round candidate

The controller files here are identical in the three simulation packages in
manifest.json. The only modified source shared with c6_guided is control/wbc.py.
The additional free_roll.py matches the active plant's copy. All four launch
records request 0.40 m/s as the front skate's slip target during a landing.
The 0.25 m/s local planning speed is a separate setting.

This snapshot is a development input. It contains no successful mission claim.
The complete per-run reports, independent repeat, impact measurements, source
excerpts and active film checks are still required before use. The recordings
store torque samples at 60 Hz. Comparing those samples cannot establish
equality of every internal controller command at 500 Hz.
