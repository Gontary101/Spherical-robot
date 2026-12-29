# Seven risers at two inertia tables

### Material and purpose

The film uses the archived 35B driver with the guided mass table. The separate
b30959c experiment changes only the mass, centroid and inertia entries of the
rigid bodies. The total in the CAD table is 35.686142 kg. The MuJoCo model,
after XML rounding, actually uses 35.686 kg. Contact geometry, surfaces, wheel
law, seven surveyed risers, nominal friction 0.74498, mast position, 6 ms
actuator delay and empty payload stay fixed. Each pilot acts on its own
simulated measurements with the same seed. The two command histories can
therefore differ.

| Quantity | Film source | New inertias |
| --- | ---: | ---: |
| Simulated mass, kg | 35.5804 | 35.6860 |
| Number of 2 ms control updates | 16,607 | 16,638 |
| Duration, s | 33.214 | 33.276 |
| Reported energy, J | 2,195.99 | 2,178.75 |
| First command to release on seventh riser, s | 26.848 | 26.728 |
| Continuous wheel reaction before that command, ms | 88 | 36 |
| Wheel vertical force at that command, N | 70.33 | 158.68 |
| Maximum clearance under both front rollers during commanded dual support, mm | 0.189 | 0.212 |
| Longest uninterrupted positive front clearance in that phase, ms | 6 | 10 |
| Minimum total vertical reaction during seventh crossing, N | 101.94 | 131.53 |
| Peak requested electrical power in the archived replay, W | 1,118.47 | 1,082.93 |
| Minimum calculated bus voltage, V | 39.77 | 39.83 |

The final crossing tolerates brief individual roller unloading in both
runs. We sum the signed world-vertical forces of all wheel and roller
contacts, including the vertical component of friction. An open gap under
the front rollers alone does not establish loss of all support. On this
passage the wheel pair takes load before the command to withdraw the arms.
The reported force is the instantaneous sum on the two wheels. A positive
sum alone does not establish lateral stability or friction reserve.

The film uses the interval [19, 29) s of the first take, showing three
risers. The independent ten-second auto-selected window in the capture
audit differs. The field `support.json/excerpt` explicitly scores the film
interval. The first 20 ms of both runs retain the initial settling interval.

### Fourth-riser discontinuity

The film source has an isolated 2 ms tick under 10 N on the fourth riser
(5.27 N minimum). In the second experiment there is no active contact from
17.194 to 17.198 s. That event is outside the cut. For reproducibility we
advance from startup, retaining the numerical contact solver's warm start
and sleep state. At three start times per event, we keep the recorded delayed
motor requests constant within each 2 ms update and change the integration
step only. The driver receives no privileged contact measurements. Each
native branch repeats the state and contact rows exactly. All six
subdivision levels use precisely the original applied torques.

| Recalculation interval, s | No contact at 62.5 µs | Minimum reaction over all six resolutions, N |
| --- | ---: | ---: |
| 17.090–17.250 | 5.0625 ms | 0 |
| 17.150–17.250 | 3.6250 ms | 0 |
| 17.180–17.250 | 4.5000 ms | 0 |
| 26.560–26.780 | none | 123.30 |
| 26.640–26.780 | none | 131.53 |
| 26.680–26.780 | none | 121.20 |

At the finest resolution the base moves upward throughout the short
unloaded interval in all three windows. With gravity as the only external
vertical force, the drop in the centre of mass relative to a tangent
over 5.0625 ms would be 0.126 mm, from ½gt². This scale is different from
a geometrical gap under any particular roller or the actual vertical
motion of the base. The interval survives refinement but its duration is
sensitive to the branch origin. Do not treat 3.625 ms as a measured value
on real stairs or infer a universal lower bound on reaction from these
trials. The finest interval is a local open-loop numerical probe of
a closed-loop trajectory. These 36 branches are not 36 independent ascents.

### Repetition from the repository root

Use Python 3.13.5, MuJoCo 4.2.0, Numba 0.68.1 and NumPy 2.5.3 with the
project dependencies. Native numeric libraries and CPU can affect exact
repeatability. The driver and scene come from a fixed Git revision. The
inertia table is the same export as in the
[separate recovery study](../getup_power/inertia.py). Its SHA-256 must be
`15f3c9d0ed51b064f0862a77fa128e7ed0118283b7b313ed6a4f5e91f3116a30`.
Provide fresh destinations with ample temporary space.

The replay reads Git tree `2c943b21f49bc28cfcfb552dac1d93bced410b3e` from the
film sources. In a shallow clone, fetch that snapshot first. A full clone
already includes it.

```sh
git fetch --no-tags --depth=1 origin ef4e9f8884c524935d52e3249b9ee3cea5057d8e
```

```sh
P=mk3/bench/stair_take
python -B -m pytest -q "$P/test_refine.py" "$P/test_take.py"
python -B "$P/compare_inertias.py" "$W/reference"
python -B "$P/compare_inertias.py" "$W/trial" --masses "$TABLE"
python -B mk3/cad/audit_power.py "$W"/{reference,trial}/take/raw.npz > "$W/power.jsonl"
cp "$P"/{compare_inertias.py,observer.py,observer.html} "$W/trial/$P/"
python -B "$W/trial/$P/observer.py" "$W/reference" "$W/trial" "$W/trial/fine" "$W/Transfert.html"
```

The viewer uses the two verified 500 Hz archives. Projection is schematic.
Pivot and roller centres come from MuJoCo kinematics and are independently
checked against the recorded 60 Hz body poses to their output precision.
The short-window plot retains all the refined force samples for the six
resolutions and all three initial times. A recent browser supporting
DecompressionStream is sufficient. The file loads no remote libraries.
