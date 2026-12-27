# Daylight lost-ball pilot

**Keep the reporting experiment offline.** The first decision rule
missed the only correct report in these six development prefixes. The
subsequent geometry calculation recovered that opportunity in replay.
A convincing two-view lookalike still passes. No reduction in false
reports was measured against the baseline in this pilot.

## Measured outcomes

These are the original policy's trajectories in the current kinematic
surrogate, with an independent decision at the end of each attempted
inspection. The first 120 s were recorded unless the mission finished
earlier. A stationary target was present in the world on every drive.
A proposed inspection location can still be empty. All ages and
distances below refer to the simulation.

| Seed | Duration (s) | Initial offsets of ended inspections (m) | Baseline report | Frozen shadow decision |
|---|---:|---|---|---|
| 0 | 120.0 | 32.89 | None | Failed inspection |
| 1 | 120.0 | 25.36 and 28.12 | None | Terminal miss on both |
| 2 | 120.0 | 31.26 | None | Terminal miss, another inspection unfinished |
| 3 | 120.0 | No inspection | None | No decision opportunity |
| 4 | 20.2 | 0.028 | At 12.8 s, error 0.04 m | Insufficient angular separation under the first bound |
| 5 | 120.0 | 15.37 | None | Failed inspection, another inspection unfinished |

The offset column measures the distance from the stored candidate at
the **start** of the inspection to the designated ball. It is not the
distance travelled or the final reporting error. There were 620.2 s of
driving logs, eight inspections started, six ended and two still open.
The two failed inspections each timed out after 45.1 s. The three
terminal misses lacked a matching observation in at least one of the
last two pictures. Only seed 4 finished the mission in this interval.
The baseline logged zero touches and zero planner omissions under
`trial.Seeing._compare` (`less`). The shadow policy cannot change those
outcomes. This is no safety evaluation of a deployed policy.

The original published six drives with earlier navigation and c6rc3
reported three false balls. Those were different, longer tests.
Here the baseline produced one match and five silent prefixes. The
frozen rule produced six silent prefixes. Its zero positive reports
make positive predictive value undefined. All six seeds had been
examined historically. No new blind evaluation was run.

## Why the first rule refused and what to test next

On seed 4 two recent surface-supported observations each scored 0.949.
Five earlier observations satisfy the same selection and baseline
requirements. The largest initial angular lower bound is only 2.064°
against a 5° minimum. A post hoc diagnostic treats the centre uncertainty
as one shared disk. It preserves all other eligibility checks. Four
of the five pairs then meet the 5° minimum, with a best lower angle of
10.306°. The final measured position would miss the surveyed target by
0.04030 m. No other recorded inspection would pass this change.
See VIEW_GEOMETRY.md for the derivation, sensitivities and assumptions.
This result uses the same positive case that prompted the analysis.

The six empirical daytime false-ball detections in `sensor.json` have
scores from 0.157 to 0.25. The code in `sensor.Eyes._false` keeps those
scores unchanged, including on repeated views. None of these simulated
false finds alone can pass a strict 0.30 terminal threshold. This
property does not constrain a real detector, a wrong location assigned
to a true detection, or a confusion between two objects.

The scripted cases in `report.json` include a stale confidence maximum,
a high-confidence failed inspection, a neighbouring detection and a
coherent physical lookalike. The last case intentionally has the same
measurement history as a real ball. Any deterministic classifier using
only this history must give the same answer to both. The examples test
mechanisms. Their counts cannot be interpreted as field error rates.
See VALIDATION.md for a proposed independent test with absent targets,
coverage and a fixed stopping rule.

## Reproducibility and exceptions

- The decision, initial tests, scenarios and protocol were hashed in
  `policy.sha256` before reading the completed development prefixes.
  The separately identified geometry study in `diagnostic.sha256`
  was designed after observing the result for seed 4.
- The simulator ran on an AMD EPYC 9V74, one CPU core at a time,
  Python 3.13.5, MuJoCo 4.2.0, NumPy 2.5.3, SciPy 1.18.1 and
  Numba 0.68.1. The controller snapshot was c6. Motion and decisions
  can differ across hosts.
- There was one preliminary one-second startup check on development
  seed 1. Accepted prefixes were captured in order 1, 4, 2, 5, 3, 0.
  Each retained log records the same 106 source and data digests.
- The first longer attempt on seed 2 failed the source guard after
  `stack.py` and `simworld.py` changed in the working tree. No outcome
  from that attempt was saved or used. The original copies were restored
  into a **private** tree by exact digest. An initial staging check stopped
  at startup on a missing paving table. The corrected private tree used
  112 entries, including two controller assets and four scene assets.
  Their modification times predated the study. For seeds 1 and 4 these
  six supplementary digests were recorded only after the drives.
  Seeds 2, 5, 3 and 0 ran in the private tree with the complete manifest
  checked before and after the batch. No completed result was replaced.
- `dev/day*.json` contains bounded histories of ended inspection windows,
  the input inventory and a separate evaluation label. `report.json`
  and `angles.json` can be regenerated without rerunning the simulator.
  The command sequence is in README.md. The tests cover the original
  Memory and Seen interfaces, capture without identity tags, clock and
  map errors, geometry, abstention and the known lookalike failure.
