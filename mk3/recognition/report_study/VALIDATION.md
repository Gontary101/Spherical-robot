# Proposed next experiment, unrun

A reporting system must be allowed to abstain. A system that never
reports can produce zero false reports while failing its purpose.
Compare **two outcomes together** on independent search episodes.

1. For a prespecified search area with no target, count any positive
   announcement as a false report, even if withdrawn later. Record the
   error once per episode and retain total announcements and duration.
2. With the target present, count a success only if the first announcement
   is within 0.25 m of its independently surveyed centre at the report
   time. Count timeout, loss, false identity and abstention as failures.
   Retain the historical <1 m criterion as a secondary comparison.

Before viewing any new result, record a signed-off decision on candidate,
software and calibration versions, maximum mission duration, operating
conditions, thresholds, required coverage, admissible false-report risk
and stopping rules. Retain all excluded, failed, censored and interrupted
trials with reasons. Split by location, target and distractor identity.
Keep views of one object together. Use a surveyed frame for labels.
Withhold identities, simulator tags and source labels from decision code.

## Evidence needed

- The six daytime false detections in the existing simulator cannot test
  high-confidence false recognitions. Their scores never exceed 0.25.
  Include independent RGB and range streams of real confusers with known
  absence labels. Include leaves, round fixtures, a ball-like object near
  a flowerpot and a physical lookalike measured from two angles. Deliberate
  challenge cases must be reported separately from prevalence estimates.
- Sample approach angles before looking at outcomes. Include a stationary
  robot, near-radial motion, genuine parallax, partial occlusion, two nearby
  balls, an obstacle at the nominated place, map loss, late pictures,
  dropped frames and an object removed during the approach. Keep brightness
  strata separate. Validate camera poses and the proposed 0.10 m disk
  assumption against external reference measurements.
- Preserve the existing reserved seeds untouched until the release owner
  approves a frozen protocol. Existing lost-ball drives place a target in
  the world. They cannot supply genuinely target-absent trials. The 10–17
  seed range alone also cannot establish a low false-report rate.
- Replay comparable policies against identical observation histories.
  Include the original memory-based decision, a latest-score-only check,
  and one prespecified geometry rule. Track missed opportunities, reasons
  for refusal, time to report and location error. A counterfactual after a
  decision would have changed motion is a diagnostic only.
- Any proposed active second viewpoint needs separate closed-loop tests
  for reachability, localization, visibility, braking and clearances.
  Keep all original obstacles and speed constraints. Report contacts,
  planner omissions, minimum gaps, failures, timeouts and return to origin.
  The present code does not propose a waypoint.

## What zero failures can establish

Under independent, representative, identically distributed absent-target
episodes with a fixed decision rule and a fixed sample size n, a one-sided
95% exact upper limit after zero false reports is 1 − 0.05^(1/n).
For eight such episodes it is 31.23%. At least 59 independent zero-failure
episodes are needed to bound the rate below 5%, or 299 below 1%. These
are sample-size illustrations, not safety requirements or estimates from
this development set. Repeated views of one object are correlated.
A pilot that was used to develop the rule cannot supply that bound.
