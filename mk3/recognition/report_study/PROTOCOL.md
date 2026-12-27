# Development study, daytime lost ball

This is a diagnostic of the announcement made after a search. Search,
routing, steering, the obstacle list and all recognition memory stay as
in the checked-out project. The proposed decision cannot command motion.
The old trial can report a remembered name immediately after a failed
look. Its memory also keeps the maximum confidence across old observations.
The historical README describes three false reports on six runs, with
all 76 false finds between 0.16 and 0.25.

## Proposed tests before reading these new prefixes

1. A remembered name can survive a missing terminal observation. Reproduce
   this using the original Memory and a scripted sequence. Rejection must
   also hold after a failed or incomplete look, a lost map, a late packet,
   unmeasured range, or multiple plausible nearby balls.
2. A forward approach and a side view are geometrically different. Require
   two consecutive fresh, measured terminal hits at confidence >0.30,
   within 2.5 m of the axle, following arrival. Require a measured earlier
   search hit from a displaced viewpoint. Compare the angle between the
   physical lens positions seen from the latest measured centre. Demand at
   least 5 degrees after subtracting the tangent half-angles for a 0.10 m
   disk about that centre and at least 0.25 m axle translation. The radius
   tests geometric sensitivity. It is not a calibrated error bound.
3. Repeated high-confidence observations from the same direction must
   fail even when a score-only rule succeeds. A convincing stationary
   lookalike from both directions must remain a documented counterexample.
   Confidence >0.30 may remove every simulated daytime false find simply
   because of the finite resampling table. Inspect that support explicitly.
4. Evaluate code on daytime development seeds 0 through 5 only. Use the
   current kinematic trial, snapshot c6, unchanged search threshold and
   the first 120 s or earlier completion of the original route. An
   opportunity is an ended inspection of _ball. Report incomplete attempts
   separately. Score a shadow report at the last tick of that inspection,
   using at most eight seconds of delivered pictures. Compare with the
   historical policy running on that same prefix. Use the old <1 m match
   radius and report the stricter ≤0.25 m error as well. Report missing
   opportunities and abstentions. A refusal on every positive case is
   a coverage failure. No minimum success rate is claimed for this pilot.
   Do not rerun selectively or change the route to force useful views.

No reserved seed, tuning/test picture, new model, network download or
additional random drive belongs in this study. These development labels
have been inspected historically. The newly recorded prefixes differ
from the older six drives in code revisions and horizon. They cannot
reproduce or replace the published counts. Leave seeds 10 through 17 and
all other withheld data untouched. Future evaluation needs a frozen
candidate, independent false objects and routes with and without a ball.
