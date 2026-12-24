# Revisiting a suspected drop

An old closure can make the robot take a long detour that keeps it outside the range needed to measure the site again. The optional inspection experiment routes the robot to a nearby observation point. Only the normal terrain update may reopen a route.

## Intended use

The experiment is off by default. It requires a fixed map-frame destination, a confirmed pose in a large prior map, a live Atlas, a raised mast, healthy sensors and no ongoing edge manoeuvre. A moving guide uses a different goal frame. The policy observes the usual terrain and map data. It has no access to the simulator's event schedule or physical actor positions.

For a diagnostic run on the campus use the following command from the repository root. The command records a separate simulation and a load report. The speed option matches the paired diagnostic trials and is independent of inspection.

```sh
python mk3/autonomy/probe_skate_speed.py --mission daily_round --limit .25 \
    --inspect-drops --until 1620 --recording /tmp/round-inspect.json \
    --out /tmp/round-inspect-result.json
```

The same `--inspect-drops` option is available to `play.py`. Calling `Play.enable_drop_inspection()` sets the flag on that navigation instance and timestamps the activation in the event log. Loading a checkpoint also restores its prior activation state. A resumed run with inspection enabled cannot serve as a disabled control. Use a fresh run or a checkpoint saved before activation for a paired comparison. Environment variables do not select the policy.

## Evidence and bounds

* Let τ be straight-line distance to the true goal divided by the ordinary autonomous speed cap. Consider a detour only if the previous cost is at least both 2τ and τ + 25 seconds. The true goal must be at least 3 m away.
* Require three nearby contradictions on the direct route. Each cell was in the previously swept footprint and once had evidence of a void. A later ground measurement must show finite height, no positive hole votes, no body-height hit and no current slope, edge or missing-ground warning from the other classifiers. The measured height range in a five-by-five patch must fit within 35 mm with support in at least 18 cells. An actual drop with a flat bottom can meet these conditions. That is why the observations only request another look.
* A proposed position is on the approaching side of the nearest warning in a 1.30 m strip, with a standoff of at least 85 cm. Its centre has measured ground and its 60 cm disk must have at least 90% known cells and no recorded drop, rim, low ground, obstacle, edge or excessive slope. The normal unseen-ground rules still apply. New evidence can rule out the proposed point at any replan.
* Once a close scan resolves a warning it can expose a second one. Only the initial request requires the cluster of contradictory returns. The next viewpoint must be within 1.60 m of the former front and meet the same disk checks. The new warning can be a genuine drop. The inspected front cannot advance more than 4.80 m from its initial position.
* The approach budget is twice the initial straight-line travel time to the observation. The stall deadline adds 30 s. Each 40 cm of net forward progress can extend that deadline to 30 s from the latest progress. The hard deadline remains the original budget plus 90 s.

## Failure behaviour

Planning uses the observation only as a cost target. The mission retains the true position, heading and arrival check. A new goal resets the inspection state. A displaced goal, missing support at the proposed viewpoint, loss of a safe viewpoint, disappearance of the warnings in the strip or expiry of either deadline ends the inspection. If the far field has no path to the observation point the ordinary goal is planned again in the same cycle. The Atlas cannot discard closures because the observation point was disconnected.

The controller keeps every terrain label and safety check. In particular it does not mark a warning traversable when a person moves aside, alter the stop rule or change the allowed count of failed attempts. A path from the global field can still be locally impassable. Pedestrians, real steps and unreliable localization can still cause the mission to fail. The observation targeting logic runs at far replans, while sensing and the command guard continue at their ordinary rates.

## What has been observed

The original daily run reached the market at 763.1 s. The temporary barrier disappeared at 800.6 s. Around 937 s a different blockage appeared approximately 5 m east of that barrier. The original controller never made it back to lane_west and also failed the next two goals. At 1,000 s the logged route was still affected by 42 suspected drops with 365 rim cells. Seven of the drop cells carried enough contradictory evidence for an inspection request.

In a development replay of the inspection geometry from 900 s, the controller requested observations from 947.8 through 991.1 s. The 1,000 s snapshot showed no active drop or rim within 7 m and a route to lane_west. That waypoint was reached at 1,046.3 s with 27 cm error. This was an interrupted simulation using an earlier activation switch. It does not qualify a continuous take, a different mission or the integrated option. The explicit switch and fallback when an observation is unreachable require their own full run.

Use `python -m pytest -q mk3/autonomy/test_inspect_drop.py` for the geometry, stale support, timeout, activation and unreachable-viewpoint checks.
