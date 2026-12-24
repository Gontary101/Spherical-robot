# Guide route on the campus

This option changes only the staged guide in a fresh `follow_me` simulation. The historical mission remains available without the option. A trial on a changed actor route is a separate scenario. A recording made earlier retains every original intersection.

## Why the route needs a separate map

The robot's prior deliberately omits furniture that may move. Play previously used the same map to route its simulated guide. The collision filters keep staged people from pushing furniture. The loose-body overlap monitor therefore reports an intersection with chair 11 but can miss a passage through a fixed table. Neither contact avoidance by the robot nor replacing the robot controller can clear an impossible route of the guide.

In a seed 0 full-physics diagnostic of the first 20 s, the actor hit chair 11 at 8.8 s. The recorded guide centres sampled every 100 ms and interpolated on straight segments at most 20 mm long also intersect table 1. The minimum signed distance to its first solid was −451.8 mm with the furniture in its initial pose. This figure describes geometric overlap, not physical compression. This guide is absent from `daily_round`. The intersection of Person 3 with the same chair on that mission has its own [actor traffic study](actor_clearance.md).

## Optional simulation rule

Run these commands from the repository root with the simulation environment active.

```sh
python mk3/autonomy/play.py follow_me --guide-clearance --seed 0 --out /tmp/guide-score.json
python mk3/autonomy/play.py follow_me --full --guide-clearance --seed 0 --out /tmp/guide-full-score.json
python mk3/autonomy/check_guide_clearance.py
```

The guide starts 1.8 m ahead as before. Its separate copy of the occupancy grid adds the initial footprints of movable objects and the categories omitted by the survey. Each footprint uses the world-aligned box enclosing the collision shape. Each departure marks a 0.70 m radius around the robot's current centre before the usual Atlas clearance. Atlas still chooses the route, with the original slope and crossing restrictions. Intermediate grid points can be skipped only along a clear line. A blocked start, a blocked route or a destination out of reach fails explicitly.

The normal guide waiting, turning and yielding rules remain active. Occupied cells are bounded by their circumscribed circles. Each proposed 20 ms displacement is checked against nearby cells using the closest point on the segment. The usual 10 cm waypoint tolerance can cut a corner through a chair. The guide finishes approaching the waypoint if the shortcut is blocked. The score records the number of these holds in the `guide clearance` event. A hold can be abrupt and repeated holds can cause a deadlock. No furniture pose or actor identity is supplied to robot tracking. The robot's prior, shortest-route score, sensors, local proposals, actuator limits, loss timers and mission completion criteria remain unchanged.

## Independent geometry check

The checker evaluates the upright guide cylinder of radius 240 mm and height 1.74 m against the non-floor MuJoCo collision primitives. It fixes furniture at the initial poses and samples the nominal waypoint segments every 20 mm or less. It lists up to twelve closest solids with sampled gap below 299 mm. Later departures use an illustrative robot pose three waypoints back from the previous endpoint. A running mission uses its actual current position instead.

For the full campus geometry `034d62609b4b`, a nominal route diagnostic gave the following sampled signed distances in mm.

| Destination | Original | With guide map |
|---|---:|---:|
| Café | −449.6 | 80.0 |
| Bookshop | −323.6 | 31.8 |
| Lane west | ≥299 | ≥299 |
| Market | 10.0 | 117.0 |

The original bookshop route also intersects a bicycle by 307.2 mm. The small gap near the ramp wall on the alternative route merits a check on the actual actor track. This diagnostic omits unrecorded motion, animation, changes of furniture position and interactions with the robot or other actors. A new sensor-driven run and checks on its own recording remain necessary before using footage. Mechanical contact and filtered force limits still apply to every physical take.

## Cooperative scenario

For a separate scene, start a fresh run with `--cooperative-guide`. This includes the route check above. The guide starts on the side of the first destination along the initial forward axis, still at 1.8 m. A blocked start fails. A guide walking away at range d in metres caps its own speed at max(0, (3.32 − d) / 0.8) m/s. Beyond 2.6 m the guide also waits before a corner that breaks the direct clear corridor. These rules reproduce the staged cooperative guide used in development. They provide no information to the robot and give no assurance about following an arbitrary walker.

The mission event log records the initial position, time spent pacing and time spent waiting for the corridor. The counters may overlap. The original guide, `--guide-clearance` alone and unrelated missions keep their previous behaviour. The separate `--actor-clearance` switch controls the rest of the staged traffic.
