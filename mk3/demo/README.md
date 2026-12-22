# Demo: world, film, missions

| Folder | What |
|---|---|
| `world/` | The town as numbers (`layout.py` for the square, `quarter.py` for everything around it), its pictures (`build_scene.py` and its parts), its scans (`assets.py`, all CC0) |
| `campus.py`, `record.py` | The same world for MuJoCo, and recordings of drives through it |
| `film/` | Shots, people, captions, renderer |
| `cloud/` | Rendering on a rented GPU; `PROMPT.md` is a ready order for an agent on another computer |

## The larger world

`python3 world/quarter.py` checks for every leg of every mission in `world/missions.json` that a way exists that the robot can drive (0.8 m wide, no step
above 155 mm, no slope above 14.5 deg), and writes `quarter.json` and a map. State: 82 x 96 m, seven missions, the main round is about 370 m long.
**This is a plan.** Only the square in the middle is built in detail; the rest is ground, solids and places. The check is about geometry only: no
mission has been driven in physics yet.

![Map](world/quarter_map.png)

## What a game would need

Already fit for it: places, solids, height field, zones and missions are plain JSON; physics and picture read the same numbers; the scores are defined.

Still to do, in this order:
1. **Physics at the player's side.** MuJoCo exists for the browser; the robot's model can be used as it is.
2. **The controller.** It is Python and runs 500 times a second. It has to be carried over to JavaScript or C++ and checked against recordings.
3. **Pictures in real time.** The film takes its look from path tracing, many seconds per frame. A game needs baked light, fewer triangles and smaller
   textures; it will look good, but not like the film. Repeated parts are therefore built as modules with several levels of detail from the start.
4. **Play.** Steering by hand, sound, start and end screens, balance of the missions.
