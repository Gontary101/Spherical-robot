# The map in pieces: interface between slam/ and autonomy/ (agreed with autonomy on 22 Dec; built on both sides: `mapper.py`, `new_map` and `learner` in autonomy/stack.py; not run together yet)

Basis: the autonomy agent's proposal (cut at `Atlas.learn`, pieces of about 12 x 12 m with their own pose, grid drawn anew, rolling 48 m map never corrected).

**Two frames.** `odom`: what `lio.py` gives. Smooth, bends slowly, is never corrected; the rolling map, tracker, local planner, edges, stairs live here. `map`: the balanced poses of all keyframes.
A loop moves the pieces in `map` and gives a new `p2m`; nothing in `odom` moves. So the controller sees no jump: only the goal and the far field move under it.

**What slam gives** (own process; may be late, nobody waits for it)

| | when | what |
|---|---|---|
| `odom` | 10 Hz | pose, vertical in the body, `lost` = `LIO.lost()`: no scan has fitted for 0.3 s, or it is in somebody's hands or falling. **Stop on it.** |
| `mount`, `mount_ok` | 10 Hz, read only | 3 x 3 turn C of the LiDAR against its believed mounting (`mapper.Mounting`). While `mount_ok`, autonomy turns the LiDAR's points before anything else: x' = C (x - L) + L, L = optical centre in the body; the attitude in `odom` stays as it is. `mount_ok`: 6 s after half a turn on the spot, or after 60 s. From then on at most 0.33 deg wrong (tilt, 9 drives; half a turn at the start: 0.04 to 0.10 deg after 10 s). Estimated here and nowhere else. For the LiDAR only: the depth cameras' mounting is estimated by nobody |
| `p2m` | with every change | (c, s, tx, ty) as in `stack.py`, a number that counts up, and `sure`, three states (below): False (then there is no map pose, `p2m` = None), `"provisional"`, True |
| `prior` | when pieces moved more than half a cell (5 cm), at most every 3 s | the dict `stack.py` has already: `occ`, `cell` 0.1, `origin`, `step`, `closed`, `stairs`, `roads`, and new: `grade` (gx, gy per cell: rise over run in the map frame, mean over 0.5 m, nan where not seen), `t` (time of the newest scan in it) |

Both go over in one call that autonomy writes and slam only calls: `nav.new_map(prior, p2m, number, sure)`.

**What autonomy gives**: `learn(x, y, seen, closed, step, grade, t)` in `odom` coordinates, as `_rim` has it today, only not turned by `p2m` first. slam keeps it in the piece the robot is in (its keyframe is the anchor)
with first seen, last seen, times seen free, times seen closed. "Closed must have lasted 3 s" and "open again when seen free" stay autonomy's rules and are applied in `learn`.

**Pieces.** Cut by the way, not by a raster: a new piece after 8 m from the anchor or when the robot has turned up in an old one by a loop (then the old one is written on). Anchor = one keyframe. A piece is
stiff; only its anchor's pose moves. Where pieces overlap the newest that has SEEN the cell wins, so that a parked car that has gone disappears; `closed` and `stairs` given by people (rules) are laid on
top and never overruled by what is seen.

**Taking over.** New `prior` and `p2m` are taken together, at the beginning of a tick, and not while `on_edge`, `busy` or climbing (then after it, latest number counts). Not on a slope above 5 deg either. Then: new `Atlas` from the new prior,
autonomy's own closed cells of the last 5 s carried over, `jams` thrown away where the piece moved more than 0.3 m (autonomy does both), goal turned by the new `p2m`, `f.far` at once. If the goal moves by more than 0.5 m in `odom`, say so (`_say`), do not brake.

**Drops, edges and stairs never come from `prior`, only from the fresh rolling map. Where `prior` shows free ground and the rolling map a drop, the rolling map wins.**

**Not sure.** After switching on in a known map: `sure` = False until found (reloc.py). Only then it may drive to see more: in `odom`, at most 0.4 m/s and 5 m, never towards ground that is not seen.
`sure` = False during a drive (the track was cut: `LIO.anew` has grown, slam calls `Mapper.gap(sound, far)` with what `anew` says; from then on `Mapper.sure` is False and `p2m()` is None until the pieces are joined): it stops, a new odometry begins, and it goes on only when `sure` is True again or a person says so.

**The three states of `sure`** (asked for by the coordinator on 23 Dec)
- `False`: put down or carried and not found yet. As above: it stands.
- `"provisional"`: joined to the old map by one loop only, which says the same as the odometry's guess across the cut. There is a `p2m`. The robot drives at most 0.5 m/s and crosses no edge and no ramp on purpose (they never come from the old
  map anyway: it must have seen them itself). A cell closed in the old map STAYS closed, seen again or not (autonomy's reading, agreed). `prior["own"]` marks the cells seen since the cut; not used by autonomy so far. NOTE: the word counts as true in Python; ask `sure is True`.
- `True`: a second look, only with what was seen after the joining, says the same (tuning drive 151: after 2 to 3.5 m more). If it says something else the joining is taken back: `sure` = False again, `p2m` = None, `number` counts up, and only three
  loops can join it then. Tried with a joining put 1 m wrong on purpose: taken back after 3.2 m of way.

**Rules given by people** (`closed`: road beside its crossings; `stairs`; `roads`) live in the frame of the map they were drawn in. With a map made by the robot itself they must be drawn on that map once.

To be measured when built: time to draw anew (round of 360 m), goal shift at every loop, no collision and no stop caused by a correction in a full round.
