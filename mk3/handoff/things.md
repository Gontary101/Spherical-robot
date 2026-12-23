# Interior and things (lobby.py, street_things.py, props.py, props_art.py, stalls.py)

## Now
22 December, 20:35 UTC. Finished, no owner at work. Lobby, street things, chairs, ball, posters, market stalls (`demo/world/lobby.py street_things.py props.py props_art.py stalls.py`) are part of the frozen town J8 (world.md, "Now"): do not touch them until the film is rendered. The points under "Open" that concern the joint checks are done since J4.
- Changed for J7 (23 December, by the lead): jacket on a hook, papers behind the desk, uneven rows of books (`lobby.py`, `props_art.py`), cloths of the three stalls and the two car covers from a cloth simulation (`drape.py`, shapes in `drape.npz`), stickers, cable ties and a leaning bicycle (`traces.py`). The old coat, scarf, bag and bell are gone.
- Changed for J8 (23 December, by the lead): the jacket has collar, pockets, cuffs and buttons (`drape.tailor`), a modelled telephone (`lobby.phone`), folds in the three cloths (`stalls.folds`), book labels at different heights, turned, torn, missing (`prep.books`).
- Build and look: the commands under "Now" in `world.md`; one thing alone: `cd mk3/demo/world && $P things_studio.py out 960 540 32 'ball@0,0,0' 'a;-1,-1,.5;0,0,.1;50'`.
- After any change: `python3 check_overlap.py`, `python3 check_pieces.py` (nothing may hang in the air) and `python3 check_loose.py` on a new build.
- Changed for J6 by the lead (parts that hung in the air): benches, bins, bicycles, bell, phone, trays, umbrellas, extinguisher, desk front, flowers and heather of stall 3, notices.

State 22 Dec, 15:00 UTC; the joint picture J2 is from 13:35, the stalls came after it. Everything needed is in mk3/demo/world; nothing depends on a scratch folder.
- Seen in joint pictures and good: ball, cabinets, bollards, cartons, German wet floor sign, cloth bag, walls, books, cafe table with crumbs, parasol. In J2 also: coat, chalk board with worn frame, lobby and door with the doubled lamps.
- props.py replaces meshes of units.py at build time (units.BUILD); shapes.json and layout.py are not touched. chair21 wears a jacket, its boxes are in layout.WORN.
- `python things_studio.py out 960 540 32 'ball@0,0,0' 'a;-1,-1,.5;0,0,.1;50'` renders one thing alone into world/out; `python check_selfcut.py x.blend` finds prints that cut their own object (check_overlap.py does not).
- Needed before the build: `python assets.py`, `python prep.py` (step "art" makes the prints and the floor map).
- Lobby lamps are 26 / 42 / 60 W (lobby.LIGHT), decided by the coordinator; inside shots get at most +1.0 EV on top (shot list, film/finish.py). The window side must stay the brightest.
- Whole scene J2: 503 objects, 0 overlaps; two gaps above 1 mm, both the awning valances (wind.py), none here.
- stalls.py: three market stalls in the lane and the building site in the passage. Fruit and stones lie as MuJoCo left them (stalls.json); only after a change of crates or kinds: `stalls.py --fruit`, then `python3 stalls_settle.py`. The price slates need prep.py step "art" again.
- Stalls tested in a reduced scene (lane, passage, stalls): 0 overlaps, no gap above 0.9 mm, nothing outside the boxes of quarter.py towards the free way.

Open
- Stalls: not yet in a joint scene, physics part of check_overlap.py not finished; foot plates, sand and setts behind the site fence have no collision shape (stalls.solids_wanted() gives the plates).
- check_selfcut.py still lists bin0 (newspaper in the bag), desk_tape, posters and lobby_fittings; the last two are meant to be so (print under the frame, pins).
- Not judged close up: jacket, umbrellas. Not done because no camera of the film shows them close: bicycles, water marks on the awning (town.py), cafe set in 2k.

Next: nothing planned. Further things only for a shot that shows them.
