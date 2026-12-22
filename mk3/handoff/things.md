# Interior and things (lobby.py, street_things.py, props.py, props_art.py)
State 22 Dec, 13:35 UTC, after the joint picture J2. Everything needed is in mk3/demo/world; nothing depends on a scratch folder.
- Seen in joint pictures and good: ball, cabinets, bollards, cartons, German wet floor sign, cloth bag, walls, books, cafe table with crumbs, parasol. In J2 also: coat, chalk board with worn frame, lobby and door with the doubled lamps.
- props.py replaces meshes of units.py at build time (units.BUILD); shapes.json and layout.py are not touched. chair21 wears a jacket, its boxes are in layout.WORN.
- `python things_studio.py out 960 540 32 'ball@0,0,0' 'a;-1,-1,.5;0,0,.1;50'` renders one thing alone into world/out; `python check_selfcut.py x.blend` finds prints that cut their own object (check_overlap.py does not).
- Needed before the build: `python assets.py`, `python prep.py` (step "art" makes the prints and the floor map).
- Lobby lamps are 26 / 42 / 60 W (lobby.LIGHT), decided by the coordinator; inside shots get at most +1.0 EV on top (shot list, film/finish.py). The window side must stay the brightest.
- Whole scene J2: 503 objects, 0 overlaps; two gaps above 1 mm, both the awning valances (wind.py), none here.

Open
- check_selfcut.py still lists bin0 (newspaper in the bag), desk_tape, posters and lobby_fittings; the last two are meant to be so (print under the frame, pins).
- Not judged close up: jacket, umbrellas. Not done because no camera of the film shows them close: bicycles, water marks on the awning (town.py), cafe set in 2k.

Next: nothing planned. Further things only for a shot that shows them.
