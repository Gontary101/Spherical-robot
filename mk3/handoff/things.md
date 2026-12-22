# Interior and things (lobby.py, street_things.py, props.py, props_art.py)
State 22 Dec, 10:48 UTC. Everything needed is in mk3/demo/world; nothing depends on a scratch folder.
- Seen in the joint render j1 and good: ball, cabinets, bollards, cartons, German wet floor sign, cloth bag, walls, books, china cups.
- props.py replaces meshes of units.py at build time (units.BUILD); shapes.json and layout.py are not touched. chair21 wears a jacket, its boxes are in layout.WORN.
- `python things_studio.py out 960 540 32 'ball@0,0,0' 'a;-1,-1,.5;0,0,.1;50'` renders one thing alone; `python check_selfcut.py x.blend` finds prints that cut their own object (check_overlap.py does not).
- Needed before the build: `python assets.py`, `python prep.py` (step "art" makes the prints and the floor map).

Open faults
- Lobby is too dark at the common exposure of -0.25 (lamps 13 / 21 / 30 W in lobby.LIGHT); at +1.8 EV it looks right. Either about twice the lamps or an exposure of its own for the inside shots.
- Coat on the peg stood like on a person; made narrower at 10:46, compiled but neither built nor rendered yet.
- Reduced scene had 0 overlaps at 10:30, before that change to the coat and a change to the carton tape. The full scene was not judged by me.
- check_selfcut.py still lists places in bin0 (newspaper in the bag), desk_tape, board0 (0.08 mm), posters and lobby_fittings; the last two are meant to be so (print under the frame, pins).
- Not judged in a picture: table with crumbs, desk lamp light, umbrellas, jacket, parasol on the square.
- Not done: bicycles (grease, lock; a basket would need a collision shape), water marks on the awning (town.py), cafe set in 2k.

Next: 1. settle the light of the lobby in f_door and lobby. 2. Overlap check after the coat, view the coat and the table. 3. Compare each with photographs, then bicycles if a camera sees them.
