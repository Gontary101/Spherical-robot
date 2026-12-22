# Sky, light, distance and town (sky.py, town.py, facades.py, fronts/)
State 22 Dec, 10:52 UTC. All in mk3/demo/world; nothing depends on a scratch folder. town.py is the new town (J1 plus later repairs); it builds in 45-60 s.
- Seen in the joint render j1: fronts, sky, BIBLIOTHEK lettering, tower over the roofs. J1 took 22-25 s per picture at 64 samples (lead's figure); 192 samples and memory not measured by me.
- Changed since J1, built but NOT rendered: flower boxes sit on their own sills (before, leaves hung at the wall's corner), tower moved, plainer roller door, less broken render, shutters off the neighbour.
- fronts/ is made by `python3 facades.py` from three 16k panoramas that are not in git: `python3 assets.py --fronts` fetches them; address and SHA-256 are in ASSETS.md and facades.SHA256. Not needed for a build.
- Tools: town_studio.py (town alone, or only a .blend), check_pairs.py (which objects cut each other, seconds), measure_front.py (new front out of a panorama).
- check_pairs on the town alone, without far_*: 0 pairs. The town against the rest of the scene was last checked in J1 and is not at 0.

Open faults
- From J1: plinths stand 44 mm in the paving (n0, n1, cafe, se0-2, w0, w1); cafe side wall runs through south_wall (x 13.485); cafe roof x main_building (z 10.4);
  main_building x lobby_shell (x 20.16, y -5.0); awning strips of cafe and house_w1 (wind.valances cuts them out) touch each other and the front.
- Seen: black slit over the plinth of house_w0 (y -2.5, z 0.55), spotless plinths, green house too bright, red awning too clean.
- walls() (terrace and ramp walls stone by stone) builds but was never judged in a picture; ground.py still makes the old ones. Do not use both.
- fac_main, fac_n1, win_cob, win_green not yet read at full size for real names.

Next: 1. the J1 overlaps, black slit and dirt on the plinths. 2. judge walls(), then the lead calls town.walls(coll) instead of ground's.
3. joint picture at 192 samples (seconds, memory), then wet sills, drops on gutters, house numbers, comparison with photographs.
