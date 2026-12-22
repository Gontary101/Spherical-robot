# Sky, light, distance, town (state 22 Dec, 14:30 UTC)
Files: demo/world/town.py (houses, square walls, distance), sky.py, facades.py + fronts/ (photographed fronts), town_quarter.py (market lane, passage, brick walls of park and yard), tools town_studio.py, check_pairs.py, measure_front.py.
Calls: town.build(coll), town.walls(coll), sky.build(coll), town_quarter.build(coll) after town.build: it removes house_ne2 and rebuilds house_se0 with the passage portal.
## State
- Square: in joint pictures J2 and J3 (wide) no open fault of the town that would stop a shot. J2: 0 overlaps in 503 objects (lead's check).
- Quarter: 0 crossings from my side against the lead's terrain (own check 14:23, 103 of my objects x 451). Only passage x cable_bridge remains, both belong to the lead.
- Backs of the library towards the park (x = 30): taken out, first draft was rejected by the user. No shot may look from the park to the houses; the garden walls stand there, behind them is nothing.
## Open
1. Lane and passage seen at 800x450 on the CPU only; joint picture of them at 192 samples is missing, and seconds and memory with the quarter are not measured.
2. Lane and passage lie in shade: they need about one stop more exposure than the square.
3. White dashes between the rows of setts (terrain.py lanes): bed under the setts asked from the lead.
4. No solid for the wall in the passage x 8.6-13.52, y -24.3 to -24.0 until quarter.solids() has "passage_wall_n" (lead has agreed).
## Next three steps
1. Judge lane, lane towards the street, portal and passage in a joint picture. 2. Overlap check of the joint scene with the quarter. 3. Wet sills and drops at gutters where a close shot shows them.
