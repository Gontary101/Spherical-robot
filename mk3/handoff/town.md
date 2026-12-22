# Sky, light, distance, town (state 22 Dec, 16:25 UTC)
Files: demo/world/town.py (houses, square walls, distance), sky.py, facades.py + fronts/ (photographed fronts), town_quarter.py (market lane, passage, brick walls of park and yard); tools town_studio.py, check_pairs.py, measure_front.py.
Calls: town.build(coll), town.walls(coll), sky.build(coll), town_quarter.build(coll) after town.build: it removes house_ne2 and rebuilds house_se0 with the passage portal.
## State
- Square: no open fault of the town in the joint pictures J3 except the upper library windows (white points instead of a bottom rail). Mended 16:08 in fronts/win_cob*, seen in a picture of the town alone, not yet in a joint one.
- Lane and passage: built, 0 crossings from my side against the J1 export plus terrain.py (16:14; what is left are kinds that check_overlap.py allows), selfcut 0 faults.
- The lead's edits of 15:29 and 15:44 in town.py (thin letters, ragged render patches, fix_tones) are in.
- Library backs towards the park (x = 30): taken out, the user rejected the first draft. No shot may look from the park to the houses.
## Open
1. Lane and passage seen only on the CPU at 960x540; the joint pictures (J4) at 192 samples are the lead's job in the queue. Seconds and memory with the quarter are not measured.
2. Lane and passage lie in shade: about +1 stop against the exposure of the square.
3. White dashes between the setts of the lane: need a dark sheet under "lane" and "passage" (terrain.py, lead).
## Next three steps
1. Judge J4 lane, passage. 2. Render WIDE again with the new windows. 3. Wet sills and drops at gutters where a close shot shows them.
