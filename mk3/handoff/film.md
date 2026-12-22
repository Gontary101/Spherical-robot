# Film: where it stands (22 December 2026)
**State.** `demo/film/render.py` renders whole 1920x1080 frames (192 samples, motion blur) on the rented T4 in slices of 18 min, fetches them, goes on after any stop. Measured: 57 to 60 s per frame, first frame of a slice 350 s, 4.0 GB on the card, 9.3 GB of 13 GB main memory. 2000 frames: about 33 h, 45 units.
Light from `layout.EXPOSURE/LOOK`. Pads fold over edges as in `out/pad_on_edge.json` (`touch.py`). People: hair strands, new skin (`people.py`, rebuilt at load). `verify.py` on the kerb take (24 frames): 0 overlaps over 1 mm.
**First step running:** 24 frames `t_kerb`: `FILM=$PWD/tools/film_kerb.json python3 render.py --shots t_kerb`, frames in `out/raw/final/t_kerb`; then `tools/clip.sh out/raw/final/t_kerb clip.mp4`. The recording is ignored by git; make it again with `tools/rec_kerb.py 7.5 1.2 -2.4 0.8 ../rec/kerbtest.json`.
Not in git: `film/assets` (people.blend, 236 MB; how to rebuild: ASSETS.md), `gpu.sh`, `c.sh` and the python environments in the scratch folder (paths at the top of render.py; tools/ use the same scratch path).
**Proposed shots, "The daily round", 86 s** (not built; all need recordings by the real controller, those marked * also the detailed world outside the square):
1 home, unfolds on the charger 5 s* | 2 passage 4 s* | 3 zebra crossing, waits for the car 5.5 s | 4 kerb, close 4 s | 5 people on the square, path drawn 5.5 s | 6 stairs 7 s | 7 top step, towards the camera 3 s | 8 what the sensors see 5 s | 9 cafe tables 4.5 s | 10 library desk, delivers 5 s | 11 bridge 4.5 s* | 12 hill, WIDE over the whole quarter 8 s* | 13 market lane, people 4.5 s* | 14 ball hits it 4 s | 15 rolls upright 4 s | 16 inside, exploded CAD 7 s | 17 home, docks 5 s*
**Open faults**
- WHEEL TEAM: beside the crown the printed skin lies at r 291, the edge reaches it after about 6 mm. In the kerb take it would have to bend 5.6 mm (pad 8.6 mm). Neither simulation nor pad calculation knows this contact.
- SIMULATION: 30 mm behind the kerb edge a wheel still sinks 9 mm on flat stone (EDGE_ZONE 50 mm keeps the soft law); flat ground gives 3 to 4 mm.
- Earlier claim "the robot does not climb" was my wrong scene set-up, not the controller.
- People: stiff sleeves, faces only good from about 4 m away. female-adult-14: arm touches body, not corrected.
- film.json still holds the old 14 shots with positions near the old stair foot (x 7.55, 7.1): derive from layout.py. finish.py: titles unchanged. Studio shot (exploded view) not reviewed.
**Next three steps:** 1. look at the 24 frames, clip, fix faults. 2. mesh the final body, run verify on every shot. 3. shot list agreed -> new film.json with event starts, record missions, draft of all shots, then the film.
