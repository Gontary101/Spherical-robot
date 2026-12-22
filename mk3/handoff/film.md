# Film: where it stands (22 December 2026, 16:15 UTC)
**Tool.** `demo/film/render.py` renders 1920x1080 / 192 samples with motion blur on the rented T4 in slices of 18 min, fetches the frames, goes on after any stop: `python3 render.py [--shots a,b]`, the same command resumes; `status`, `stop`. It refuses a take with an old tyre law (`record.law()`) or whose loose leaves are not checked. Test second: `out/kerb_1s.mp4` (old tyre law, old world, test only).
**Shot list** `film.json`: 16 shots, 73.5 s, positions written with names of layout.py; `python3 filmspec.py` prints what is there, what is missing, and who comes nearer than 6 m to the camera. `ramp` is shown only while there is no recording `stairs`.
**Takes** `python3 takes.py` (kerb, ramp, push, unfold, getup; seconds each; low-level controller, full physics, tyre law 2). From the autonomy (`play.py --full --rec`, with path, points and grid) are needed: one recording `round` for wide, zebra, people, sense, cafe, desk, lane; from stairs: `stairs`.
**Wind** (`Breeze` in blender_film.py): place in the whole shot list = film time, so a late recording does not shift it. Only plants in the picture, or whose shadow falls into it, move; the rest is posed once. After every new build: fetch its `fall.npz`, `python3 leaves.py fall.npz` (not `wind.py check`). Clip `out/wind_trees.mp4`: trees sway independently, no jumps. wind.END = 66 s, but the lane shot lies at 66 to 70.5 s: no falling leaves there unless END is raised to 71.
**Pads** `touch.py` reads `out/pad_on_edge.json` (crown and rib, edge and flat). **People** hair strands, matt cloth, faces good from about 4 m. **Cover** satin.
**Before a shot is rendered:** `tools/view.py` (what hides or shades robot and people), `verify.py -- <shots> --every 12` on the scene that is rendered, then `--quality check --frames ::12`.
**Cost on J3, kerb shot:** see the last lines of this file.
**Open**
- Robot mesh `out/robot.glb` is from 09:56: make it again after the body freeze (`nice python3 cad/mesh.py`), then verify all shots.
- verify on J3 not yet run: my local scene is older, its square slabs lie up to 5 mm off the ground of layout.py.
- Football: arrives with 5.0 m/s, leaves with 1.0; a real one keeps about 3 (contact in campus.py). getup: cap and ring sink 7 mm into the ground on law 1, not checked again.
- Studio shots (home, inside, end) never looked at. Titles and lower thirds not checked with the new list.
Not in git: `film/assets` (ASSETS.md), recordings, `gpu.sh`, `c.sh`, python environments (paths at the top of render.py).
