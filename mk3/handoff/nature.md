# Nature and wind: handoff (22 Dec, 10:50 UTC)
State: `demo/world/green.py`, `wind.py` = version A, built whole in J1 (trees, planters, park, ivy, loose leaves, valances). It has no motion blur of plants.
`demo/world/nature_dev/green_new.py`, `wind_new.py` = version B, newer. Built and posed here in parts (planters, park, ivy; pose; leaf check), `wind.build()` of B never ran as a whole. To use it: copy both, as a pair, over green.py and wind.py.
B adds: crowns in clumps with gaps, no fern, lighter ivy and corten, sway cut to real size (p95 14-115 mm), plants stored at shutter open and close (motion blur by the node tree), pose 0.13-1.1 s of processor per frame, `python3 wind.py check [film.json]`.
`wind.py check` compares every loose leaf with the recorded robot, people and moved things at every half frame and writes fall_out.json; pose() hides those leaves. Tested on filmtest only; the real recordings do not exist yet.
Tools in nature_dev: `t1.py` test stage (spp 0 = no picture), `w_*.py` stages for it, `run.sh`/`runw.sh` (need the scratch scripts slot.sh/work.sh), `nw.py` on the GPU machine: cost per frame wind off/on and clip frames, `clip.py` mp4 from them.

Open faults (from J1):
- wind.build() must call `bpy.context.view_layer.update()` first: matrices of new objects are probably still identity, so clear_sprays (0 shoots) and the test of falling leaves against things (4 tracks) are not to be trusted.
- valance_0,1 stand 9-13 mm in house_cafe, valance_2 18 mm in house_w1: let them down until clear. The two cafe awnings overlap (town).
- ivy_terrace_runners hang 21 mm off the wall: take the wall by ray. ivy_park_runners 0.9 mm in pavement_far: end them above z 0.112.
- Ivy on the park wall reads as black lumps in shade: lighter, paler rims, ragged edge. Square trees: more spread of leaf size (downwards), 10-15 % yellow.
- Never measured: seconds per frame with wind, memory on the card (target at most +6 s). No clip yet. No comparison with photographs at full quality. Moving valances never seen.

Next: 1. these faults into B, build it whole, put it in place. 2. nw.py on the GPU machine: cost and clip (1280x720, 48 samples, every 2nd frame, 1.5 s from film time 12.5, walk view). 3. photographs c2, c3, c5, c6 against crowns, shade and bark; run `wind.py check` when the film's recordings exist.
