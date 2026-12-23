# HANDOFF: how to go on with this project

Read this first if you take over, whoever or whatever you are (a person, or an agent of any make). It needs no knowledge of earlier conversations and
no special tool: a clone of this repository, Python and a shell are enough. Sections 1 to 8 are written by hand at every milestone. Section 9 is put
together from the notes in `mk3/handoff/` each time the work is saved (about every 8 minutes while somebody works); where 5 and 9 disagree, 9 is newer.

**Hand-written part last checked: 23 December 2026, 04:26 UTC. Branch: `claude/pensive-bohr-u0sl8n`.**

## 1. What this is
GYRA Mk3, a delivery robot that is a ball of 629 mm when folded: two treaded half-spheres are the wheels, a slim body between them carries battery,
computer, cameras and a LiDAR on a mast, and two arms of 400 mm swing out fore and aft and stand on the ground. It drives, climbs kerbs and stairs,
gets up after a fall, finds its way through a town and carries up to 4 kg. Everything is in `mk3/`. `cad/ sim/ rl/ render/ docs/01-12` belong to the
older Mk1 and Mk2: keep them, they are the comparison.

The robot exists as CAD, calculations and physics simulation. **Nothing has been built or measured on real parts.** Every text must say so.

## 2. What the owner wants
Order: (1) a new, realistic and buildable design, far better than Mk2; (2) prove it; (3) new, more intelligent control; (4) finish everything;
(5) a photorealistic demo film. Later: a larger world with missions, perhaps a game.

- Nearly a perfect ball, densely packed, every part real and obtainable. Price does not matter.
- Physically possible in every picture and every simulation: nothing passes through anything, no motion made by hand.
- Causes are repaired, not symptoms. Elegant solutions before patches.
- Localisation by LiDAR SLAM with loop closure (loop closure is a priority) and object recognition are wanted.
- The robot may weigh a few hundred grams more than planned (owner, 22 December: 200 g do not matter): the limit is 35.7 kg as built, `M_ROBOT` in `cad/iface.py`.
- Write to the owner in French, plainly and briefly. The repository is in English.
- No pull request unless asked. No real brands, no recognisable people. Assets only under free licences that allow any use: the town is all CC0; the
  film's pedestrians are Rocketbox avatars (MIT), their walks come from the CMU motion database (free, with credit), the font is Poppins (SIL OFL). Lists: the two `ASSETS.md`.

**Honesty rule.** "100 times better" was the wish; never claim it as a whole. The final scorecard gives the measured ratio of every front, also where Mk3
is worse (top speed about 5.8 against 8.5 m/s). Tuning runs are not proofs: a proof uses frozen code and seeds nobody has looked at. Failures are reported.

## 3. Setting up on a new machine
```bash
git clone -b claude/pensive-bohr-u0sl8n https://github.com/Gontary101/Spherical-robot && cd Spherical-robot
uv venv -p 3.13 .venv && uv pip install -p .venv/bin/python -r mk3/requirements.txt      # simulation, CAD, localisation, recognition
export PATH=$PWD/.venv/bin:$PATH
```
- Finite elements (`cad/fea.py`) also need CalculiX (`ccx`); the packages are named in `mk3/requirements.txt`.
- Pictures and film need Blender 5.0.1 as a Python module (Python 3.11) and an NVIDIA card: `bash mk3/demo/cloud/setup.sh` installs it, fetches the scans (CC0, not in git), makes the textures
  and builds the town.
- One shot of the film on your own card, no rented machine: `bash mk3/demo/film/here.sh <shot>` (makes whatever is missing). Run from an empty clone on a T4 on 22 December: town, people, recording and frame came by themselves, about 6 minutes of
  downloads; only the robot's picture model `mk3/out/robot.glb` was given to it (made by the CAD, `cad/freeze.py` step "mesh").
- Weights of the object detector (not in git): address and checksum in `mk3/recognition/README.md`.
- Not in git either, all of it can be made again: recordings (`demo/rec`), pictures (`demo/*/out`), raw LiDAR scans (`bash mk3/slam/run.sh round 1`).

Quick checks that the clone works. The first call of each is slower, because numba compiles.
| command | what it shows |
|---|---|
| `python mk3/cad/test_motion.py` | assembly rules of the CAD |
| `python mk3/cad/calc_arm.py`, `calc_body.py`, `calc_wheel.py` | hand calculations; the last line counts the checks below their minimum |
| `python mk3/cad/calc_drop.py` | the frame in a hard landing; needs about 21 GB of memory |
| `python mk3/autonomy/play.py no_stairs --until 15` | the whole navigation in the fast (kinematic) simulation |
| `python mk3/recognition/test_recognition.py` | recognition |
| `python mk3/slam/test_slam.py` | localisation, two checks without data; with the folder of a drive four |
| `python mk3/stairs/test_stairs.py 2` | two climbs of the whole staircase in full physics (about 2 minutes) |

## 4. Where things are (`mk3/`)
| folder | content | start here |
|---|---|---|
| `cad/` | the robot as code: `wheel.py body.py arm.py`, calculations, checks, drawings, parts list, building guide | `cad/README.md` (contract), `cad/PRINTING.md` |
| `sim/` | `model.py`: the robot for MuJoCo with the tyre law; `worlds.py` | head of `model.py` |
| `control/`, `bench/` | low-level controller (driving, kerbs, getting up), its benchmark | `bench/lowlevel.py` |
| `stairs/` | climbing step by step | `stairs/cl.py` |
| `autonomy/` | perception, map, planner, missions; `tools/c5` is the last released controller | `autonomy/play.py` |
| `slam/`, `recognition/` | localisation; object recognition | their README files |
| `demo/world/`, `demo/film/` | the town (picture and physics from the same numbers); shots, people, renderer | `demo/README.md` |
| `out/`, `release/` | results of the checks; made by the final freeze run | `cad/freeze.py` |
| `handoff/` | one note per area, helper scripts in `tools/` | section 9 |

## 5. State and what is missing
| area | works, with numbers | missing before it is done |
|---|---|---|
| wheel | 111 calculated checks, none below its minimum. Drop on any point without yield: 0.22 m at 35.7 kg, 0.20 m with 4 kg (first yield at 0.226 / 0.206 m: that is all the reserve there is). 1,000 landings are calculated for straps, rim and snout, NOT for bearings and printed shell | `calc_room.py` on the final body: the last full run had two items just below their minimum (0.47 of 0.5 mm); the check was at fault, is corrected and repeated. Then "wheel frozen" |
| body | mast box on the ring between the drives, carries both bays, touches neither plate; no bulkheads. Drives, ring, box, mast and bays are one unit from the bench; `checks.py --full` 0 problems with 1,076 parts, 35.615 kg. Fine mesh (8 mm) after metal was added at four places (run `h8`, 22 Dec 23:45 UTC), frame part finished, nothing below its mark: mast box 2.54 (landing) and 1.75 (490 N on the mast), pan 1.67, lowest plate at the drawer latch's slot 1.18 and drive cover's M2.5 1.26 (all 1.15 asked) | `h8`, rear arm on its plate, trunnion left out: LC5 1.57, LC7 1.51, LC7b 1.27 (1.5 / 1.5 / 1.2 asked), nothing low, but the deck's bend was modelled as a sharp corner: to be repeated with its real radii. Front arm and LC8 still running. `sweep.py`: 4 violations (arm tubes against the pan's end when an arm runs into its rubber stop, 0.07 mm); the pan now ends at x 157.5, not swept yet. Battery at 31 g / 18 g: 1.41 of 1.5 in a first model. Then: landing calculated in time (the frame's 51 and 60 Hz may swing beyond the static load), battery, mast, drawers (next row), one corner of a window (side fall, plate alone 1.496 of 1.5), service order "deck out before the drives", LC8 at both arms with a finer patch, level fall with 5.0 kN on both hubs (5.2 with cargo; the ground feels 6.3); then "files are quiet", the wheel's last check, "body frozen" |
| arms | 105 checks at 35.7 / 39.7 kg, 0 below their minimum, with the case "a tip lands on a stair" (`cad/calc_land.py`): along the arm 600 N in front and 570 N behind (100 Hz, stairs' simulation; behind one wheel can take the whole tip force, smallest reserve: trunnion bearing 61902, 1.1 at 515 N); two accepted exceptions (`handoff/freeze.md`) | the bought rollers of the rear omni-wheels stop turning above 222 N and an ordinary climb puts up to 330 N on one wheel: own rollers (`omni_roller`, polyurethane on a bronze sleeve, 12 + 2 spare) are in the CAD, by calculation good for 389 N repeated on one wheel and 1,000 N once; press and wear test before the first stair (`cad/README.md`). Bearing 61810 inside the drive on the final plates (about 1.05 and 1.3 expected) |
| whole robot | about 35.2 kg, about 1,000 parts, no overlap on the last whole run (before ring and arches) | the freeze run, section 6 step 1 |
| driving | **Fresh count of c87 (23 Dec 01:28 UTC, seeds 800 to 811, nobody had tuned with them): edge 30 mm up 12/12, down 12/12, cable bridge empty 6/6, with 4 kg 6/6, all inside every limit at 15 and 100 Hz, largest share of a "never" 0.39, body never touched.** **Second count of c87 (seeds from 700, 236 runs, through 23 Dec 01:53 UTC):** edges 24/24, bridge 12/12, stops from 2 and 5 m/s 24/24, turning while driving and on the spot 84/84, standing and climbing on 5 to 20 deg 36/36, stands still 20/20; no fall, body never touched; turning on the spot on 5 and 8 deg 10/12 (seed 705 drifts 26 and 24 mm, mark 20); turning at 2 rad/s passes the "again and again" limit up to 3 times (planner: at most 1.5). **Slabs of 20 mm asked for at 1.0 m/s 0/24: slow as known (0.3 to 0.5 m/s), and up to 1.13 of a load that is "never" allowed: this block holds the release of c6 back;** the controller has to limit its own speed there (about 0.3 m/s), then the block again. Falls to be counted again as well. Before that: counted runs of controller "c6" (22 Dec, seeds from 700, masses 35.52 kg, tyre law 2.4), arrived / arrived inside every load limit: edge 30 mm up with a wrong map 12/12 of 12, cable bridge with 0 and 4 kg 12/12 of 12, falls from 0.22 m empty 20/20 of 20, stops from 2 and 5 m/s 24/24 of 24, turning up to 2 rad/s 84/84 of 84 (at most 87 N sideways, 90 allowed), slopes 48/48 of 48. **Missed:** edge 30 mm down 10/10 of 12 (stands on top for ever), falls from 0.20 m with 4 kg 20/19 of 20 (150 N sideways once), 24 slab runs of 20 mm all driven without a fall and inside every load, but at 0.29 to 0.43 m/s where 0.8 was the mark | c6 is NOT released. **The 40 falls may not be quoted as a whole:** in 4 of them the rims of the side plates touched the ground (next row); to be split by the body's pitch at the start. Side loads of this count are 15 Hz values; one fall had 150 N that way and 522 N at 100 Hz. So: limit across the arm at 100 Hz from `cad/calc_arm.py` first, then the same seeds again with loads at 100 Hz. "Edge down" is cured (drive and climber judged the same edge differently and handed it to and fro three times a second, which also reset the watch for being stuck): 12 of 12 on the old seeds. Queued on 23 Dec 00:50 UTC with c87, nothing else goes in before it is through: all driving blocks again with loads at 15 and 100 Hz, edges and bridge on fresh seeds from 800; they decide about the release. Slabs stay a stated limit (0.3 to 0.4 m/s; about 0.5 is the ceiling with these tyres, faster an edge gets 698 N of 600). **Found and cured in state c87 (23 Dec 00:50 UTC): a standing robot held a place in the MAP;** when the localisation corrected itself by 0.2 m it really drove 0.2 m at 0.25 m/s with the speed command at 0. It now holds against wheels, gyro and gravity (tuning, jumps and creeping together: flat 1 to 3 mm, slope and edge up to 34 mm in 20 s); told to stop with a tip in the air it puts the tip down where it is (before: rolled on up to 0.4 m). All counts before c87 had the fault; c6rc2 still follows a slow creep of the pose, c6rc3 does not. New block "stands still": 20 runs of 20 s with jumps and slow creeping of the pose, at most 60 mm. Rule: nothing below the planner may hold a place in the map. The candidate `autonomy/tools/c6rc3` may be used to look for faults, never for counted runs or the film. For c7: a signal "the wheels carry nothing" from real sensors (the localisation needs it), then kerbs of 100 to 150 mm: with a map 10 to 20 mm off the robot arrives, but the front tip runs into the face with up to 1,279 N (515 allowed); cure in test: arm up early, the touch of the tyres tells where the edge is. With a true map 8/8 at 100 to 150 mm. Tuning for c7 so far: "carries nothing" is true 0.08 to 0.16 s after both wheels are free; belly down in the air turned the body by about 100 deg in a fall of 0.22 m, to be checked: does the motors' torque-speed line act there. Lifted by hand the robot must stay still. Getting up: 1,440 N, leaning again at most 15 deg, no whirling **Slabs, cause found (23 Dec 04:15 UTC), candidate c93 = c87 + paving rule:** backing up at 0.5 m/s dragged the front tip, whose wheels lock backwards, over each edge (up to 689 N): now 0.25 m/s backwards near edges above 10 mm; at most 0.4 m/s on rough paving, tip rises from 7 mm. First 8 seeds: 0 "again", largest share of a "never" 0.56, 0.32 to 0.37 m/s. Counts (700 and 800, 24 each) and the check that the other blocks stay identical are queued; then c6 is released FOR DRIVING. **With c6 a fall ends the run:** 40 of 40 get up, but with up to 2,242 N (pitched to 30 deg) and 3,819 N (more) on a wheel against 2,180 once, and it leans again in 26 of 40; getting up is c7's (first law: 916 to 1,516 N, needs 1 to 2 m of room). **c6 trusts the way it is given:** in the old yard 217 c5 and c87 both fall twice, on a ramp's side of 40 and 82 mm taken slantwise, which the map showed; c7 must stop and report "not passable" instead. c7's order: turn in the air, not passable, getting up, kerbs |
| level fall | **Found 22 Dec 23:36 UTC by the count of falls:** the body's rim (r 287) lies 10 mm inside the tread's crown (r 297), and when the ball lands on both wheels at once (axle within about 7 deg of level) the body sinks 15 mm at 6.3 to 6.5 kN a wheel (0.22 m). The rims of the side plates then hit the ground, from about 0.05 to 0.07 m on, but ONLY if the body is pitched by more than about 36 deg: upright, the flat belly has 114 mm of room | **Decided: no change of metal, tyre law 2.4 stays.** A stiffer crown was calculated (`handoff/wheel.md`): it costs weight, 57 g and all counted runs, or height. Instead (1) the controller turns the belly down during the fall (c7), shown as a sweep over pitch and height; (2) the limit is stated in `cad/README.md` and `cad/PRINTING.md`: upright within 30 deg, or landing on one wheel, 0.22 / 0.20 m; both wheels at once while tumbled or switched off 0.05 m empty, 0.04 m with 4 kg, without reserve. A hit from 0.22 m that way bends a side plate for good (estimate): the frame has to come apart. Falls are counted again after (1), body contact is a mark. **Calculated on build h9a (23 Dec 03:30 UTC, whole frame, 598,000 nodes): NOT through.** Side plates 9.7, ring 7.9, drive housing 5.7, mast box 4.4, but beside the new bend notches of pan and deck, where the flange ends over a bonded strip: pan 799 MPa (axle level) to 1,388 (2 deg off) of 193 allowed, deck 74 to 266. The one-wheel falls and the hit on the rim, which passed on h8, are low there too (pan up to 1,414, deck up to 540), so the cause is the drawing change h8 to h9a; how much of it is the mesh (a wedge of zero angle) is being tested on the end piece alone. Cure in work (h9b): strip clear of the bend, round relief, round flange end; judged at the true radii once two meshes differ by less than 5 % |
| modules in a landing | **Second fault of the design, found 22 Dec 23:45 UTC:** battery, mast drive, drawers and small modules were judged at 5 g. The landing calculated in time (23 Dec 00:55 UTC, coarse mesh, 0.22 m) gives 45 to 62 g along the radius and 36 to 72 g sideways at the modules, by their own frequency (table in `handoff/body.md`); the frame itself holds (lowest: pan 1.30, 1.15 asked). Drawn already: battery posts, rubber stops for the lowered mast, drawer lock with two 6 mm bolts. So "0.20 m with 4 kg" is proven for wheel and frame ONLY | every module at the load of its own frequency (15 % either way). Battery 1.5 asked: at the new loads posts and holders come to about 1.35, so the cells get bonded into both holders and the frame's corner a real radius. **Drawers now carry 1.5 kg each, the bay behind 1 kg** (4 kg in all as before). State of 23 Dec 01:45 UTC on build h8, still LOW: mast rack 0.61 and servo 0.65, belt panel inserts 0.67, rear bay with 2 kg 0.48 (1.15 asked), thread of the battery post 0.96 (1.5 asked); cures go into build h9. The loads come from a tread without any loss; judged will be with a rebound of 80 % (a ball test on printed pads in the printing guide checks it), both other values printed beside it. The level fall has not been calculated yet, it runs first on h9. Vendor's shock rating beside LiDAR, cameras, computer, drives. Weight from the CAD 35.686 kg, 35.7 is the end. `freeze.py` says NOT FROZEN until every line with "low", "violation", "not proven", "accepted" and the like has its reason in `handoff/freeze.md` **h9a (23 Dec 03:30 UTC, loads still from the coarse mesh): all modules hold at 80 % rebound, without loss and at 64 %;** lowest belt panel R 1.20, rear bay wall 1.29, servo 1.32 (now an STS3250), rack and pinion 1.33 (1.15 asked); battery thread 0.93 before its steel inserts, to be run again. 35.692 kg, 1,122 parts; `--full` and sweep not run on it. No shock rating stated by the makers of LiDAR, depth cameras, drives, servo, speaker, stop button: "not proven", drop test in the guide |
| stairs up | **First proof (22 Dec 22:00, commit d571fa5, seeds 13000 to 13199) missed its marks:** 97 of 100 to the end (98 wanted), 88 inside every limit (90 wanted). Its safety part passed: friction 0.3 to 1.0, 30 runs, 16 up, 14 refused, none rolled back; in all 200 runs no roll back and no touch of the body. Soft end of the tyre law 29 of 30, stiff end 30 of 30. Stopped on the stairs: 9 of 9 stay 60 s, 5 of them with motors off | force along the arm when the rear tip lands: up to 1,107 N (100 Hz), 515 proven. Cause: the controller counts the rear tip as standing while it is 15 to 35 mm in the air. Repaired; also cured: hard stop near the top (braking without enough speed), waiting for ever at the last step, the front tip under the next nosing, and **a fall when the pose jumps** (0.2 m: 6 of 6 fell; the climber now takes the pose once and counts its own way; 28 of 28 good). Third rehearsal (23 Dec 01:00 UTC, seeds 15700 to 15919, masses 35.52, all limits): usual mixture 99 of 100 to the end, 97 inside; soft tyre 30 of 30 and 28 inside; **stiff tyre 27 of 29 and 25 inside, 27 wanted**; low friction 16 up, 14 refused, none rolled back; jumps and creeping of the pose 20 of 20, no fall. Two bad ones on slippery ground (friction .65): one hard stop, one rolled back 5 steps: the robot was already over the edge, or 3 deg before it, and its own rules cut the drive or sent it back. Cure being measured: in the last 20 deg the wheels always carry it over the top, no going back unless it really rolls back. First result (friction .60 to .68, 23 Dec 01:50 UTC): no clear gain, inside the limits 49 of 56 against 47 with the usual load, 43 of 50 against 47 with 4 kg (the wheels push the nose too high and the body lodges on the nosing); variants that let go earlier are running, **root found (23 Dec 01:55 UTC): by TRUE friction 6 bad climbs of 227 below .68, none of 376 above; the robot's grip test does not see it, because it assumes 2 kg of cargo and reads up to .07 too high with 4 kg.** Decided: make the test independent of the cargo (acceleration at the moment of slipping), then refuse below .66; marks changed before the proof, after the rehearsals: refusals are counted by true friction, at most 3 % from .75 on, and climbs are drawn until 100 / 30 / 30 are begun. Next: rehearsal on fresh seeds with every mark met; then commit and the second proof on seeds from 14000 on plus block D (20 climbs with jumps of the pose, 0 falls), marks in `handoff/stairs.md` |
| stairs down | tail first: 8 of 10 to the end, 1 of 10 inside every limit | training; may come after the film. Closed for the planner |
| drop-offs | controller c5, tuning, no physics, with a pose that slips as the localisation's does: 0 over the edge in every run (1 m and 150 mm). Hard case seed 72, 18 runs per height (23 Dec): nearest foot under 0.20 m in 1 run, more than 3 turns back in 4 and 6, judged anew more than once in 6 and 6: none of the three marks met. The cure of 22 Dec ("no ground seen = closed") broke the worlds with failing sensors (38 of 52 passed) | **"ground is missing" (rays go through the place where it must be: closed) and "nothing is known" (no ray could tell: slow, look, feel with the front tip) are being kept apart in the map**; drops and sensor faults must pass with the same code. Then counted runs, 30 for each height, in full physics with c6 |
| missions | nothing counted. **Gate for people** (last step before the controller, for every behaviour): cases 0 to 99 of 200 passed, 0 with own motion towards somebody below 0.25 m; costs 1.1 s on the mean with 6 people. Found by it: somebody who walked slowly straight at the robot was not tracked at all (cured). Somebody who has never moved in its sight is a post to the LiDAR: a limit, only recognition can name them. Fast simulation with code before the gate: time trial, night watch, first aid passed; no stairs, daily round (18 of 20 steps) failed; round in full physics 14 of 20 steps, no touch, no fall, then its machine was lost | first the drop-offs line above, then cases 100 to 199, all seven missions with one code state, stop on `LIO.lost()` and `Mapper.sure` (test: carried 5 m, set down turned); "daily round" in full physics with c6 (half of the film comes from it) |
| localisation | six of seven counted test drives (frozen, once; 176 to 404 m): drift 0.18 to 0.29 % over 100 m, tilt after 20 s 0.15 to 0.45 deg, at most 0.79 later (1.33 while the robot fell over and got up); loops: 0 false of 472, also with an odometry made 1 and 3 % worse; end error 0.11 to 0.42 m before, 0.02 to 0.10 after (three of the drives); 20 s without any scan at 1 m/s: 0.40 m. Start with half a turn on the spot. Carried by hand and not told: noticed in 0.3 to 0.6 s and the track is cut (one tuning drive, six events) | drive 114; joining again after a cut (failed in the tuning drive, changed, not tested), then the count on fresh drives: 12 carried cases, 60 min of ordinary driving; streets that look alike; finding itself again in a known town; the map for autonomy. The robot fell twice in the scripted drive 217 at 48 to 52 s, with the old controller c5: control repeats that stretch with c87 **Jumps of 10 to 23 cm explained (23 Dec 04:10 UTC):** through a gate the robot sees the far side of a wall it knows from the near side, and the registration pulled the pose over by the wall's thickness. `slam/faces.py` keeps the two faces apart: 15.9 to 2.3 cm at that gate (one place, one drive so far). This makes VERSION 2 of the filter: the seven counted drives stay with version 1; version 2 is shown beside it on them (drives known) and counted on 251 to 254 only. 114, version 1: 718 m, 0.20 % over 100 m, loops being computed. Finding itself in a known map, first tuning run: 27 tries, 13 sure and right, 0 sure and wrong, 14 not sure |
| recognition | day 40 m: 0 false entries, 9 of 10 people, 7 of 7 balls. Night 20 m: 8 false people (bollards); passing bollards at night takes 1.30 times the time without names (seed 0; 1.3 is the mark). A name can never take an obstacle away: compared at every planner call, must be 0 | **a tuning run of "follow me" touched a person (seed 1, 94.8 s); explained, and it concerns EVERY mission:** the behaviour "no progress: making room" asked for up to 0.50 m/s forward with a person 0.9 m in front, because it takes its direction from the map and the map leaves people out; LiDAR and planner had the person, the names were not to blame. Cure (`autonomy/`): one gate as the last step for every motion of every behaviour, rule and test in `handoff/autonomy.md`; no counted mission before it. Withdrawn: "the tracker puts people 0.16 m too far away" (two frames were compared). The replay of the touch with the gate on: 0 touches (switched on only half a second before, the person walks into the standing robot). "Follow me" with names, tuning seeds 0 / 1, with the gate (23 Dec): right 56 / 79 % (before the gate and tonight's repair 74 / 84), neither arrived, 27 s behind a wrong person, 0 touches: its chain of rules is being replaced by one belief "which track is the guide" (motion and clothing); one round of rebuilding, one of repair, then it is in or out. The same without names (23 Dec 03:20 UTC): right 74 / 71 %, wrong at most 1.1 s, neither arrived either, nearest 0.51 / 0.32 m, 0 touches: the old chain of names brought nothing. The new single belief passes its small tests (64 random worlds: right 97 %, somebody else 0.2 %, 3 worlds under 80 %); **first two full drives with it (23 Dec 04:05 UTC, tuning seeds 0 and 1): right 89 / 89 %, both arrived (97 and 115 s), somebody else 0 / 1.8 s, 0 touches.** With clothes right in only 65 % of looks (the measured 87 % come from 7 artificial people): somebody else 0.8 %, nobody 11 %; everybody dressed alike: 2.0 %. Six seeds with, without, and with the true guide given are running on one copy; in or out by them. Bollards at night on newer code: seed 0 through in 188 s without names, with names neither seed in 200 s, 101 s of standing: **names stay off in missions until that is cured.** Then "follow me" on seeds 10 to 17 with the marks 0 touches, at most 3 s with a wrong person, right 80 % of the time, 7 of 8 arrive; under 65 % on the tuning seeds these are not spent and it stays out of the film. Then "lost ball" |
| town | **J6 is the film's scene** (22 Dec, commit 8b5924b, packed scene sha1 ce800897e80c4f71414fbb81e2e5800b00904d91): picture and physics overlap nowhere, 80,457 pieces rest on something (1 mm lying, 3 mm fixed), no opening seen by a film camera (J5 had 16), leaves and grit as in J5. Only one collision box differs from J5 (a poster), and two takes of 9,000 steps follow the same path to the last bit, so recordings made with J5 stay valid | **blind test failed (23 Dec 01:20 UTC): a fresh reviewer told all 10 of our views from 12 photographs, 82 to 98 % sure** (`handoff/blind_test.md`: table, five tells, how to repeat it). So do not call the town photorealistic. A last round J7, pictures only and no collision shape changed, is being made: stone with a history, cloth by simulation, things left by accident, glass and puddles; then a second blind test, aim four of ten taken for photographs. Frames from an empty rented machine: done (`handoff/tools/bare.sh`), the ready-only version was rehearsed on a running machine only. `check_holes.py` again whenever a film camera moves: 16 places stay open where none looks, named in `handoff/world.md`. The cheese shop is good as a background only J7 state 04:00 UTC: car covers, jacket, table cloth done by simulation, tote bag out; walls, ramp, puddles, panes, shelves in the code, sheet J6/J7 to come (Colab gave no L4 since 03:19, a T4 does the drafts) |
| film | 15 shots, 74.7 s, 1,793 frames. Card: an L4 needs 23 s for a town frame where the T4 needs 62 (2.73 against 1.32 units an hour, a quarter fewer units); from an empty machine to pictures 9 min 17 s (`handoff/tools/bare.sh`). Hours for the whole film on it: from the first real frames, about half of the T4's 31 to 36 by estimate. Drafts of kerb, ramp, push, home and inside are approved; the workshop is final. Every take is refused by program if the body touches the ground, a wheel gets more than 2,180 N, an edge of 18 mm is taken faster than 0.4 m/s or a caption with a number is not true in the recording | everything final, see section 6 step 6. `getup` and `kerb` need controller c7 (getting up lands with 2,432 N on one wheel and leans back to 27 deg today), all others c6 |

## 6. What to do, in this order
1. **Freeze the robot.** When body and wheel notes say "frozen": commit, then `python3 mk3/cad/freeze.py --jobs 2` (a few hours; 8 cores are better). All
   steps must pass on one commit. Then `--copy`, look at guide and drawings, commit `mk3/out` and `mk3/release`. Details: `handoff/freeze.md`.
2. **Release controller c6 without high kerbs.** No mission needs a kerb above 50 mm (planned with every limit from 0 to 200 mm; at 0 mm only the daily round gets longer), so high kerbs can wait. What the missions meet: planks and a lowered kerb of 30 mm, and a cable bridge (45 mm, flanks 17 deg). `Caps.kerb_mm = 35` and the cable bridge as a slope.
   Conditions, on fresh seeds, with the CAD's masses in `sim/model.py`, every run inside every limit (section 8): 24 slab runs, edges of 30 mm and the cable bridge with a wrong map (50 mm still overloads the front tip: 962 N, it waits for c7), slopes, falls 20 + 20 on
   level ground, stops from 2 and 5 m/s, turning (83 N sideways on a tip was seen while turning on flat ground, 90 allowed). Copy it as a snapshot `autonomy/tools/c6`.
   Kerbs of 100 to 150 mm come with c7 (arm up early, the touch of the tyres gives the edge's place); only the film's kerb shot and a part of the benchmark need them.
   The first count (seeds from 700) is judged in section 5: edge down, one fall with 4 kg and the slabs' speed were missed. Edges and bridge are counted again after the cure, seeds from 800.
3. **Proof runs with frozen code and fresh seeds,** seeds and commit written down before the start: stairs; drop-offs, 30 for each height; 100 slab runs; kerbs, 300
   starts; falls from 0.22 / 0.20 m; the benchmark (`autonomy/bench.py`, seed block 7000, never used so far) for Mk3 and Mk2 on the same seeds.
4. **Missions in full physics:** daily round first, recorded for the film (`play.py --full --rec`), then the other six.
5. **Localisation and recognition** to the points in section 5. They may finish after the film; the film must then not claim them.
6. **Film.** A shot is rendered only when it has: a recording made with the released controller (c6; the kerb shot c7), tyre law and masses, inside every load limit; the leaf check; the step check
   (`film/steps.py`: every body moves exactly as its speeds say, no jumps); `verify.py` without a violation on the frozen robot and town J6; a draft somebody has looked at. `render.py` refuses
   anything else. How: `handoff/film.md`. Stairs only with the proof done, otherwise the ramp; without c7 the lowered kerb (`kerb_low`) instead of the kerb; the caption says so.
7. **Finish:** `docs/13` with the honest scorecard of every front, `README.md` with Mk3 on top, final push, report to the owner.

## 7. Numbers and decisions that hold
- Loads on a main wheel: edge 600 N in every climb, 820 N once; flat 1,440 N repeated, 2,180 N once. Front tip: 383 N on one wheel in every climb, 515 N for a moment; rear tip 383 N. Sideways 80 N
  aimed at, 90 N allowed (115 N, seen on slabs, is NOT proven: the bearing inside the arm's drive would come out near 0.9 by hand). Body and arms never touch the ground. Overlap in the contact of a tip at most 0.15 mm.
- Slopes: across at most 5 deg, straight up or down at most 12 deg, turning only up to 5 deg, no waiting on more than 5 deg near people.
- Edges up to 35 mm only (`Caps.kerb_mm`), until c7 proves more inside every load limit; no mission needs more. Turning: 2.0 rad/s up to 0.4 m/s, 1.5 rad/s from 0.8 m/s on. Stairs up only; none with open risers; the front depth camera must see, otherwise the robot
  waits and stays standing on the stairs and calls for help (`c.gave_up`); it cannot go back down by itself yet.
- Drops: one law for feet and tyres, 0.20 m reserve, growing with the time since the rim was last seen. Own scan matching stays off.
- Start: unfold, mast up, stand 2.5 s, half a turn on the spot, only then begin the map (it separates the accelerometer's offset from a tilt: at most 0.50 deg after 20 s in four
  starts, 1.19 without). Works in `slam/`'s test drive; still to be put into the start of `autonomy/`.
- LiDAR mast: up (0.72 m) whenever the robot drives, climbs or works; down as a ball, while unfolding and getting up. In a sideways fall its head meets the
  ground in 9 of 48 falls; rods in 7075-T6 stand about 0.8 m/s and 21 mm (by hand), so 7 of the 48 bend them. They are a spare part (about US$ 22 the two), and the robot can then not
  see far: it must stop and call for help. Kerbs, slabs and pushes with the mast up give the same results as the older tables with the mast down (12 runs each).
- Recognition only adds caution: a name never takes away an obstacle. "Follow me": if the person is lost, stop and look, never take the nearest one.
- Odometry in the missions is an error model on the true pose, with figures measured on the filter in `slam/`; the filter itself is not linked in yet. The slip beside
  a lone wall (72 mm in 10 s) or on open ground (160 mm) is not in the model yet: it must be before the counted drop-off runs.
- Film: mist 0.8 outside, 0.6 in the library lobby, none in "wide" and in the workshop, a mist picture of its own for every other frame (the frames between take it from their neighbours; checked round moving things), for every frame in "desk", and none at all in shots with the sun behind the camera; noise threshold .03; at most 75 s a frame on a T4.

## 8. Traps that cost time
- **Old numbers.** Results from before a change of tyre law, controller or world are void. Results with dates before 22 December, 16:00 UTC: check first.
- **Same versions, same digits.** With MuJoCo, NumPy, SciPy and numba as in `requirements.txt` the physics repeats to the last digit on different machines.
- Seeds that are kept for a proof ("follow me" 10 to 17, benchmark block 7000) must not be run or looked at before the code is frozen.
- Glass is solid for the simulated sensors; in reality they mostly see through it.
- `demo/world/prep.py` must never rewrite `setts.npz`: another decoder gives other digits, and every recording would be void.
- **Masses.** `sim/model.py` still runs with 34.65 kg; the CAD has 35.23 kg. The CAD's masses become a fixed, named table in `sim/model.py` before the counted runs of c6; the CAD's final run only
  compares itself with it. Until that is done: `mk3/out/mass_properties.json`, as soon as it exists, silently changes every simulation.
- **Short blows on a tip are judged at 100 Hz, lasting loads at 15 Hz** (22 Dec 23:50 UTC, from `cad/calc_arm.py` and `calc_land.py`; one tip, both wheels together). "Again and again" may be passed
  at most once in a run (climb, course, mission), "never" not at all. Sideways: 260 N (95 N m at the root) again and again, 520 N (190 N m) never, provisional until the side plate and the drive's bearing
  are confirmed. Across the arm in its plane: 350 / 420 N (480 / 570 N while the motor holds with 60 N m or less). Along the arm: 600 N in front, 570 N behind, never. The 15 Hz limits below stay beside them.
- **People:** free distance between the outlines above 0.45 m when faster than 0.3 m/s, above 0.25 m at any speed, looked ahead 2 s; below that the robot stands or only moves away. Every motion goes through one
  gate that knows people, moving things, map and drops, and the low level moves by itself (backing off when stuck, getting up) only as far as that gate allows.
- **"Arrived without a fall" is not a success.** A run counts only inside every limit: tip along the arm 383 N repeated and 515 N once, 90 N sideways, wheel on an edge 600 / 820 N, on flat ground 1,440 / 2,180 N,
  no contact of body or arms but with their tips. Two columns in every table: arrived, arrived inside every limit.
- After any change to `sim/model.py` (law), CAD or world, film recordings and checks start again. Freeze first, then record.
- A robot that drives by a given map must be tested with a WRONG map (edge 20 mm off, 4 to 5 mm noise): most hidden faults came out that way.
- The helper scripts in `handoff/tools/*.sh` contain paths of the container they were written in (`/tmp/claude-0/...`). They serve rented Google Colab machines and
  are not needed: every command also runs on one's own machine. A rented machine can vanish at any moment (one did on 23 Dec 01:35 UTC, with a count of three hours): write results line by line and copy them home (`KEEP=` in cpu.sh). To use them, change the paths at their head and sign in to Colab with the owner's account;
  credentials are never in the repository.
- Rented machines cost the owner's units: 166 were left on 23 December 03:20 UTC, 80 are reserved for the film. Stop machines nobody uses. At most three at once. Prices an hour, as measured:
  CPU with much memory 0.26 (8 threads, 50 GB, `colab new -s <name> --high-mem`), L4 2.73 (12 threads, `--gpu L4`), T4 1.32, V5E1 3.43 (24 threads, 47 GB, `--tpu V5E1`; worked once on 23 December, given back: 13 times the price of the CPU machine for 3 times its threads). V6E1 and G4 were never obtained.
- Never end processes by name pattern; other people's jobs may match.

### If several agents work at the same time
One area, one owner; others ask instead of editing. The owner keeps the note `mk3/handoff/<area>.md`, whose section `## Now` (at most 15 lines) says: works, running,
next, blocked by, and the one command to go on. One agent leads: it decides limits, order and releases, and is the only one to commit. Numbers travel with
their conditions (how many runs, which seeds, which law). When something was wrong, say so and withdraw the number.

## 9. Live: the section "Now" of every note
<!-- live:start -->
### wheel (`mk3/handoff/wheel.md`, changed 23 Dec, 00:16 UTC)
Changed 23 December, 00:20 UTC. **Not frozen:** the design of the wheel is finished, its last check waits for the body.
- **Works** (calculated, nothing measured): `calc_wheel.py` 111 checks, 0 below their minimum, at 35.7 kg and 39.7 kg with cargo. Drop on any point without yield: 0.22 m empty, 0.20 m with 4 kg
  (first yield 0.226 / 0.206 m, frame taken as rigid). Straps, rim and snout stand 1,000 such landings; bearings and printed shell repeated: not calculated.
- **Limit:** on both wheels at once only with the body upright within 30 deg; tumbled or switched off 0.05 m, because the rims of the side plates meet the ground. Decided, no metal (reasons below).
- **Room round the wheel** (`calc_room.py`, body as of 18:44, frame as of 19:30): 1.26 mm or more in use (1.0 asked), 0.68 in a side blow of 400 N (0.5 asked), battery 1.77 and arches 1.68 in the
  landing (1.0 asked). That run had 2 items below their minimum: plate_L/R against the wheel's edge ring in the landing, 0.47 mm (0.5 asked). Cause: the check left out the bearings' play. Corrected;
  the 4 worst landings repeated: 0.66 mm. Forces with the correction, all pitches, nominal shell: 683 N on the rim, 0.82 mm of the strip left (0.5 asked), inner bearings 20.1 of 20.4 kN.
- **Waiting:** `calc_room.py`, because the body's plates change first. Adapted to the new body (mast box and bays hang on the ring between the drives); tried on a coarse mesh, it runs.
- **Next:** when the body is final, `calc_room.py` on it, the first run of the corrected check over all landings. 0 below their minimum: write "wheel frozen" here.
- **Blocked by:** the body (`body.md`). It is changing how the mast box is held; that changes holes, pockets and stiffness of the plates, and the check takes all of that from the body's files.
- **To go on:** `python3 mk3/cad/calc_room.py` (25 minutes on 4 cores, 10 GB); the last line must be `0 below their minimum`.

### body (`mk3/handoff/body.md`, changed 23 Dec, 03:34 UTC)
Changed 23 December, 03:45 UTC. Not frozen.
- **Build h9a:** 1,122 parts, 35.692 kg, centre of mass 20.6 mm below the axle, `checks.py body` 0 problems (`--full` and `sweep.py` not yet run on it).
- **h9a FAILED the level fall (`calc_drop.py`, `LEVEL`), at the bend notches:** where the flange of pan or deck ends beside its notch, over the bonded strip. Pan 799 MPa with the axle level, 1,388 with it 2 deg off; deck 266 MPa 2 deg off
  (193 allowed / 1.15). The one-wheel falls and the rim's edge are low at the same places (1,414 and 540 MPa). Everything else in the level fall with the axle level: plates 9.7, ring 7.9, drive housing 5.7, mast box 4.4.
- **In work:** new ends of the sheets (`body.bent`, `body.end_strips`): round relief of 2.5 mm radius or more, strip clear of the bend. Tried on the end piece alone first, refined until two meshes differ by less than 5 %;
  a frame run only when the end piece holds 1.5 times the force the frame puts there.
- **Holds on h9a (landing of the coarse mesh):** all modules, `calc_modules.py table`, judged at 80 % rebound of the tread and the same at 100 and 64 %; lowest: rear belt panel 1.20, wall of the rear bay 1.29, mast servo 1.32 of 1.15.
- **Not yet proven:** battery rows with the steel inserts, drawer at the new loads, landing on the fine mesh, arms on their plate and `--finer`, `calc_plate.py`, `calc_arm.py`, `calc_body.py` after its last edits.
- **Decided:** cargo 1.5 kg per drawer and 1 kg in the rear bay; battery 1.5, all other modules 1.15 against yield; robot at most 35.70 kg; bench test of the arm's root 80 N m.
- **To go on:** `calc_drop.py --only=frame` (needs 41 GB if all loads are solved at once; it now solves them in blocks).

### freeze (`mk3/handoff/freeze.md`, changed 23 Dec, 03:49 UTC)
Changed 23 December, 00:28 UTC. **Not run yet as a whole:** it waits for "body frozen" (`body.md`) and "wheel frozen" (`wheel.md`).
- **Rehearsed on 22 December on the rented machine, body of 20:55** (mechanics, not results): commit out of git, build (1,055 parts, 35.23 kg), test_motion, wiring, bom, to_sim, packing, drawings, mesh passed;
  results back; second call after the folder there had been deleted; `--table --copy` into a clone; the order in which all 24 steps start, with dummy steps on 8 and on 2 cores.
- **What failed in the rehearsal, each checked alone since:** `sequence` (6 pieces of the mast stuck): passes with the new mast box, body of 22 December, evening (`body.md`). `calc arm` (61810 in the RS04): 0 below its
  minimum with the `tilt.json` of 20:35; a new one comes with the final plates. `tilted drop`: the frame, still in work (`body.md`). `release`, `guide` and `bom` changed on the evening of the 22nd, tried on parts only.
- **Not rehearsed:** all 26 steps in one go (new: `landing in time`, `modules in a landing`); `guide` inside the run (alone, without the mast: 48 pages, looked at, good); `room in the wheels` and `tilted drop` inside the run (alone they run).
- **Repaired today:** a step starts only when its cores and memory are free and what it needs has passed; `guide.py` had no title for the stage "axle"; a countersunk hole that ends in a wider bore was two
  holes on the drawing; `mk3/release` is 22 MB for git instead of 513 (shapes that repeat are written once), as zips with checksums and a README.
- **Next:** the order of the day below. **Blocked by:** body and wheel.
- **To go on:** `python3 mk3/cad/freeze.py --jobs 8` (8 cores, 40 GB: about 70 minutes, estimated from the single times; 2 cores: 2.5 hours, and 22 GB of memory all the same).

### control (`mk3/handoff/control.md`, changed 23 Dec, 00:01 UTC)
- State 23 Dec, 00:15 UTC. Tyre law 2.4 (stays), masses "cad 22 Dec 35.52". c6 = driving: flat ground, slabs 20 mm, edges up to 30 mm, cable bridge, slopes. NOT released.
  Kerbs from 50 mm are c7. Candidate, not counted: `autonomy/tools/c6rc2` (= `mk3/control`); c6rc is older and has both faults below.
- FIRST COUNT, seeds from 700, older state (inside every limit): edge up 30 mm 12/12, down 10/12, bridge 12/12 (6 with 4 kg), stops 24/24, turning 84/84, slopes 48/48.
  Slabs 0/24: all cross safely and inside every load, but at 0.29 to 0.43 m/s instead of 0.8 of 1.0.
- Cured since: (1) before an edge down driving and climber handed over to each other for ever (`LowLevel._edge`, `Climber.t_hang`); (2) standing, the robot held its place
  in the MAP: when the localisation jumped it drove after it, 0.6 m for 0.6 m, at 0.25 m/s (`Drive.JUMP`, `LEASH`, `Estimator.JUMP`; c5 has the same code).
- RULE: nothing below the planner may hold a place in the map. Being checked: slow creeping of the localisation, stopping in the climber, backing up.
- COUNTS to come: `cd mk3/bench/tools && python3 release.py 2 edges+bridge+slabs+stops+turns+slopes+still 700 out.json` (tip loads below 15 and 100 Hz, `BLOW` in
  bench/lowlevel.py) and `release.py 2 edges+bridge 800 out.json` (fresh). If both hold: copy control/, sim/, spec.py to `autonomy/tools/c6`.
- FALLS, first count: body on the floor in 4 of 40 (up to 3 mm; level landing, pitched 47 to 72 deg: rim of the side plates 10 mm behind the crown, the tyres give 13 to
  16 mm), #703 with 4 kg 522 N sideways below 100 Hz (520 never allowed). To be listed by pitch at the start, up to 30 deg and above; only the first group may be quoted.
- c7 in this order: (1) "the wheels carry nothing" (true within 0.3 s, from torque, speed, IMU; wheels calm when lifted) and belly down in free fall, as a sweep pitch 0 to
  180 deg x height 0.05 to 0.22 m with and without; then falls again on new seeds; (2) kerbs of 100 mm and more.
- FAILS: turning on the spot on 12 and 15 deg; standing across 16 deg (24 mm drift); pushes across a 12 deg slope (5 of 12 topple it, 1 of the 5 caught).

### stairs (`mk3/handoff/stairs.md`, changed 23 Dec, 04:26 UTC)
23 Dec 2026, 01:10 UTC. All numbers are simulation: 7 steps of 128.6 x 320 mm, robot 35.3 kg + 0/2/4 kg cargo that the controller does not know, mast up, friction .6 to .9, errors of the real map, tyre law 2.4, masses "cad 22 Dec 35.52".
- **Proven so far: nothing better than the first proof, which MISSED its mark (22 Dec, seeds 13000 to 13199): 97 of 100 to the end, 88 inside every limit.** The files in this folder are that state.
- **`stairs/next/` is the working state, not proven.** Rehearsal on tuning seeds 15700 to 15919 with all limits, short blows included: B1 99 of 100 to the end, 97 inside; B2 28 of 30, B3 25 of 29 inside (mark 27 of 30); A 16 of 16 begun, 14 refused; C 9 of 9 stand; D (localisation jumps) 20 of 20 to the end, no fall.
- **The second proof has not started,** because that rehearsal had 1 HARD stop (15778) and 1 climb that rolled back 5 steps (15855, it would have wrecked the robot). Both at friction .65, both decided in the last 20 deg of a step: the drive was cut because of the high nose, or the climber turned back although it was over the edge or fast enough.
- In work: in the last 20 deg the wheels always carry the weight over the top, no going back except when it really rolls back. Both climbs then reach the end; five variants are being compared on slippery ground (.60 to .68).
- Then: new rehearsal on fresh seeds. All marks met and no HARD stop: commit, proof on 14000 to 14219. Another HARD stop: talk with the coordinator before any more tuning.
- Down: tail first 8 of 10 to the end, 1 of 10 inside the limits. Not usable. Nose first never works.
- Blocked by: free lanes on the rented machine.
- Go on with: `bash mk3/stairs/next/proof.sh /tmp/reh 4 16500` (all blocks A to D, about 230 climbs, 20 minutes with 1 process)

### autonomy (`mk3/handoff/autonomy.md`, changed 23 Dec, 03:43 UTC)
23 Dec 03:45 UTC. Nothing is frozen; the final benchmark has not been run. Mission runs before the gate (22 Dec) only served to find faults.
- GATE (`stack.Autonomy._gate`, `fast.apart`, last step before the controller, can only slow down, stop or refuse): 200 people cases (`tools/peopletest.py`), 0 in which the robot's own motion took air away below 0.25 m, 0 touched. What it costs in time: `tools/gatecost.py`, +1.1 s per episode with 6 pedestrians.
- "GROUND IS MISSING" and "NOTHING IS KNOWN" are two things now (next section). Sensor-fault worlds, seed 500, kinematic: 16 of 16 arrive (before: 6); drops with the same code: nothing over the edge, but the foot came to 0.11 m of a 1 m drop in 2 of 6 (wanted 0.20). Being repeated.
- Circling in daily_round (19 min) cured: traces of people who had long gone stayed closed at the border of the window (`Terrain.update`, `gone`).
- Planning limits: 1.5 rad/s, 0.30 m/s over 20 mm steps, 0.3 m/s on rough paving; stairs closed.
- LOST: `p["lost"]` (slam LIO.lost) or `new_map(..., sure=False)`: it stands, keeps nothing of the old place, plans anew when told where it is. `tools/carrytest.py` (carried 5 m, set down turned): 4 of 4.
- Next: 1. sensor faults and drops together until the marks hold; 2. all seven missions kinematic in one table; 3. with controller c6: daily_round in full physics, the other six; 4. drops counted (60 or more per height); 5. freeze, benchmark seed 7000, Mk2 on the same seeds.
- Blocked by: controller c6 (candidate `tools/c6rc3`, not released) for steps 3 to 5.
- Go on with: `cd mk3/autonomy/tools && GYRA_MK3_SNAPSHOT=$PWD/c6rc3 python quick.py "LiDAR 60 deg blind sector/0" "dust: spurious returns 3 %/1" && GYRA_MK3_SNAPSHOT=$PWD/c6rc3 python drop.py 72 6 1000 kin`

### slam (`mk3/handoff/slam.md`, changed 23 Dec, 04:24 UTC)
(23 Dec, 04:25 UTC. Everything in simulation. All numbers with their conditions: `mk3/slam/README.md`.)
- TWO VERSIONS of the filter. Version 1 (commit d648a4a) is what the seven counted drives (111, 112, 114, 116, 213, 215, 217) say: drift over 100 m 0.18 to 0.29 %, end 0.11 to 0.56 m, with loops closed 0.02 to 0.12 m, false loops 0 of 472 in 24 runs
  (without 114: its odometry is through, 0.20 % over 718 m, its loops are being worked out). Version 2 = version 1 + the cut (`LIO.cut`) + two faces per cell (`faces.py`) + a faster registration of loops. It is not frozen yet.
  The same seven drives will be run with version 2 beside version 1, marked "drives known"; the figures that COUNT for version 2 come from 251 (bench), 252 (yard), 253 (blocks), 254, looked at only after the freeze. Tuning drives of version 2: 151, 153, 154.
- Why `faces.py`: coming through a gate the robot sees the far side of a wall it knows from the near side; version 1 took one for the other and was pulled over by the wall's thickness, 15 to 20 cm in 2 s (seen in 154; at that place 15.9 -> 2.3 cm).
- Known fault of version 1: carried 15 m WITHOUT noticing gave 1 false loop in 6 drives. That is what the cut is for, see "Fields to stop on".
- Running: joining after a cut and version 2 against version 1 on 151, 153, 154; finding itself in a known map (tuning so far: pieces of 10 m 36 sure and right, 0 sure and wrong, 28 not sure; one scan standing still 78 / 2 / 50, so one scan is not enough).
- Next: freeze; the 24 cases and the 60 min (marks in the README, written before the first run); 251 to 254; look-alike streets; 20 s blind; metres and seconds until it has found itself; run time on a quiet machine.
- Recordings, keyframes and results that cannot be made again quickly: scratch folder `slam/keep/keep1.tar`; the town they belong to (fingerprint 4b6fca2ecd38) is commit 9ee9379.
- Blocked by: nothing. `nav.new_map` and `learn` on autonomy's side are not there yet (agreed in `slam/MAP.md`).
- Go on with: `bash mk3/slam/run.sh round 201` (whole chain on one machine, hours on 2 cores; seeds used up: 0, 101 to 104, 111 to 117, 120 to 122, 131, 142, 143, 151, 153, 154, 213 to 217; 251 to 254 are kept for the test).

### recognition (`mk3/handoff/recognition.md`, changed 23 Dec, 04:11 UTC)
- 23 December, 04:20 UTC. **Names are OFF by default in missions** until bollards at night are cured (order of the coordinator).
- Works, measured: network D-FINE-S (Apache-2.0). Day: person 108 of 113 single pictures; 40 m of driving with 0 false entries, 9 of 10 people, 7 of 7 balls. Place of person and ball up to 3.5 m: 4 to 7 cm (median).
- Weak, measured: night 20 m with 8 false people (nearly all bollards) and 1 of 4 balls; ball half hidden 1 of 11; one half hidden thing in four placed up to metres too near.
- **Bollards at night are NOT solved** (64 m, autonomy 7b6d3c69): without names seed 0 through in 188 s, seed 1 fails ("no way there"); with names neither is through in 200 s, seed 1 stands 101 s, 85 s in one piece. The earlier "1.30 times" is void.
  In part of that stand no name was near and none closed a place; autonomy has since cured a stand of this kind. The run is in the queue again (nw01), with the gate's reason printed.
- "Follow me", old chain of rules: with names right 56 and 79 % (seeds 0, 1), without 74 and 71 %, nobody arrived by 130 s. It brought nothing and is thrown away.
- "Follow me", new: ONE belief which person is the guide (`belief.py`, README "Whom to follow"). First version, seeds 0 and 1: right 89 % twice, both arrived, somebody else at most 0.6 s, 0 touches. Two seeds prove nothing.
- Running: seeds 0 to 5 with names, without, and with the TRUE guide handed over (`oracle`, test only), all on one copy (autonomy 8e128b7c, recognition eeba667f; `cat *.py | md5sum`).
- IN OR OUT, fixed before: at least 5 of these 6 arrive, right at least 80 %, 0 touches, at most 3 s behind somebody else in each. Else "follow me" stays out of the film. One round of repair is left. Counted seeds 10 to 17: not driven, wait for autonomy.
- Limits known: people dressed alike (small worlds: 2.0 % of the time behind somebody else), nothing readable beyond 6 m, clothes measured on 7 artificial people only.
- Every drive records `less` (what the planner lacked because of a name: must be 0), `near` (smallest free distance to a person), and who came nearer before a touch.
- Next: 1. the table. 2. one repair at most. 3. bollards at night, at most 1.3 times. 4. "lost ball", 6 seeds. 5. lines for stack.py only if names bring something.
- Go on with: `cd mk3/recognition && python test_recognition.py && GYRA_MK3_SNAPSHOT=../autonomy/tools/c6rc2 UNTIL=180 TRACE=1 python trial.py follow out.jsonl with day 0-5 stops`, then `without` and `oracle`, then `trial.py table out.jsonl` (15 to 25 minutes a seed and core).

### world (`mk3/handoff/world.md`, changed 23 Dec, 04:03 UTC)
23 December, 04:05 UTC. "J5", "J6" are built states of the whole town. J5 (commit e562170, packed scene sha1 bffe251d...) is good for drafts only. **J6 replaces it: commit 8b5924b, packed scene sha1 ce800897e80c4f71414fbb81e2e5800b00904d91.**
- Every check passes on J6: overlaps 0, hanging things 0, surfaces outside their collision shape 0, cuts 0, openings seen by a film camera 0.
- J6 closes every opening in the ground that a film camera can see (J5 had 16, found by one look from straight above every 3 cm) and everything that hung in the air: every single piece touches what carries it (1 mm lying, 3 mm fixed; new `check_pieces.py`).
- Also new: wet paper on the ground, label on the parcel, notice at the desk, print on the market's bags, concert poster on its wall, darker trees behind the lane.
- Unchanged against J5, compared by checksum: every leaf, stone, cigarette end and loose thing, all collision shapes but the poster (1 row of dressing.json). Two recorded drives, computed again with J6's shapes, are equal to the last digit.
- Football: until 22 Dec 21:55 a spinning ball wobbled in flight and gained energy while rolling. Cured in campus.py. Older recordings and trials with a rolling ball do not count.
- Graphics card: an L4 replaces the T4 (23 s a town frame instead of 62 s, a quarter fewer units). Tested from an empty machine: `colab new -s speed --gpu L4`, `handoff/tools/bare.sh speed ready`, 2 to 4 minutes later both scene files and Blender are there (first version run from a really empty machine; the present, faster one only rehearsed, twice, in an empty folder of a machine in use). Table and way: `handoff/tools/README.md`.
- **In work since 01:20 UTC: J7, pictures only** (order: `blind_test.md`, five tells). No collision shape changes, every leaf and stone stays where it lies; J6 stays the pinned scene of the film until J7 is accepted. In code, not yet seen in a picture of the whole: stone by stone walls with real corners (`oldwall.py`, `prep.py walls`), ramp of broomed concrete, irregular shelves, damp margins of puddles, panes that lean each its own way, curtains, traces on posts, papers behind the desk, a leaning bicycle (`traces.py`), bushes in the park.
- Cloth by simulation: `drape.py` computes, `drape.npz` (in the repository) keeps the shapes. Looked at alone and good: jacket on its loop, two car covers, cloth of stall 2. Still computing: scarf, cloths of stalls 1 and 3. The tote bag flew out of the simulation: it is left out. What is missing in `drape.npz` is left out of the scene (cars and stalls then keep their J6 shape).
- Next: build and ten draft pictures (a T4 since 04:00, no L4 to be had), one sheet J6/J7 to the coordinator, then full build, all checks, second blind test.
- From a clone to one finished picture (Linux; NVIDIA card with 6 GB or, much slower, the processor; 1.8 GB of scans; then 2 min for the textures, 6 to 9 min for the scene, 65 to 85 s a picture on a T4, a third of that on an L4). Not run on a bare machine as one piece yet, each step by itself:
```bash
export MK3_VENV=~/bpyenv P=~/bpyenv/bin/python; cd mk3/demo && bash cloud/setup.sh && cd world
$P shots.py out/t 'zebra;2.2,-14.6,0.5;0.4,-18.0,0.45;32;4' 1920x1080 192      # name;camera;target;lens mm;f-stop   ->  out/t/zebra.exr
BPY=$P $P tools/grade.py out/t/zebra.jpg 1920 out/t/zebra.exr
```

### town (`mk3/handoff/town.md`, changed 22 Dec, 23:38 UTC)
State 22 December 2026, 23:39 UTC. All paths below are in `mk3/demo/world/` unless another folder is named.
- **Works, town:** `town.py, sky.py, facades.py, town_quarter.py` are frozen since world J5 (commit e562170).
- **Works, air:** `air.py` is final. Motes in the picture (0.3 s), mist as a picture of its own (T4: 8 to 10 s, and the next frame 5 to 6 s longer). Outside only every other frame has one, the frames between take it from their neighbours: about 7 s a frame. In the lobby every frame: about 14 s. `air.due(k, n, camera)` decides.
- **Mist by shot:** every other frame: zebra, people, stairs, top, cafe, lane; every frame: desk; none: wide, kerb, ramp, push, getup, sense, home, inside, end. Shots without a recording: estimated from the camera and the robot's likely place.
- **Works, workshop:** `workshop.py` (scene of home, inside, end), `workshop_prep.py` (its pictures), `check_workshop.py` (overlap, support, distance to the robot). All PASS, 102 objects, nearest thing 3.1 m from the robot; `check_selfcut.py` PASS; `check_holes.py` PASS when it gets only the cameras of the workshop (see below). Frames of all three shots rendered on the T4 and looked at.
- **Running:** nothing.
- **Workshop approved** by the coordinator; after that one more lamp, `side_soft` (200 W), for the dark right wheel. `out/workshop.blend` has SHA-256 `294d63b0…8996e51` (before: `9ac7cbba…`). Seen on home 108, inside 0 and end 71 only, 21 s a frame on the T4.
- **Next:** the film's owner renders home, inside and end from `out/workshop.blend`.
- **Blocked by:** nothing.
- **Go on:** `python3 workshop_prep.py; <bpy python> workshop.py out/workshop_new.blend; <bpy python> check_workshop.py out/workshop_new.blend; <bpy python> tools/pack.py out/workshop_new.blend out/workshop.blend` (needs the scans: `python3 assets.py; python3 prep.py`)

### film (`mk3/handoff/film.md`, changed 23 Dec, 03:54 UTC)
23 December 2026, 03:55 UTC. No final frame exists yet.
- **Works:** 15 shots, 74.7 s, 1,793 frames. Times at 64 samples, 1920x1080: on an L4 town 15 to 17 s a frame (two workers: one frame every 10 s), workshop 8 s; on a T4 up to 77 s. At 192 samples (final) not measured yet: `render.py --quality measure`.
- **Scene files:** `scenes.json` names the only town and the only workshop that may be rendered (sha1). Another file: `SCENE=any` or `render.py --any-scene`, for drafts. Entered: town J6 (commit 8b5924b), workshop of 22 December. J7 of the town comes (pictures only, recordings stay valid): enter its sha1.
- **Controllers:** c6 (driving) for ramp, push, home, end and the mission; `getup` and `kerb` (120 mm) wait for the one after it (c7), kerb last. If c7 is not proven in time: `"choice": {"kerb": "kerb_low"}` in `film.json` (lowered kerb of the zebra, 30 mm; its camera is not looked at yet).
- **When c6 is out, one command:** `CAMPUS=.. WORKSHOP=.. FALL=.. tools/released.sh c6`: takes, loose leaves, contact and steps of every shot that has a recording, and what still stands against each. Rehearsed on 23 December with the third candidate of c6: takes pass (610 N on a wheel at the ramp, 802 N where the ball hits; allowed 2,180), home 0 violations.
- **Refused:** a recording in which body, core or mast touches anything (`scrapes`) or a wheel carries more than 2,180 N (`press`); older than 23 December (has neither, the mission too).
- **Contact and steps on J6** with takes of 22 December: push, ramp 0 violations; kerb 1, a false alarm (a bone of the walker's scan ends 17 m up in the air; `steps.py` leaves such ends out now). getup waits for c7: it lands with 2,432 N on one wheel.
- **`inside`:** the old drawing apart let 488 pairs of parts go through each other. New: `tools/draw_apart.py`, order and directions of `mk3/out/sequence.json`, written to `ways.json`; `verify.py` asks for 0 pairs. Parts: 0 pairs; the 575 screws, each with its own way, are being calculated; picture not looked at yet.
- **Colours:** town two thirds of the way to a neutral white (`finish.py`, WARM), workshop its own white.
- **Next:** picture of `inside`; times at 192; `tools/robot.sh` once the CAD is frozen, then `tools/draw_apart.py write`; release in the order home, inside, push, ramp, the mission's shots, getup, kerb.
- **Blocked by:** c6 and c7 (`control.md`), frozen body (`body.md`, `freeze.md`), recordings of the mission (`autonomy.md`), proof of the stairs (`stairs.md`). "inside" needs only the frozen CAD.
- **To go on, without Colab:** `bash mk3/demo/film/here.sh <shot> [first:last:step] [quality]`; what is missing it makes first. Worked on 22 December from an empty folder on the T4 (`tools/bare_clone.py`; robot.glb was given) and on 4 cores without a card. Its part for the workshop is new and has not run yet.

### nature (`mk3/handoff/nature.md`, changed 23 Dec, 00:29 UTC)
22 December, 20:35 UTC. Finished, no owner at work. Trees, ivy, leaves on the ground, wind (`demo/world/green.py`, `wind.py`) are part of J6 (commit 8b5924b): do not touch them until the film is rendered.
- Free to go on: only `garden.py` (plants of the park behind the library; off, no film camera sees it). After new recordings run the leaf check again: `cd mk3/demo/film && python3 leaves.py <fall.npz of the build>`.
- Build and look: the commands under "Now" in `world.md`; plants alone: `cd mk3/demo/world && $P build_scene.py --only ground,green,wind --out out/g.blend`.

**In place** (`demo/world/green.py`, `wind.py`): trees, planters, park across the street, ivy, loose leaves, valances, wind. Seen in J2 at 1080p. For J3 changed after that: denser crowns, turned leaves yellow, valances 0.8 mm from the bar. green.py built whole here at 13:30; the last change of wind.py (valances) ran only with town.build.
**Film**: after `frame_set(k)` call `wind.pose(scene, t)`, t = film time in s, 24 fps assumed. Never save a scene after posing. For blur switch `use_motion_blur` on for objects with "rig" or "fly" and the plant libraries (names in `nature_dev/nw.py`). blender_film.py does not call pose() yet: without it plants stand still.
**Leaf check**: `python3 wind.py check` (film.json, `fall.npz` in world/) writes `fall_out.json`; pose() hides those leaves. Run on kerb, ramp, push, getup with my fall.npz: 1 of 123 (fly_110, ball in "push"). Must run again with the fall.npz of the frozen build and when "round" and "stairs" are recorded.
**Never measured**: seconds per frame with wind on the GPU, memory, the 1.5 s clip. Here pose() takes 0.1 to 1.3 s of processor per frame. `nature_dev/nw.py <out> <blend> "wind;9.4,2.4,2.1;4.2,-5.6,1.9;26" 13.0 1280 720 48 18` does both (written, never run), `clip.py` makes the mp4.
Not compared with photographs: bark, park trees; only crowns were (c5, c6).

### things (`mk3/handoff/things.md`, changed 23 Dec, 00:29 UTC)
22 December, 20:35 UTC. Finished, no owner at work. Lobby, street things, chairs, ball, posters, market stalls (`demo/world/lobby.py street_things.py props.py props_art.py stalls.py`) are part of J6 (commit 8b5924b): do not touch them until the film is rendered. The points under "Open" that concern the joint checks are done since J4.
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
- (more in the note)

### arm (`mk3/handoff/arm.md`, changed 22 Dec, 23:51 UTC)
22 December 2026, 23:52 UTC. The arm's design is finished; nothing is built or measured.
- **Works** (calculated): `calc_arm.py` with the new load case LC8, a tip lands on a stair. Limits for the controller: 600 N front, 570 N rear, along the arm at 100 Hz in the stairs' simulation, 0.39 / 0.31 m/s
  towards the stair. Its target of 515 N keeps a reserve of 1.17 and 1.1.
  **Smallest reserve of the arm: the trunnion's 61902** when the inner rear wheel takes a landing alone, 1.1 at 515 N, 1.0 asked. It stays by decision of the coordinator; more would need another side plate.
- **Does not stand:** the landing 13057_F of the first proof, 1,107 N at 100 Hz, 1.85 kN really on one front wheel: clutch bearing CSK15 at 0.73 of its static rating. The controller must not land like that.
- **New:** the rear omni-wheels have rollers of our own (`omni_roller`: polyurethane on a bronze sleeve, 12 and 2 spare) on hardened pins; the vendor's do not turn above 222 N. Calculated for one wheel alone: 389 N
  again and again, 1.0 kN once. To be confirmed before the first stair: `cad/README.md`, "To test before the robot climbs".
- **Not proven:** wear of these rollers, a load on the very end of one, the bearing 61810 inside the RS04 (rows from `tilt.json`, owner: body).
- **Short blows across the arm** (N at 100 Hz, table and reasons in `cad/README.md`): sideways 260 again and again, 520 once; in the plane 350 / 420 with 120 N m of motor, 480 / 570 with 60 or less.
  "Once" sideways is provisional: the side plate and the 61810 in the RS04 are not confirmed above 98 N m of root moment (owner: body).
- **Running:** nothing. Finite elements under LC8, 1.2 asked on yield: tip housing 1.40 (359 MPa at the front one, 7075-T6 sheet lasts 10,000 times at 452), hub 3.4, tube 3.6 on the 160 MPa of 6060.
- **Next:** when the stairs' second proof is done, take its hardest landings into `cad/landings/`, run `calc_land.py`, then `calc_arm.py`.
- **To go on:** `python3 mk3/cad/calc_land.py && python3 mk3/cad/calc_arm.py` (3 minutes); the last line must be `0 below their minimum`.

### blind_test (`mk3/handoff/blind_test.md`, changed 23 Dec, 01:17 UTC)
- no section "Now" in this note yet: read the note, and check its date
<!-- live:end -->
