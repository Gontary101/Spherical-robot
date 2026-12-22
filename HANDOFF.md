# HANDOFF: how to go on with this project

Read this first if you take over, whoever or whatever you are (a person, or an agent of any make). It needs no knowledge of earlier conversations and
no special tool: a clone of this repository, Python and a shell are enough. Sections 1 to 8 are written by hand at every milestone. Section 9 is put
together from the notes in `mk3/handoff/` each time the work is saved (about every 8 minutes while somebody works); where 5 and 9 disagree, 9 is newer.

**Hand-written part last checked: 22 December 2026, 20:30 UTC. Branch: `claude/pensive-bohr-u0sl8n`.**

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
- The robot may weigh 35.3 kg (accepted 22 December).
- Write to the owner in French, plainly and briefly. The repository is in English.
- No pull request unless asked. Assets only CC0, no real brands, no recognisable people.

**Honesty rule.** "100 times better" was the wish; never claim it as a whole. The final scorecard gives the measured ratio of every front, also where Mk3
is worse (top speed about 5.8 against 8.5 m/s). Tuning runs are not proofs: a proof uses frozen code and seeds nobody has looked at. Failures are reported.

## 3. Setting up on a new machine
```bash
git clone -b claude/pensive-bohr-u0sl8n https://github.com/Gontary101/Spherical-robot && cd Spherical-robot
uv venv -p 3.13 .venv && uv pip install -p .venv/bin/python -r mk3/requirements.txt      # simulation, CAD, localisation, recognition
export PATH=$PWD/.venv/bin:$PATH
```
- Finite elements (`cad/fea.py`) also need CalculiX (`ccx`); the packages are named in `mk3/requirements.txt`.
- Pictures and film need Blender 5.0.1 as a Python module (Python 3.11) and an NVIDIA card: `bash mk3/demo/cloud/setup.sh`.
- Scans for the town (CC0, not in git): `cd mk3/demo/world && python3 assets.py`, then the order at the head of that file.
- Weights of the object detector (not in git): address and checksum in `mk3/recognition/README.md`.
- Not in git either, all of it can be made again: recordings (`demo/rec`), pictures (`demo/*/out`), raw LiDAR scans (`slam/drives.py`, then `slam/cast.py`).

Quick checks that the clone works. The first call of each is slower, because numba compiles.
| command | what it shows |
|---|---|
| `python mk3/cad/test_motion.py` | assembly rules of the CAD |
| `python mk3/cad/calc_arm.py`, `calc_body.py`, `calc_wheel.py` | hand calculations; the last line counts the checks below their minimum |
| `python mk3/autonomy/play.py no_stairs --until 15` | the whole navigation in the fast (kinematic) simulation |
| `python mk3/recognition/test_recognition.py` | recognition |
| `python mk3/slam/test_slam.py` | localisation; its first part needs no data, then it asks for the folder of a drive (IndexError without one; being repaired) |
| `python mk3/stairs/test_stairs.py` | stairs. **Fails on the clone of 20:13 (TypeError, old params.json); its owner knows** |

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
| wheel | 111 calculated checks, none below its minimum. Drop on any point without yield: 0.22 m at 35.3 kg, 0.20 m with 4 kg (factor 1.0 against first yield, 1,000 landings for the metal parts) | last run against the final body, then "wheel frozen" |
| body | ring between the two drives, tube arch on each plate, 6061-T6 plates (factor 2.2), battery keeps 1.8 mm in the hardest landing | the bulkheads tied both plates together and broke (0.5); now each hangs on one plate by a springy flange, deck 2 mm: landing run for 0.22 / 0.20 m, all factors at least 1.15, flange for 1,000 landings. Then "body frozen" |
| arms | 72 checks pass, two accepted exceptions (`handoff/freeze.md`) | nothing |
| whole robot | about 35.2 kg, about 1,000 parts, no overlap on the last whole run (before ring and arches) | the freeze run, section 6 step 1 |
| driving | slabs 20 mm: 16 runs, no fall, edge load at most 521 N. Falls: gets up from every attitude | controller "c6" is NOT released; kerbs with a wrong map: stuck in 26 of 108, repaired for 100 and 150 mm in single cases; 200 mm still fails. All c6 tables so far ran with the LiDAR mast down |
| stairs up | tuning seeds with real map errors: 16 of 16, 26 of 26 at low friction, 24 of 26 at high (both failures repaired) | friction test before the first step, freeze, proof: 100 + 30 + 30 fresh climbs, at least 98 of the first 100 to the end, 90 inside every limit |
| stairs down | tail first: 8 of 10 to the end, 1 of 10 inside every limit | training; may come after the film. Closed for the planner |
| drop-offs | 1 m: 60 runs, 150 mm: 30 runs, no foot inside the 0.10 m margin (controller c5, tuning) | counted runs with c6 and the reserve that grows with the time since the rim was seen |
| missions | fast simulation: night watch passes; the others are running | all seven there, then "daily round" in full physics (half of the film comes from it) |
| localisation | 0.34 to 0.40 % drift over 100 m, on 4 fresh drives | the map leaned 13 to 15 deg (vertical at the start); loop closure without a false loop; finding itself again |
| recognition | day 40 m: 0 false entries, 9 of 10 people, 7 of 7 balls. Night 20 m: 8 false people (bollards) | "follow me" and "lost ball" with and without it, on seeds 10 to 17 |
| town | J5: 647 objects, commit e562170, all physical checks written (`demo/world/check_*.py`) | the build of J5 with every check passed, then nobody changes it |
| film | 15 shots, 73.5 s, 1,764 frames, about 70 s a frame on a T4. Drafts of kerb, ramp, home exist | everything final, see section 6 step 6 |

## 6. What to do, in this order
1. **Freeze the robot.** When body and wheel notes say "frozen": commit, then `python3 mk3/cad/freeze.py --jobs 2` (a few hours; 8 cores are better). All
   steps must pass on one commit. Then `--copy`, look at guide and drawings, commit `mk3/out` and `mk3/release`. Details: `handoff/freeze.md`.
2. **Release controller c6.** Conditions: all 108 kerb cases at 100 and 150 mm with wrong maps on fresh seeds; a sample with the mast up (12 runs each: 20 mm slabs,
   kerb 150 up and down, push on 12 deg); slabs and slopes unchanged. 200 mm may stay a known limit. Copy it as a snapshot like `autonomy/tools/c5`.
3. **Proof runs with frozen code and fresh seeds,** seeds and commit written down before the start: stairs; drop-offs, 30 for each height; 100 slab runs; kerbs, 300
   starts; falls from 0.22 / 0.20 m; the benchmark (`autonomy/bench.py`, seed block 7000, never used so far) for Mk3 and Mk2 on the same seeds.
4. **Missions in full physics:** daily round first, recorded for the film (`play.py --full --rec`), then the other six.
5. **Localisation and recognition** to the points in section 5. They may finish after the film; the film must then not claim them.
6. **Film.** A shot is rendered only when it has: a recording with the present tyre law, the leaf check, `verify.py` without a violation on the final robot
   and world, and a draft somebody has looked at. How: `handoff/film.md`. Stairs only with the proof done, otherwise the ramp, and the caption says so.
7. **Finish:** `docs/13` with the honest scorecard of every front, `README.md` with Mk3 on top, final push, report to the owner.

## 7. Numbers and decisions that hold
- Loads on a main wheel: edge 600 N in every climb, 820 N once; flat 1,440 N repeated, 2,180 N once. Tip: 383 N per wheel, 515 N together, sideways 80 N aimed at,
  90 N allowed. Body and arms never touch the ground. Overlap in the contact of a tip at most 0.15 mm.
- Slopes: across at most 5 deg, straight up or down at most 12 deg, turning only up to 5 deg, no waiting on more than 5 deg near people.
- Kerbs up to 150 mm until 200 mm is proven. Stairs up only; none with open risers; the front depth camera must see, otherwise wait and go back down.
- Drops: one law for feet and tyres, 0.20 m reserve, growing with the time since the rim was last seen. Own scan matching stays off.
- LiDAR mast: up (0.72 m) whenever the robot drives, climbs or works; down as a ball, while unfolding and getting up. In a sideways fall its head meets the
  ground in 9 of 48 falls; rods in 7075-T6 stand about 0.8 m/s (by hand), they are a spare part.
- Recognition only adds caution: a name never takes away an obstacle. "Follow me": if the person is lost, stop and look, never take the nearest one.
- Odometry in the missions is assumed (truth plus about 1 % drift) until `slam/` is linked in.
- Film: mist 0.8 outside, 0.6 in the library lobby, none in "wide" and in the workshop; noise threshold .03; at most 75 s a frame on a T4.

## 8. Traps that cost time
- **Old numbers.** Results from before a change of tyre law, controller or world are void. Results with dates before 22 December, 16:00 UTC: check first.
- **Same versions, same digits.** With MuJoCo, NumPy, SciPy and numba as in `requirements.txt` the physics repeats to the last digit on different machines.
- Glass is solid for the simulated sensors; in reality they mostly see through it.
- `demo/world/prep.py` must never rewrite `setts.npz`: another decoder gives other digits, and every recording would be void.
- After any change to `sim/model.py` (law), CAD or world, film recordings and checks start again. Freeze first, then record.
- A robot that drives by a given map must be tested with a WRONG map (edge 20 mm off, 4 to 5 mm noise): most hidden faults came out that way.
- Some helper scripts (`handoff/tools/*.sh`, `demo/film/render.py`, a few in `demo/film/tools`) contain paths of the container they were written in
  (`/tmp/claude-0/...`). They serve rented Google Colab machines and are not needed: every command also runs on one's own machine. To use them, change the
  paths at their head and sign in to Colab with the owner's account; credentials are never in the repository.
- Rented machines cost the owner's units: about 180 were left on 22 December, 80 are reserved for the film. Stop machines nobody uses.
- Never end processes by name pattern; other people's jobs may match.

### If several agents work at the same time
One area, one owner; others ask instead of editing. The owner keeps the note `mk3/handoff/<area>.md`, whose section `## Now` (at most 15 lines) says: works, running,
next, blocked by, and the one command to go on. One agent leads: it decides limits, order and releases, and is the only one to commit. Numbers travel with
their conditions (how many runs, which seeds, which law). When something was wrong, say so and withdraw the number.

## 9. Live: the section "Now" of every note
<!-- live:start -->
### body (`mk3/handoff/body.md`, changed 22 Dec, 10:47 UTC)
- no section "Now" in this note yet: read the note, and check its date

### freeze (`mk3/handoff/freeze.md`, changed 22 Dec, 10:49 UTC)
- no section "Now" in this note yet: read the note, and check its date

### control (`mk3/handoff/control.md`, changed 22 Dec, 10:48 UTC)
- no section "Now" in this note yet: read the note, and check its date

### stairs (`mk3/handoff/stairs.md`, changed 22 Dec, 10:48 UTC)
- no section "Now" in this note yet: read the note, and check its date

### autonomy (`mk3/handoff/autonomy.md`, changed 22 Dec, 13:45 UTC)
- no section "Now" in this note yet: read the note, and check its date

### slam (`mk3/handoff/slam.md`, changed 22 Dec, 16:34 UTC)
- no section "Now" in this note yet: read the note, and check its date

### recognition (`mk3/handoff/recognition.md`, changed 22 Dec, 20:20 UTC)
- no section "Now" in this note yet: read the note, and check its date

### world (`mk3/handoff/world.md`, changed 22 Dec, 20:14 UTC)
- no section "Now" in this note yet: read the note, and check its date

### town (`mk3/handoff/town.md`, changed 22 Dec, 16:24 UTC)
- no section "Now" in this note yet: read the note, and check its date

### film (`mk3/handoff/film.md`, changed 22 Dec, 19:38 UTC)
- no section "Now" in this note yet: read the note, and check its date

### nature (`mk3/handoff/nature.md`, changed 22 Dec, 14:00 UTC)
- no section "Now" in this note yet: read the note, and check its date

### things (`mk3/handoff/things.md`, changed 22 Dec, 14:58 UTC)
- no section "Now" in this note yet: read the note, and check its date
<!-- live:end -->
