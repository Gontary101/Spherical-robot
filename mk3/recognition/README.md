# Object recognition

**Research record.** The current [reporting study](report_study/) remains offline. See [the guide comparison](../evidence/motion/) for the later tracking trials with corrected CAD inertias. The commands below describe earlier measurements with their original data. Use the [archive](../README.md#recover-earlier-work) to reproduce controller C5. The standalone trial defaults to the guided simulator.

What stands in front of the robot, from the colour picture of the front camera: person, bicycle, car, dog, suitcase, ball, chair (also bench, umbrella, plant).
Ready-made network, nothing trained. Every number here is measured unless it says "published", "estimate" or "assumed". Raw counts: `results.json`, `confirm.json`.

## Result (22 December 2026, network D-FINE-S)

**A person is found by day from the legs alone: 108 of 113, and all 49 but one of whom only the legs up to the hip were visible. A ball lying free is found up to 6 m, half hidden
hardly ever. Dusk halves the balls, night nearly ends it.** A single picture gives a false alarm in every eighth picture; with true size, the map and a second look none was left by day, neither in 13 short drives nor
in 40 m of longer ones. At night the network takes bollards for people. What a name changes for the robot: "What a name changes"; what it brings in the missions: "Missions".

### State at the freeze (23 December): what may be relied on

| | proven in rendered pictures and in the fast simulation, never on a real robot | how often wrong |
|---|---|---|
| **what it names by day** | person up to 10 m, also from the legs alone; ball lying free up to 6 m; bicycle up to 10 m | single picture: 5 of 113 people missed, a false alarm in every 8th picture. With size, map and second look over 40 m: 1 of 10 people missed, 0 false entries |
| less surely | car (under a cover) 17 of 27, chair 44 of 89, suitcase 13 of 27 and hardly beyond 3.5 m | what it misses stays an obstacle |
| **where it is** | person and ball up to 3.5 m: 4 to 7 cm (median) | half hidden things: one in four metres too near |
| dusk, night | person at dusk 45 of 53, at night 41 of 53 with the lower threshold; ball at night 9 of 33 | night: 8 false people in 20 m, nearly all bollards |
| what a name does | only adds caution: in every drive `less` = 0 | |
| what it costs in time | By day where no name is needed: 3 % more in all, 6 % at worst (five pairs of drives, "What the names cost"). Night past the bollards: 104 s instead of 72 s in the only pair that can be compared ("The bollards at night") | |
| "lost ball", by day | 2 of 6 found (6 and 7 cm off) | **3 of 6 report a ball that is not there** |
| **not proven** | "follow me": **not reliable**, 2 of 6 fresh drives arrive, up to 8.3 s behind somebody else. A dog in the scene, a door, real pictures from this camera, the run time on the Orin NX (11 to 19 ms a picture is an estimate) | |

**Names are off by default.** By day they may be switched on for caution. Not at night, not for "follow me", and not for "lost ball" before its report is made safe ("Missions").

### Picture alone, by class and distance (test pictures; hits of things present, by day)

| | all | 1-2 m | 2-3.5 m | 3.5-6 m | 6-10 m | dusk (10 lux) | night (2 lux) | real photographs |
|---|---|---|---|---|---|---|---|---|
| person | **108 of 113** | 35 / 36 | 31 / 33 | 19 / 21 | 23 / 23 | 45 / 53 | 30 / 53 | 68 / 70 |
| ball | **42 of 56** | 20 / 22 | 9 / 13 | 10 / 13 | 3 / 8 | 16 / 33 | 9 / 33 | 12 / 12 |
| bicycle | 32 of 35 | 13 / 14 | 9 / 10 | 4 / 4 | 6 / 7 | 14 / 15 | 8 / 15 | 14 / 14 |
| car (all under a dust cover) | 17 of 27 | - | 6 / 8 | 7 / 10 | 4 / 9 | 7 / 12 | 4 / 12 | 18 / 18 |
| suitcase | 13 of 27 | 9 / 11 | 2 / 3 | 2 / 8 | 0 / 5 | 2 / 10 | 1 / 10 | 16 / 17 |
| chair | 44 of 89 | 3 / 11 | 14 / 19 | 15 / 27 | 12 / 32 | 11 / 40 | 0 / 40 | 8 / 8 |
| dog | none in the scene | | | | | | | 19 / 19 |
| pictures | 156 | | | | | 75 | 75 | 72 |
| false alarms per picture | 0.13 | | | | | 0.23 | 0.37 | 0.10 |

Sun and shade differ little (people 56 of 60 and 52 of 53). Lying free against at least 30 % hidden: ball 41 of 45 and 1 of 11, person 87 of 88 and 21 of 25, chair 27 of 39 and 17 of 50.
People by how high the picture reaches on the body: to the knee 15 of 15, to the hip 33 of 34, to the chest 26 of 26, with the head 26 of 26 (these four without those who are half hidden).

### With true size, map and a second look

Size: a box at a measured distance has a true width and height and stands on the ground or not (`fuse.FIT`). Map: if everything measured in the box is a surface of the map,
the box shows a post or a wall. Second look: found twice from places 25 cm apart and in 40 % of the pictures that show the place (`memory.py`).
Same pictures, **people missed and people falsely seen counted apart**:

| | pictures | people missed | false people | balls missed | other things missed | other false alarms | false alarms per picture |
|---|---|---|---|---|---|---|---|
| single, day: picture alone | 156 | 5 of 113 | 5 | 14 of 56 | 72 of 178 | 16 | 0.13 |
| single, day: with size and map | 156 | 6 of 113 | **1** | 14 of 56 | 73 of 178 | 10 | **0.07** |
| single, dusk: picture alone | 75 | 8 of 53 | 4 | 17 of 33 | 43 of 77 | 13 | 0.23 |
| single, dusk: with size and map | 75 | 8 of 53 | 2 | 17 of 33 | 44 of 77 | 6 | 0.11 |
| single, night: picture alone | 75 | 23 of 53 | 17 | 24 of 33 | 64 of 77 | 11 | 0.37 |
| single, night: with size and map | 75 | 23 of 53 | 13 | 24 of 33 | 65 of 77 | 5 | 0.24 |

Fresh drives, not looked at before the rules for size, map and memory were fixed: 13 drives with 5 views each, 30 cm apart. Counted are things that at least 3 of the 5 views show.

| | people missed | false people | balls missed | other things missed | other false |
|---|---|---|---|---|---|
| day, 65 single pictures: picture alone | 1 of 34 | 6 | 4 of 33 | 27 of 58 | 6 |
| day, 65 single pictures: with size and map | 1 of 34 | 1 | 4 of 33 | 27 of 58 | 4 |
| **day, 13 drives: size, map, second look** | **0 of 6** | **0** | 1 of 7 | 4 of 11 | **0** |
| dusk, 6 drives: size, map, second look | 0 of 2 | 0 | 2 of 4 | 3 of 7 | 0 |
| night, 6 drives: size, map, second look | 0 of 2 | **2** | 3 of 4 | 4 of 7 | 0 |

- By day the second look alone already removes the false entries (picture alone + second look: 0). Size and map halve the false alarms of the single picture, where caution has to act at once.
- A person is entered at the second view (5 of 6) or the third. Until then the first sight counts as caution, so waiting costs nothing.
- Blemishes: one thing by day and two at night were entered twice; one entry by day and two at dusk were only a piece of a thing or a thing too small to count.
- **Lower thresholds** (people 0.33 instead of 0.41, ball 0.15 instead of 0.30, set on the tuning pictures) with size, map and second look: by day balls missed 0 of 7 instead of 1, but 1 false ball; at dusk 1 of 4
  instead of 2; at night 4 false people instead of 2. Single test pictures, people: by day 6 missed as before, 6 false instead of 1;
  at night only 12 of 53 missed instead of 23, with 20 false instead of 13. As a missed person is worse, the lower one is right for people in the dark, and for the search for the ball.
- The one person that the check cost stood half hidden 8.7 m away, without a single measured point: only a direction is known.

### Longer drives: the untouched check of the second look

Four ways of 10 m along the missions' real way, a picture every 30 cm (136 pictures by day, 68 at dusk, 68 at night). Rules, thresholds and code were fixed before the first of these pictures was looked at.
Counted are things that at least 3 pictures show; people in the dark with the lower threshold.

| | people entered | balls | bicycles | chairs | entered falsely | entered twice | false alarms per single picture |
|---|---|---|---|---|---|---|---|
| **day, 40 m** | 9 of 10 | 7 of 7 | 2 of 2 | 1 of 3 | **0** | 3 | 0.05 |
| dusk, 20 m | 4 of 5 | 3 of 4 | 2 of 2 | - | 1 (a ball called a dog) | 3 | 0.22 |
| **night, 20 m** | 4 of 5 | 1 of 4 | 2 of 2 | - | **8 people** | 2 | 1.07 |

- By day somebody is entered 5 to 9.6 m ahead, a ball 4 to 10 m ahead, some half a metre of driving after the first sight.
- The person missed in every light is one and the same: they stood 82 to 89 % hidden right behind somebody else, in all 10 pictures one box for two. The obstacle is there, the count of heads is wrong.
- At dusk one person was seen first at 6.6 m and entered only at 0.45 m: the finds in between were too few for the second look. The first sight had to slow the robot down, and it is made to.
- **At night the second look does not help against bollards**: they look like people from every side. 62 false people in 68 pictures, about 55 of them bollards.
- **Changed after seeing this:** a box whose own measured points are a post of the map is refuted, also when something far behind it shows in the box. On the same drives 3 false people are left instead of 8 and 48 single ones instead of 62;
  nobody is lost on any picture we have (`way_after.json`). This is no longer an untouched number: **8 in 20 m is the honest one until new night pictures are taken.** The short drives at night still give 4 false people as before.

### Place on the ground (after fusion with depth and LiDAR, by day)

| | n | middle of the thing: median (90 %) | distance to its front: median (90 %) | more than 0.5 m too near / too far |
|---|---|---|---|---|
| person 1-3.5 m | 66 | 0.07 m (0.14) | 0.01 m (0.06) | 2 / 0 |
| person 3.5-6 m | 19 | 0.10 m (0.43) | 0.08 m (0.42) | 2 / 0 |
| person 6-10 m | 23, one without a place | 0.05 m (2.11) | 0.02 m (2.15) | 3 / 0 |
| ball 1-3.5 m | 29 | 0.04 m (0.04) | 0.01 m (0.04) | 0 / 0 |
| ball 3.5-6 m | 10 | 0.06 m (0.53) | 0.15 m (0.47) | 1 / 0 |
| ball 6-10 m | 3 | 0.84 m (1.19) | 0.79 m (1.13) | 3 / 0 |
| bicycle, all | 32 | free 0.19 m, hidden 0.39 m | free 0.03 m, hidden 0.34 m (3.45) | 3 / 2 |
| suitcase, all | 13 | 0.11 m (0.25) | 0.01 m (0.04) | 0 / 0 |
| chair, all | 44, two without a place | free 0.22 m, hidden 0.29 m | free 0.02 m, hidden 0.10 m (1.65) | 4 / 1 |
| car, all | 17 | about 1.4 m | 0.01 to 0.07 m | 2 / 1 |

- 24 places are off by more than 0.5 m, 15 of them of things at least 30 % hidden: what stands in front lies in the box too. 20 of the 24 are too NEAR, the careful side; 4 are too far (2 bicycles, 1 chair, 1 car).
- Ball beyond 6 m: neither depth picture nor LiDAR point, only its size in the picture. All three about 0.8 m too near.
- Car: only the near side is seen; its middle is a guess, its front is right.

### Where it fails, plainly

- **Ball half hidden: 1 of 11.** Ball lying free beyond 6 m: 3 of 4. A football in plain sight at 1.6 m was missed too (example te041).
- **Dusk and night:** person beyond 3.5 m at night 7 of 24; ball beyond 3.5 m at night 0 of 16. At dusk a ball is called a dog (3 times).
- **People half hidden** behind somebody else or behind a bicycle: 4 of 25 missed; two people close together can become one.
- Lamp posts, a coat on its hook and a traffic sign are taken for people, leaves for balls, the covered car for a suitcase, a railing for a chair.
- Chair at 1 to 2 m: 3 of 11, only its underside is in the picture.
- "Door" does not exist in any of these networks; no dog was tested in the scene, only in photographs.

### Do rendered pictures say anything about real ones?

Things at least 100 pixels long and less than 30 % hidden, rendered / photographs: person 87 of 88 / 68 of 70, ball 20 of 21 / 8 of 8, bicycle 19 of 21 / 13 of 13, suitcase 13 of 16 / 16 of 17.
These agree. Chair 27 of 39 / 7 of 7 and car 15 of 22 / 18 of 18 do not: our chairs are thin folding chairs and our cars lie under a cover, so the scene is harder. In 12 photographs taken in the dark
all 22 people were found; those cameras exposed longer than ours may, so the dusk and night figures are the careful ones. The photographs are easier than what the robot meets: somebody chose the subject.

### Is the camera in the right place?

Finding people: yes, legs are enough. **Faces, heads, hands: no.** Up to 3.5 m the head was in the picture for 0 of 97 people, at 3.5 to 6 m for 4 of 29, beyond 6 m for 24 of 26. The upper edge of the picture is at
0.50 m one metre ahead, 1.03 m at three, 1.81 m at six. The same 18 scenes (21 people up to 3.7 m) from three places, network the same:

| | people found | head in the picture | reaches on the body to (median) | nearest ground in the colour picture |
|---|---|---|---|---|
| as built, 20 deg down | 21 of 21 | 0 | 0.92 m | 0.17 m ahead of the lens |
| same camera, level | 21 of 21 | 13 | 1.69 m | 0.35 m |
| extra wide camera (100 x 67 deg) on the mast, 12 deg up | 21 of 21 | 21 | 1.72 m | - |

Decided: the camera stays as it is; "lost ball" and "follow me" need no other. Proposal kept for later: if the robot shall later understand hand signs or look up at somebody, the smallest change is a small wide colour camera on the LiDAR mast; tilting the
present camera level would cost the ground close ahead that kerbs and stairs need (not examined). Mounting, cable and the second run of the network per picture are not worked out.

## What a name changes

**A name only ever adds caution or meaning.** What the LiDAR or a depth picture measures stays an obstacle, whatever the network says; somebody the network misses is still an obstacle. `seen.py` cannot break this by its make: it never
gets the obstacle map, returns no point and no track to be taken out, and its limits are joined to the planner's own by min() and by adding rows. Tests: `test_rule` (random names never give a higher speed or a missing track), `test_wrong_name`.

| class | what changes |
|---|---|
| person | known while standing, before they walk (the planner keeps 0.8 m where there is room); at most 1.0 m/s within 1.5 m; the gap between two who stand 0.5 to 2 m apart is closed; in the way: wait and ask, never push |
| dog | like a person, slower and wider: 0.8 m/s within 2 m |
| bicycle | at most 1.0 m/s within 1.5 m: somebody may ride off. Like a person once it has moved; parked it stays the obstacle it is (until 23 December it got a person's distance: two racks then closed the way to the place where the guide was last seen) |
| ball | rolling: at most 0.8 m/s within 5 m and for 5 s after, a child may follow. Lying: 1.2 m/s within 1 m. The goal of "lost ball" |
| car | may move off: at most 1.0 m/s within 1.5 m of its near side; not learned as lasting |
| chair | somebody may move it: stays out of the lasting map |
| suitcase, bag | not pushed and not driven round for ever: "may I ask you to move it?"; stays out of the lasting map |

- **First sight slows down, the second look enters.** Only the speed listens to a single picture; closing a gap, a goal and an entry need two finds.
- "Somebody stands there" needs LiDAR points at the place, outside the robot's own hull. Otherwise the name only slows down: a false name beside the axle once closed the way all round.
- **A bollard that is called a person** (at night) slows down like a person and stays the obstacle it is, but the robot keeps no person's distance from it. Only if ALL of this holds: the camera puts it within 0.15 m of
  something fixed on the map, it is lower than 1.0 m, every LiDAR point around it belongs to the map, and it has never moved. Tested as people with the full distance: a child of 0.9 m standing 0.3 m beside the bollard (also when the
  camera puts it on the bollard), somebody sitting on it, somebody low and wide at its place, a thing at its place that begins to move (at the latest after 0.35 m, and for good). Each condition alone is needed: without it a test fails.
- A gap is closed only between two who are higher than 1.0 m, measured by the LiDAR: our bollards are lower, and at night the network calls them people.
- The speeds and distances of the table are my choice (assumed), not measured on people.
- The LiDAR looks all round, the cameras 43 degrees to the front and 43 to the rear: the LiDAR carries on who was named. If their track slides off to something beside them and breaks, the name goes back to where the camera saw them stand. A name ends when the place is empty for 1 s, when who walked is lost, or after 10 s without a picture.
- Nothing is closed ahead of or behind a car: its middle is off by about 1.4 m (above), a guess about where it will go would block free road.
- Moved things: the memory takes a thing to its new place when it is found more than 15 cm away from the old one.

**Whom to follow** (`belief.py`): one probability for everybody who is there and one for "out of sight", together 1. Only two things move it.
- *Where they are:* from the last sure place and moment 500 possible places walk on at 0.4 to 1.4 m/s (30 % stand; later, at the next change after about 7 s, 80 % stand: who leads and is not followed any more waits, assumed; the simulated guide does so), round walls; places seen empty drop out. Who turns up where they are dense may be the guide, elsewhere it is a stranger.
- *How they look:* is it a person at all (the camera's measured hits and false names; a new picture counts only as much as the view has changed), and do upper and lower clothes match (`clothes.py`: brightness and two colour ratios at 0.95 to
  1.40 m and 0.18 to 0.75 m height, learned from the first six looks beside the guide, forgotten with the mission). No face, no knowledge WHO it is. Things that are no person hold no share.
- Followed from 0.8 on; below that the robot goes slowly (0.6 m/s) to where the belief lies; if somebody else has 0.3 or more it follows nobody and looks. Out of sight: once to the last sure place (at most 15 m, only over ground it has seen,
  never into a road), then it turns where a look is worth most; after 30 s it says that it lost them and waits.
- Whoever may be the guide (0.1 or more) but stays doubtful is approached for a better look, to 2.5 m, at most 0.6 m/s, **once per person and search**: not again if they walk off or get a new number, and never after them.
- A guide the camera shows on their track can only be taken over by somebody within 1.2 m of them. A stranger seen by the camera only gets a new number every metre; they stay the same stranger for 3 s.
- What stood at a place **before** the guide came there is not the guide, whatever its number or name. The belief remembers where the LiDAR saw something for 2 s or longer (cells of 0.1 m) while the guide was surely more than 1 m away;
  a body of which three quarters lie on such cells is an old thing, or somebody who waited there. It gets no share. If the guide's own track turns into one, the track has lost its person: the share goes to "out of sight" from the last place
  where the track had points of its own. The obstacle stays an obstacle.
- If the robot comes no nearer to the place for 4 s (people or things beside it), or has no way over ground it has seen, it looks round from where it is, three looks, and then goes on. The next metre is judged at once, the whole way within 0.7 s.
- The belief decides on the person, never on where it is safe to drive.

**How far to trust the clothes.** Measured on 550 looks at 7 artificial people, judged on people left out of the fit: one look puts the same person before another in 89 % by day, 80 % at dusk, 77 % at night; nothing is readable beyond 6 m.
The simulation draws from the same looks, so this is an upper bound. Therefore one look weighs half of what was measured, and all looks of one person together count 4 to 1 at most. Height is not used: the simulation's people are all equally tall.
`worlds.py`, 64 random small worlds (points and tracks, no driving software), share of the time:

| clothes | guide | nobody | somebody else | surely somebody else, longest | worlds below 80 % |
|---|---|---|---|---|---|
| as measured (one look right in 87 %) | 96.7 % | 2.1 % | 1.1 % | 9.8 s | 4 |
| one look right in 65 % | 91.3 % | 8.0 % | 0.7 % | 11.5 s | 10 |
| all three people dressed alike | 94.8 % | 3.8 % | **1.5 %** | 10.7 s | 5 |
| as measured, the two others known to the camera only | 97.2 % | 2.7 % | 0.1 % | 0.5 s | 3 |

Limits: people dressed alike are told apart by place alone. In two worlds of 64 the robot surely followed somebody else, for 8.5 and 9.8 s: one stepped out of the only corner left unseen, and nothing asks for a look at the clothes before it is sure; the other held a little of the belief and got a new number while the old one still stood, so the belief took them for somebody new. Neither is repaired.
Rule of what stood there before, and the guide who waits, against the version without them: no difference on these 64 worlds (96.7 / 2.5 / 0.8 %) nor on 128 others (96.5 / 3.0 / 0.4 before, 96.3 / 3.5 / 0.2 after); the small worlds have no bicycles beside the way.
If the robot stands, every picture shows the same view and a found guide could stay at 0.3 to 0.5 (3 of 24 runs of one of the tests with the first version); that is why it goes nearer.

## Missions

`trial.py` drives a mission in autonomy's kinematic simulation, once with names from the sensor model below and once without (`without` = autonomy's own code, which follows by shape and motion).
In every run it records: `less` = how often the planner lacked somebody it would have known without names, or was allowed to drive faster (must be 0); `near` = the smallest free distance to a person, arms included;
`crept` = metres the robot itself went nearer to somebody below 1 m; and for a touch the metres robot and person each took off the distance in the last second. Names only add rows to the list of people that the planner
and autonomy's last check before the wheels use, they never take one away.

**"Follow me" is not reliable: off by default, not in the film.** How that was found, in the order in which it was measured:

**First version of the belief** (the person walks 35 m through the quarter and stops on the way; day, autonomy 8e128b7c, its walkers before 23 December 05:10 UTC). These seeds were used for the repair, so they prove nothing.

| seed | guide known from | right person | lost | longest behind somebody else | end | touches | smallest free distance |
|---|---|---|---|---|---|---|---|
| 0 | names | 88 % | 4 % | 0 s | arrived, 98 s | 0 | 0.57 m |
| 1 | names | 53 % | 38 % | 6.3 s | lost the person at 120 s | 0 | 0.55 m |
| 4 | names | 73 % | 19 % | 0 s | lost the person at 105 s | 0 | 0.26 m |
| 5 | names | 72 % | 27 % | 0 s | lost the person at 114 s | 0 | 0.39 m |
| 0 | the truth (`oracle`) | 100 % | 0 % | 0 s | arrived, 83 s | 0 | 0.51 m |
| 1 | the truth (`oracle`) | 100 % | 0 % | 0 s | **not arrived**: stands from 74 to 170 s, "everything around it is closed" | 0 | 0.41 m |

Seeds 2 and 3 were stopped before their end. Seed 1 with the truth shows that part of the failures is driving, not recognition. It could not be made to happen again with the same version (the drives differ by centimetres after 36 s), so its cause is unknown, and one drive per seed contains chance.
What went wrong with names: strangers far away took a share from the guide, each new number of a stranger took another one, and a guide found again 5 to 6 m away was looked at but never approached. All three were repaired.

**After that repair**, six drives on one copy and one machine (autonomy d5d9e26a, its new walkers of 23 December, controller candidate c6rc3): **1 of 6 arrives.** The repair was not enough.

| seed | right person | lost | longest behind somebody else | end | touches | smallest free distance |
|---|---|---|---|---|---|---|
| 0 | 66 % | 32 % | 0 s | arrived, 111 s | 0 | 0.52 m |
| 1 | 70 % | 26 % | 3.0 s | lost the person at 113 s (an earlier drive with the old walkers arrived, 93 % right) | 0 | 0.20 m |
| 2 | 52 % | 48 % | 0 s | lost the person at 65 s | 0 | 0.14 m |
| 3 | 76 % | 22 % | 0 s | lost the person at 118 s | 0 | 0.12 m |
| 4 | 73 % | 19 % | 0 s | lost the person at 108 s | 0 | 0.13 m |
| 5 | 74 % | 25 % | 0 s | lost the person at 113 s | 0 | 0.15 m |

Seeds 0, 3, 4 and 5 lose the guide at the same place: they walk past two racks of bicycles and wait behind them, 5 m from the robot, with 0 to 6 LiDAR points on them. In seeds 3 and 4 the belief stayed on a bicycle for 2.5 and 9 s.

**Second round** (opened once, one cause: the guide's track sticks to a thing beside the way): the rule "what stood there before the guide came is not the guide", and a guide who waits when nobody follows. What the robot had seen in the six drives was given
to both versions (`belief.py` alone; the robot drives as it drove, so this says who is recognised, not who arrives):

| seed | right person, before / after | behind a thing, before / after | behind somebody else, before / after |
|---|---|---|---|
| 0 | 65.6 / 65.2 s | 0.1 / 0.1 s | 0 / 0 s |
| 1 | 71.4 / 71.7 s | 0.1 / 0.1 s | 2.2 / **3.9 s** |
| 2 | 30.4 / 38.3 s | 0 / 0 s | 0 / 0 s |
| 3 | 85.4 / 84.2 s | 2.5 / 0 s | 0 / 0 s |
| 4 | 73.7 / 73.7 s | 8.9 / 0.5 s | 0 / 0 s |
| 5 | 80.4 / 80.1 s | 0 / 1.0 s | 0 / 0 s |

So the belief no longer sticks to a thing (11.6 -> 1.7 s in all), but that alone does not find the guide again. In seed 1 it is worse: somebody steps out from behind the guide and gets more than half of the belief.
Two whole drives with it (autonomy cc95b16d, c6rc3, the same machine as above), the only ones: **seed 5 arrives** at 91 s, 88 % right, 1.1 s behind somebody else; **seed 4 does not**: 68 % right, "lost the person" at 131 s. 0 touches in both, smallest free distance 0.34 and 0.20 m.
Seed 4 fails by the new rule itself: the guide stops right beside the rack, the LiDAR sees more of the rack than of them, and so they count as the thing that stood there before. Then the robot looks round for 25 s from 5 m away with a bicycle in the line of sight.
Whether a drive arrives hangs on small things: from the same two states, 3 s before the first loss, the version before the last repair of the search arrives in 1 of 2 and the version after it in 0 of 2.

Two more faults were found on the way and repaired; neither has shown a gain in a drive yet. The search judged the straight line to the last sure place in its first moment, before the planner has a way, so behind a rack it often never set out (`test_goes_round_what_stands_between`).
And a parked bicycle got a person's distance from the planner, which closed the way to that place (`test_parked_bicycle`). At ten moments of the search in seeds 4 and 5 the planner's list of people within 3.5 m of the robot held 34 entries that were nobody, 1 to 6 at a time: 21 were bicycles and things that the LiDAR tracker follows as if they might walk (so also without names), 12 were parked bicycles added by the names (cured), one a false person.

**The last table: 2 of 6 arrive.** Seeds 20 to 25, never looked at before, one drive each, every drive to its end, on one machine, with the frozen navigation 37b8935d and the released controller c6 (time limit 180 s):

| seed | right person | lost | longest behind somebody else | end | touches | smallest free distance |
|---|---|---|---|---|---|---|
| 20 | 88 % | 10 % | 0 s | lost the person at 85 s | 0 | 0.14 m |
| 21 | 86 % | 9 % | 0 s | lost the person at 76 s | 0 | 0.48 m |
| 22 | 63 % | 27 % | **8.3 s** | lost the person at 83 s | 0 | 0.14 m |
| 23 | 99 % | 0 % | 0 s | arrived, 126 s | 0 | 0.42 m |
| 24 | 92 % | 7 % | 0.1 s | still following at the limit of 180 s, guide 5.9 m away | 0 | 0.13 m |
| 25 | 85 % | 11 % | 0 s | arrived, 147 s | 0 | 0.15 m |

`less` = 0 in all. The mark was 5 of 6, so "follow me" is **not reliable and stays off**; it was not tuned any further. The same seeds without names were not driven, so this does not say whether names help here, and why seeds 20 to 22 lose the guide was not looked into.
The counted seeds 10 to 17 have never been driven and are left untouched for whoever goes on.

### "Lost ball": 2 of 6 found, 3 of 6 report a ball that is not there

A ball of 22 cm lies somewhere in the quarter. The robot looks round at the stairs, the back door and the bench, drives to a ball it believes to see, looks again, reports it and goes back to the café. By day, seeds 0 to 5, one drive each (autonomy cc95b16d, c6rc3). With names 0 touches in six drives, `less` = 0 in all.
**Without names nothing can find the ball, by construction:** nothing else in the robot knows a ball. That column only says what the same round takes.

| seed | with names: result | time | nearest to the ball | without names: the same round |
|---|---|---|---|---|
| 0 | not found: a place it took for a ball was not reached in 45 s, then three times "everything around it is closed" | 193 s, not back | 17.1 m | 420 s, not over (limit of the drive): two of three places looked at, 387 m driven |
| 1 | **false ball** reported beside a flower tub of the café | 107 s | 19.2 m | 420 s, not over: "no progress" at all three places, 44 m driven; **somebody walks into the standing robot once** |
| 2 | **false ball** reported without having reached it | 105 s | 20.0 m | 420 s, not over (limit): two of three places looked at, 409 m driven, passes the ball at 0.76 m without knowing it |
| 3 | **false ball** reported between the café tables | 64 s | 36.8 m | 123 s, not back: "everything around it is closed" three times |
| 4 | found, 0.06 m off | 24 s | 1.1 m | 270 s, not back ("everything around it is closed"); all three places looked at |
| 5 | found, 0.07 m off, at 68 s; the way back failed ("everything around it is closed") | 87 s, not back | 1.2 m | 403 s, over: all three places looked at and back |

Why it goes wrong, from a second drive of seeds 1 to 3 with every find written down (the same three false balls came again): **two faults of the mission in `trial.py`, not of the network's normal threshold.**
(1) For the search the threshold for a ball is 0.15 instead of 0.30. All 76 finds of a false ball in the three drives had a confidence of 0.16 to 0.25. In the 221 pictures by day from which the sensor model is made there are 6 false balls above 0.15 and none above 0.30.
(2) The second look from close by is none: the robot already stands 1.2 m away and sees the same picture (seed 1), a ball once entered stays entered although the next pictures do not show it (seed 3), and one that was never reached is reported too (seed 2).
**Proposal, not tried:** search with 0.15, but report only what is found again above 0.30 from at most 2.5 m and from another side. Of the balls in the test pictures up to 3.5 m away 29 of 35 pass 0.30, so it should cost few true ones. It needs new seeds, for these six have now been looked at.

### The bollards at night

`trial.py posts`, two goals along a row of twelve bollards and back (64 m), night, one drive each, 0 touches and `less` = 0 in all.

| navigation, controller | seed | with names | without |
|---|---|---|---|
| 65b87257, c6rc3 | 0 | 104 s | 72 s |
| 65b87257, c6rc3 | 1 | not arrived in 181 s, stands 89 s in one piece ("going round a person") | not arrived, ends at 133 s ("everything around it is closed") |
| **37b8935d, c6 (frozen)** | 0 | 167 s, stands at most 5.9 s in one piece | not driven |
| **37b8935d, c6 (frozen)** | 1 | **not over at the limit of 200 s**: the first goal reached after 116 s, stands at most 5.9 s in one piece | not driven |

The long stand did not come again in the frozen version, but both drives are slow, and without the other column nobody can say how much of that is the names and how much the new navigation and controller. The aim (at most 1.3 times the time without names) is not shown. Names stay off at night.

### What the names cost by day where no name is needed

`trial.py no_stairs` (to the bookshop and the library desk without stairs) and `first_aid`, seeds 0 to 2, one drive each with and without names, all on one machine (autonomy cc95b16d, c6rc3). 0 touches and `less` = 0 in all twelve.

| mission, seed | with names | without | |
|---|---|---|---|
| no_stairs 0 | 114.7 s | **not arrived** (110.5 s, "tried 8 times, did not get through") | not compared |
| no_stairs 1 | 49.9 s | 49.0 s | + 2 % |
| no_stairs 2 | 47.0 s | 44.2 s | + 6 % |
| first_aid 0 | 59.6 s | 58.8 s | + 1 % |
| first_aid 1 | 61.6 s | 61.5 s | + 0 % |
| first_aid 2 | 61.8 s | 58.9 s | + 5 % |
| the five that arrive both times | 279.9 s | 272.4 s | **+ 3 %** |

That seed 0 arrives only with names is one drive, and no proof that names helped.

### How to make "follow me" robust (an idea, NOT tried)

The cause that is left is not a threshold: **by its shape alone the LiDAR cannot tell a guide who stands beside a bicycle rack from the rack**, and the camera sees them only in 43 degrees to the front and to the rear, not through wheels, and reads no clothes beyond 6 m.
Each rule against it (what stood there before is not the guide) loses the guide in another drive (they stop right beside it). The guide needs a mark of their own that the LiDAR sees all round. The Mid-360 gives every point 8 bits of reflectivity
([protocol](https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/livox_eth_protocol_mid360.html)); values from 151 to 255 mean a retroreflector, and the manual says the number should only be used to tell a retroreflector from a dull thing
([copy of the manual, page 15](https://www.manualslib.com/manual/2952267/Livox-Mid-360.html); the maker's own file was not checked). That is just what is needed: a retroreflective sash or vest on the guide, put on at the start of the mission. The belief stays as it is and gets one more look
beside camera and clothes: "bright points on this body", weighed by how many other reflectors the town has; the walking belief is still needed, because the mark can be hidden and others can wear one. Three things to mind. (1) Height: the LiDAR looks only 7 degrees up,
so with its mast up it reaches 1.0 m on somebody 2.5 m away and 1.3 m at 5 m: a sash on the chest is out of sight close by, the mark has to reach down to the hip or the thigh. (2) Below 2 m the manual warns of large reflectivity errors. (3) Few points: a strip of 5 x 60 cm at 5 m gets about 37 points
a second if nothing hides it (estimate: 200,000 points a second, [published](https://www.livoxtech.com/mid-360/specs), spread evenly), behind a rack a part of that. **What the simulation lacks for a test:** `simworld.lidar()` returns places only, no reflectivity (the ray caster does know which body
each ray met, so a value per body can be added there); the people wear no reflector, and the things that also shine back are missing: reflectors in spokes, pedals and rear lamps of the bicycles, number plates, traffic signs, road studs, other people's high-visibility vests. Without those a test would come out too good, for the racks
that cause the trouble are full of reflectors. And no real Mid-360 scan of a vest at 1 to 8 m has been recorded; that comes first.

## The sensor model of the fast simulation

The fast simulation renders no pictures. `sensor.Eyes` answers what the camera would have reported, **from the looks measured above and never from the truth**: for a thing at this distance, in this light and that much hidden (rays in the simulation)
it draws one of the 12 most similar measured looks, found or not, with its confidence and its true error of place, the gross ones too. A hit or a miss lasts while the view stays alike (length 1.2 m, fitted on the drives). False alarms come at
their measured rate and places and return after 30 cm with 0.24 (6 of 25). Data: `sensor.json`, 676 looks and 1,033 false alarms (most below the threshold) from 221 pictures by day, 105 at dusk, 105 at night. No dog: none was in the scene.

Does it repeat the 13 short drives, whose pictures were not used for its looks? 150 draws, model / measured:

| day | person | ball | bicycle | car | suitcase | chair | entered falsely in all 13 drives |
|---|---|---|---|---|---|---|---|
| found in a single picture | 0.97 / 0.97 | 0.91 / 0.88 | 0.91 / 0.88 | 0.61 / 0.53 | 0.45 / 0.50 | **0.62 / 0.08** | |
| entered | 1.00 / 6 of 6 | 0.96 / 6 of 7 | 0.98 / 3 of 3 | 0.64 / 3 of 4 | | | 0.6 / 0 |

Chairs are far off, because the drives showed only two, both badly placed; do not trust the model for chairs. Night: 2.3 false people / 4 measured, so the model is too kind there.
Not in the model: that bollards in particular look like people at night; `trial.py posts` tests the worst case instead (every one, in every picture).
Assumed: each camera 5 pictures a second, 0.15 s from the picture to the name.

## The network

| candidate | licence of code and weights | trained on | published accuracy (COCO AP) and speed | verdict |
|---|---|---|---|---|
| **D-FINE-S** | Apache-2.0 [1] | COCO only; its backbone started from ImageNet [2] | 48.5; 3.49 ms, "Latency is evaluated on a single T4 GPU with batch size 1, fp16, TensorRT==10.4.0" [1] | **used**: found most balls with few false alarms |
| RT-DETRv2-S (R18) | Apache-2.0 [3] | COCO; backbone ImageNet | 48.1; 217 pictures/s, "on a single T4 GPU with batch 1, fp16, TensorRT>=8.5.1" [3] | measured beside it: as good, a little better for suitcases and at night, twice the false alarms (0.26 per picture by day) |
| YOLOX-s | Apache-2.0 [4] | COCO only, "we thus train all the following models from scratch" [5] | 40.5; 9.8 ms on a V100 [4] | measured beside it: fewest false alarms (0.04), but 25 of 56 balls instead of 42; the cleanest origin |
| RF-DETR (N to L) | "Apache 2.0", but "All models are pretrained with 60 epochs of Objects-365" [6] | Objects365, COCO | S 3.5 ms on a T4 [7] | **out**: "The Objects365 dataset is available for the academic purpose only." [8] |

- D-FINE itself warns: "Checkpoints trained or pretrained on Objects365 (*_obj365, *_obj2coco) may be subject to the Objects365 dataset terms and should not be assumed to be commercially cleared under the D-FINE license." [1] So only the file trained on COCO alone is used.
- **Licence, plainly:** code and weights are Apache-2.0, and that is enough for this project (decided 22 December). The photographs the network learned from are another matter: COCO's come from Flickr under mixed licences, some of them
  non-commercial, and ImageNet is given out for research. No network trained on COCO is free of that, whatever its own licence says; I could not open the exact terms at the source. **A product for sale would need this looked at**, or an own training on free pictures.
- **"door" is not known to any of them** (COCO has no such class). Doors come from the map.
- Run time on the Orin NX: NOT measured, no such machine here. Estimate 11 to 19 ms per picture: RF-DETR-S, as fast as D-FINE-S on the T4 (3.5 and 3.49 ms), is published with 52.5 pictures/s = 19 ms on the Orin NX with TensorRT including Python, the smaller Nano with 78.5 = 12.7 ms, and 6 ms for the engine alone [7]. At 10 pictures per second that is 11 to 19 % of the graphics unit.

[1] github.com/Peterande/D-FINE, LICENSE and README · [2] arxiv.org/abs/2410.13842 · [3] github.com/lyuwenyu/RT-DETR, LICENSE and README · [4] github.com/Megvii-BaseDetection/YOLOX, LICENSE and README ·
[5] arxiv.org/abs/2107.08430 · [6] arxiv.org/abs/2511.09554 · [7] roboflow.com/blog/best-real-time-object-detection-models and github.com/roboflow/rf-detr · [8] objects365.org/download.html

## Files

`camera.py` place, lens and sensor of the colour camera · `detect.py` network -> boxes · `fuse.py` box + depth + LiDAR -> place on the ground, check of size and map · `memory.py` seen again before it counts · `seen.py` what a name changes · `sensor.py`, `sensor.json` camera of the fast simulation · `belief.py` whom to follow · `clothes.py`, `clothes.json` do they wear the same · `worlds.py` small random worlds for the belief ·
`trial.py` missions with and without names · `many.py` many drives for a decision, ends when the mark cannot be reached any more · `worlds.py` small random worlds for belief.py · `test_recognition.py` 43 tests (75 s) · `way.json`, `way_after.json` the long drives before and after the fix for bollards ·
`plan.py`, `poses.py`, `scenes.py`, `convert.py` the test pictures · `truth.py` what is really in them · `run.py`, `measure.py` first table, `confirm.py` second table · `photos.json` the photographs with address, licence and labels

    python3 plan.py poses.npz plan.json 48 156                                      # places, things, light
    <bpy python> scenes.py ../demo/world/out/j3.blend plan.json poses.npz things out 16 1100; python3 convert.py out
    python3 truth.py plan.json poses.npz out truth.json
    python3 run.py out plan.json real photos.json models dets.json dfine_s,rtdetr2_r18,yolox_s
    python3 measure.py plan.json truth.json out photos.json results.json dets.json
    python3 plan.py drives poses.npz plan_dr.json 13                                # then scenes, convert, truth, run as above
    python3 confirm.py plan.json truth.json out dets.json plan_dr.json truth_dr.json out_dr dets_dr.json confirm.json
    python3 confirm.py way plan_way.json truth_way.json way dets_way.json way.json      # the long drives; their plan: plan.ways
    python3 sensor.py plan.json truth.json out dets.json plan_dr.json truth_dr.json out_dr dets_dr.json          # -> sensor.json
    python3 trial.py follow out.jsonl with day 0-7 stops                 # missions, see the head of the file

## How it was measured

- **Pictures:** 48 for tuning, 156 for the test, 36 for the comparison of camera places, 65 on drives; rendered in the photoreal scene (state J3) at the camera's true place, height, tilt and lens, 720 x 720 of the 720 x 1280
  pixels (below are only the 0.5 m before the robot), 16 samples (7 pictures 24), 29 minutes of the rented T4, and 10 minutes more for the 136 pictures of the long drives. Tuning and test use other people, balls, bicycles, cars and places. Truth from the number of the object in every pixel.
- **Few different things:** 4 people, 2 balls, 1 bicycle, 1 car, 1 suitcase, about ten chairs in the test. The ranges in `results.json` count pictures, not things; for other bicycles or cars the photographs say more.
- **Corrected on 23 December:** a bag on the reception desk (`desk_bag`) had been counted as a suitcase. It is no longer in the town and was taken out of the truth: it stood in one test scene, 84.5 % hidden and 6.4 m away, and was missed in all three lights,
  so every suitcase and "other things" row has one missed thing less (by day 13 of 27 instead of 28). Nothing else changed. In `sensor.json` its three looks (missed, no place) are still among the 676, so that the drives before and after stay comparable.
- **Hit:** right class, above the threshold, overlap of at least 0.4 with the visible part or the whole outline. Not counted: under 150 pixels, more than 85 % hidden, beyond 10.5 m. Thresholds from tuning pictures only.
- **Assumed, not measured:** the sensor (noise, 33 ms at most, blur from turning with 0.25 rad/s, one sigma), dusk 10 lux and night 2 lux made from the pictures in shade; noise of the depth picture as in autonomy/simworld.py (up to 4 m), LiDAR 2 cm
  and 2 % missing; camera to LiDAR 0.3 deg, tilt 0.2 deg, ground 1.5 cm, own place on the map 3 cm and 0.3 deg (one sigma each). The map is the physics' own solids of fixed things: a real one will have gaps.
- **LiDAR points** are read from the rendered depth picture. Checked against real ray casts in 7 pictures: 92 % of 9,309 points found, error 1.4 mm (median), over 10 cm in 1.3 %.
- **Photographs:** 101 (29 tuning, 72 test), taken low or showing low things. Labelled by hand on top of what the three networks proposed, which favours all three a little; unclear and tiny things count neither way.
- **Mistakes found on the way:** the suitcase model is one half of a case, open on one side; views of the open side were first counted as missed suitcases (20 of 55) and are now left out (13 of 28). The limits for the size and the use of the
  map were written after I had seen the false alarms of the test pictures; only the drives are an untouched check of them, and they are few.

## Sources

| what | from | licence |
|---|---|---|
| D-FINE-S weights (ONNX) | https://huggingface.co/onnx-community/dfine_s_coco-ONNX/resolve/main/onnx/model.onnx, sha256 cd8a49a945feda6d28c6304ae8ae85c2759ba1d78a5a83a22c5ce8db82ef7238; the page has no licence line, its base model ustc-community/dfine-small-coco says apache-2.0 | Apache-2.0 |
| RT-DETRv2-S weights (ONNX) | https://huggingface.co/onnx-community/rtdetr_v2_r18vd-ONNX/resolve/main/onnx/model.onnx, sha256 583a236ac21c95a7fd94f284fc21485e42355bfef82c27011ba78fbc09ee87e2 | Apache-2.0 |
| YOLOX-s weights (ONNX) | https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_s.onnx, sha256 c5c2d13e59ae883e6af3b45daea64af4833a4951c92d116ec270d9ddbe998063 | Apache-2.0 |
| suitcase "vintage_suitcase" (Maximilian Schuster), balls "football" (Amal Kumar), "dirty_football" (Rohit Seervi) | polyhaven.com, "Our assets are all licensed as CC0" | CC0 |
| 101 photographs | each address in `photos.json`; found through the data set PD12M (huggingface.co/datasets/Spawning/PD12M), originals on Wikimedia Commons (100) and iNaturalist (1) | CC0 |
| people, bicycles, cars, chairs, first ball | the scene, see ../demo/world and ../demo/film | see there |

Weights, pictures and downloads are not in git. The robot needs only the first file: put each one at `<models>/<name>/model.onnx` with the names dfine_s, rtdetr2_r18, yolox_s and compare its sha256. Packages: ../requirements.txt; only
`convert.py` needs OpenEXR as well, `poses.py` and `scenes.py` run in Blender (bpy).
