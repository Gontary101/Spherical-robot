# Low-level control: state on 2026-12-22, 10:50 UTC
Code: mk3/control (LowLevel in lowlevel.py), bench mk3/bench/lowlevel.py, helper scripts mk3/bench/tools (run them inside that folder, first line says how).
Runs as it is on disk. The driving release for others is still the frozen copy "c5"; nothing newer is released.

Last numbers
- Kerbs 45-200 mm, up and down, 0/10/20/30 deg, 300 starts, first version of the edge law, controller k7: 300 climbed, 244 inside every rule.
  Edge peak 566 N once (160 up), else <= 525 N; wheel on the flat <= 790 N; rear tip 385 N once (limit 383); body contact 3.8 mm once (120 up, 30 deg, start 5);
  tip overlap over 0.15 mm in 35 runs, worst 0.33 mm, nearly all on the way down (inner and outer wheel of a tip touch in turn while it rolls down).
- Since then: tips carry until the wheels are 8 cm past the edge (climb.clear). Seven single starts, all climbed: 594 -> 110, 527 -> 399, 520 -> 408 N. Table NOT repeated.
- Slabs, 5 mm steps, constant speed 0.6-2.0 m/s, before today's change, 12 seeds each: no fall, roll <= 7.7 deg, no resonance at one speed. The tilt of 12-22 deg comes from
  stops and starts; the wheel peaks of 1300-1400 N from hopping, which the tips' push fed because it also pushed while the robot went up.
- New in ride.py: tips push only while it comes down (VZ); steer() takes rocking out by small turns into the fall. ONE run (seed 304, 1.5 m/s with stops):
  pitch 19.5 -> 6.9 deg, roll 9.0 -> 2.4 deg, wheel 1387 -> 500 N. Comparison of 6 settings x 8 seeds x 2 speeds, noisy sensors, was running on Colab (tools/sts.py).
- Falls from 0.29 m: ten of ten attitudes get up, tips 57 mm or more apart. Turning capped at 2 rad/s: 116 deg/s on the spot, tip side load <= 70 N, 80 N once at 2 m/s.
- mk3/out/bench_lowlevel.json and score_lowlevel.json are OLD (kerb table of an earlier controller); regenerate with the final code.

Next
1. Slabs: 100 runs each, `python3 sts.py 4 slabs 'range(300,400)' 1.5 ''` and slabs20 at 1.0 m/s; wanted: no fall, pitch < 8 deg, wheel < 838 N. Then cobbles, asphalt. Then release a snapshot to the autonomy work.
2. Kerb table again (`lowlevel.py --procs 4 --cases DIR kerbs10`), body contact at 120 mm, rear tip, tip overlap on the way down; then with cargo.
3. Slopes, self-weighing with payload mass, all bench parts nominal and with cargo, both json files, energy, step time; then the stairs module.

Known faults: cobbles only 0.4-0.7 m/s, tilt up to 31 deg (before today's change); weighing finds the centre of mass but not the mass and needs level ground; 200 N of overlap rule on tips
depends on the unchanged contact softness in sim/model.py; the front tip's clutch creeps 40 mm/s under pull; edge peaks differ by up to 20 N between machines.
