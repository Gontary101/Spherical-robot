# Stairs (mk3/stairs): climbing step by step, full MuJoCo
State 22 Dec 10:50 UTC: NOT reached (goal: 9 of 10 valid at 128.6 mm rise x 340 and 320 mm tread, 7 risers). No climb is valid under the edge limit yet.
Idea: rest in the notch, both tips down (mode 0), then cross one nosing (mode 1) on references over the contact angle; 82 numbers per table.
- ctl.py controller up, ctld.py down; roll.py/fast.py full MuJoCo run; plan.py planar twin (10x faster); cl.py evaluation with verdict; sweep.py settings; opt3.py training (CMA-ES).
- `python3 cl.py up 128.6 320 tables/c320_a.npy 8 10100` (env J processes, N steps, STIFF tyre factor, SUB finer time step).
- stairs.py, params.json, test_stairs.py: OLD tables from before the edge law, to be regenerated with mkpar.py. Do not quote their numbers.
Measured with the new edge law of the tyre (sim/model.py), numba 0.64 here, tuning seeds, no final proof:
- 128.6x320 c320_a (seeds 10100-10107): 2 of 8 up, 0 valid; edge peak per wheel 720 and 583 N in those two (limit 540), tip wheel 194 N, side 12 N, body contact 0, 31 s for 7 steps.
- 128.6x320 tab130up_k2 (seeds 10000-10011): 7 of 12 up, 0 valid, median edge peak 720 N. 130x320 same table: 2 of 5 up, 661 and 835 N.
- 128.6x340: 0 of 12 up in MuJoCo with the old tables (10000-10011); p340b only trained in the twin, does not get up either.
- Half time step (old tyre law): tip overlap beyond the rule stays .05-.17 mm; seed 9600 is .16-.17, above the .15 allowed.
- Down: never run in MuJoCo with the new laws. Tyre 1.5x stiffer: not run.
Running: rented machine, folder stairs: training of c320.npy until about 11:07 UTC. Here: training of p340b.npy (twin) until about 11:35 UTC.
Known faults:
- Main fall: after a crossing the front arm is still low, its tip hits the next riser about 100 mm below the tread and the robot turns over backwards.
- Edge peaks: wheels slip and hop at 45-30 deg, land at 15 deg, bounce to 500-830 N.
- 340 mm: the front tip cannot reach the tread after the next (598 mm needed, 583 possible) and stops the robot near the edge.
Next: 1. test in ctl.py mode 0 a faster lift (70 N m, no body swing term) while the tip is below its tread near the riser, and a_rel .15/.3 (lift earlier).
2. keep the wheels on the edge (less drive slip, arms carry less) until the peak is below 540 N; then 340. 3. 100 fresh seeds per geometry, STIFF=1.5, then down.
