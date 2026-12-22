# Body module: state at handoff
Files final on disk: cad/body.py, calc_body.py, calc_plate.py (new), wiring.py, README.md (limit of use, bench test); assemble.py names screws with washer correctly.

Finished, on the tree with the frozen wheel (1,007 parts):
- checks --full 0 problems; sequence proven; fea body all passed: LC1 26.5, LC2 44.5, LC3 6.93, LC6 13.0, LC7 at the trunnion 5.59, mast box 3.68, pack 3.29 (2.14 needed).
- Far plate alone at the worst of all arm angles: LC5 2.07, LC7 1.79 (1.5 needed), LC7b 1.52 (1.2 needed).
- calc_body 67 checks, 42 wires, 0 below minimum. Lowest: air in the computer's housing 1.00 (1.0 needed; the J401's own 60 C limit is passed above about 30 C outside, standing still).
- Robot 34.69 kg empty. Centre of mass below the axle: empty 22.6 mm, 2 kg per drawer 34.7, 2 kg only in the rear bay 17.68 (15 needed).
- Smallest gap under load so far 0.62 mm: arm tube / press nut of a pack screw, LC5 (first run, LC5 and LC7 done).
- Sweep: the pack screw it complained about (0.93 mm) is changed to M5 x 16; the arm agent reports it proven clear on 8c008ad.

Still running on the rented machine "cad": calc_plate.py, folder /content/w/body/res/plate3.txt; copy at scratchpad/body/run3.log. Open in it: gap under load for LC7b and the folded arm.
- Fetch: CPU_SESSION=cad scratchpad/env/cpu.sh get body res <file>.tgz. If the machine is gone: python3 mk3/cad/calc_plate.py (about 5 GB; last line must be PLATE HOLDS, NOTHING TOUCHES).
- If its numbers for the bench test differ from cad/README.md (3.6 mm, 1.4 mm, 6.1 mm), correct the README.

Missing for "body frozen": only that last line. Then the freeze run on one commit.
Open for calc_arm.py (61810 row): it uses 47 N m; the upper bound is 49 in LC7 and 57 in LC7b. Tried on a copy: factors 1.09 and 1.20 (1.0 needed), file not changed.
