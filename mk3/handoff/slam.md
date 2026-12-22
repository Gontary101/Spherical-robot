# Localisation and mapping (mk3/slam/) - handoff, 22 Dec 16:45 UTC
State: step 1 (odometry) measured; steps 2 to 4 (loop closure, relocalisation, map in pieces) not begun. Results and limits: slam/README.md.
- Use `lio.py` (own Kalman filter + small_gicp), not RKO-LIO (1.1 to 3.0 % over 100 m in the tests) and not KISS-ICP (fails, cause not found).
- Four test drives with all faults: 0.34 to 0.40 % over 100 m, heading at most 0.90 deg off, farthest off 0.89 m.
- OPEN, FIRST: the map of lio.py leans 13 to 15 deg against gravity when the drive starts in motion (it takes the vertical from the first 0.1 s). Fix: start from a standstill or level with the filter's own
  gravity vector `g`; score the lean against gravity WITHOUT aligning the start (score.py aligns, that hid it); then new drives with 3 s of standstill at the beginning and new seeds.
  The seeds 101 to 104 are used up.
- Not finished: RKO-LIO on 104, the four test drives without faults, a second noise seed on 101 and 102.
- Loop closure is to be tested also with the odometry made worse on purpose (1 % and 3 %) and after a blind or carried robot. Map in pieces: base is autonomy's proposal (cut at Atlas.learn,
  12 x 12 m, own pose, rolling map never corrected, only a new p2m); design to autonomy before code.
How to run: a drive (autonomy/tools/drive.py or slam/drives.py), cast.py (with --glass --mixed), odom.py, score.py odom|model|table. Scripts for the rented machine "cad" and all results lie outside git in
/tmp/claude-0/s/525340786753/scratchpad/slam/ (drives/*.sh, rs.sh, up.sh, res/); the scans only on "cad" in /content/w/slam/data. Python packages there: /content/w/slam/py (casting), py2 (odometry).
