# Pictures of the localisation (French captions)
`slam_schema.jpg` how it works, with the numbers of version 3 (new drives 261 to 263 and 271 to 274); `slam_carte.jpg` the map that version 3 made in one counted drive (271, 357 m); `slam_boucle.jpg` drive 111 with its odometry made 3 % worse on purpose, without and with recognised places (version 1).
`src/` draws them, in one folder with the Poppins fonts of `render/fonts` in `f/` and the files of the drives in `keep/out/` (scratch folder `slam/keep/`):
- map: `t271_k.npz` (keyframes, from `odom.py`) and `t271_L.npz` (from `slam.py`), then `prep2.py`, `d.py`, `node shot.js carte`
- scheme: `keep2.tar` unpacked and `t111n111_k.npz`, then `th.py` (needs small_gicp), the first half of `d.py`, `node shot.js schema`
- loops: the same files, `prep.py`, `h.npy` = `ren.height(own)` as in `prep2.py`, `b.py`, `node shot.js boucle`
