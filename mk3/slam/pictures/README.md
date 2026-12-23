# Pictures of the localisation (French captions)
`slam_schema.jpg` how it works, `slam_carte.jpg` the map one counted drive made (111, 357 m, version 1), `slam_boucle.jpg` the same drive with its odometry made 3 % worse on purpose, without and with recognised places.
`src/` draws them from the files of that drive (scratch folder `slam/keep/`: `keep2.tar`, unpacked beside the scripts, and `t111n111_k.npz`, put into its `keep/out/`): `prep.py`, then `b.py`, `th.py` (needs small_gicp), `d.py`, then `node shot.js` with the Poppins fonts of `render/fonts` in `f/`.
