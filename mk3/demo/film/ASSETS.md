# External assets of the film

Files live in `assets/` (git-ignored). Nothing else is taken from outside; robot, motion and world come from this repository.

| What | Used for | Licence | Source |
|---|---|---|---|
| Microsoft Rocketbox avatars: Male_Adult_02, 07, 08, 12, Female_Adult_05, 09, 13, 14 (meshes, rigs, textures) | pedestrians; materials rebuilt in `people.py` | MIT, Copyright (c) 2020 Microsoft (licence text below) | https://github.com/microsoft/Microsoft-Rocketbox, GLB conversion https://huggingface.co/datasets/codepawl/rocketbox-avatars-glb |
| Rocketbox motion clips: f/m idle-neutral-01, f-idle-look-around-01, m-idle-look-around-02, m-idle-waiting-01, f-cell-phone-textmessage, f/m gestic-listen-accept-01 | standing people | MIT, same | https://huggingface.co/datasets/codepawl/rocketbox-motions-glb |
| CMU Graphics Lab Motion Capture Database: trials 07_02, 08_03, 12_02, 16_15 (walk) | walk cycles, retargeted in `people.py` | free for all uses; credit: "The data used in this project was obtained from mocap.cs.cmu.edu. The database was created with funding from NSF EIA-0196217." | http://mocap.cs.cmu.edu, skeleton GLB https://huggingface.co/datasets/codepawl/cmu-mocap-glb |
| Poly Haven: urban_street_04 (HDRI), asphalt_02, concrete_pavement, concrete_floor_worn_001 | stand-in scene only, while `world/out/campus.blend` does not exist | CC0 | https://polyhaven.com |
| Poppins | titles | SIL OFL 1.1 | `render/fonts`, https://fonts.google.com/specimen/Poppins |
| three.js | preview only | MIT | https://threejs.org |

The avatars are generic characters made by artists, not scans of identifiable people.

To rebuild: put the avatar GLBs (`engine/<name>/<name>.glb`) in `assets/rocketbox/`, the idle clips (`skeleton/`) in
`assets/rocketbox/idle/`, the CMU clips (`skeleton/`) as `assets/cmu/<id>.glb`, then `$BPY people.py build` and `$BPY people.py gaits`.

MIT License (Rocketbox): Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated
documentation files (the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy,
modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished
to do so, subject to the following conditions: The above copyright notice and this permission notice shall be included in all copies or
substantial portions of the Software. THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT
LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR
COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
