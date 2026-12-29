# GYRA Mk3

A spherical robot with two independently driven treaded hemispheres and two folding arms. The arms lift clear for balanced rolling and deploy to support the body on obstacles.

[Run the model](mk3/README.md) · [Open engineering issues](HANDOFF.md) · [Mechanical evidence](mk3/evidence/mechanics/) · [Motion trials](mk3/evidence/motion/) · [Film](mk3/demo/)

![GYRA Mk3 deploying its front arm in the workshop](mk3/demo/images/deployment.jpg)

*Frame 696 of Gravité, a simulation film. The [edition record](mk3/handoff/film_edition.md) identifies the geometry and controller behind each sequence.*

## Current design

| Property | Mk3 engineering baseline |
|---|---|
| Width across the shell | 629.4 mm |
| Empty mass, arms folded and mast down | 35.686142 kg |
| Centre of mass | 20.31 mm below the axle |
| Assembly | 1,261 parts and 454 screwed joints |
| Drive and support | Two wheel motors, two arm motors and freewheeling tip rollers |
| Sensors | Retractable LiDAR mast, depth cameras, IMU and wheel odometry |

**CAD and simulation only. Hardware release is blocked.** The most urgent work is to retain the folded arms under shock, check joint capacity and loaded clearance, and validate braking and stair support. The [handoff](HANDOFF.md) lists the evidence, next experiments and acceptance criteria.

## Run a first check

On Linux with Python 3.13 and [uv](https://docs.astral.sh/uv/), start with a shallow clone to skip archived models and large scene files.

```sh
git clone --depth 1 https://github.com/Gontary101/Spherical-robot.git
cd Spherical-robot
uv venv --python 3.13 .venv
uv pip install --python .venv/bin/python -r mk3/requirements.txt
.venv/bin/python mk3/current.py check
```

The check loads the reference CAD table and compiles the unloaded MuJoCo model. Expect **35.6860 kg** after rounding each simulated body. It takes no motion steps. See the [run guide](mk3/README.md) for a mission, a CAD rebuild and optional system dependencies.

## Work in this tree

| Area | Start here |
|---|---|
| Shape, fasteners, wheel, frame and arms | [Dimensions](mk3/spec.py) · [Parametric CAD](mk3/cad/) · [Load cases](mk3/handoff/load_basis.md) |
| Dynamics and locomotion | [Simulator](mk3/sim/) · [Control](mk3/control/) · [Stairs](mk3/stairs/) · [Braking](mk3/bench/getup_power/BRAKING.md) |
| Autonomy | [Navigation](mk3/autonomy/BENCHMARK.md) · [Mapping](mk3/slam/) · [Guide tracking](mk3/evidence/motion/) · [Object recognition](mk3/recognition/report_study/) |
| Gravité | [22-shot cut and delivery checksums](mk3/handoff/film_edition.md) · [Production tools](mk3/demo/film/tools/cinema/) · [Optional Blender town](mk3/demo/world/scene/) |
| Research history | [Indexed technical notes](mk3/handoff/) · [Replay sources](mk3/README.md#recover-earlier-work) |

`main` carries a single robot design. Three top-level directories preserve paths used by Mk3 and its recorded evidence. They contain only the [CAD kernel](cad/build/lib.py), [terrain generator](sim/terrain.py) and [licensed typefaces](render/fonts/).
