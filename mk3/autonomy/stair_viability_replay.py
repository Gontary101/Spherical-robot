"""Replay archived 2 ms stair-study torques and extract centroidal data.

Run as a standalone process. No changes to the frozen controller or its recorder.
See ../handoff/stair_viability.md for inputs and the sampled timing convention.
"""

import argparse
import csv
import gzip
import os
from pathlib import Path
import sys

import numpy as np


DT = 0.002
R_NOSE = 0.009
COLUMNS = (
    "seed step command_s tick retreat mass_kg axle_x_m x_m h_m vx_m_s vz_m_s "
    "K_Nms wheel_Nm front_Nm rear_Nm other_Nm rear_N"
).split()


def load_simulator():
    # roll imports 'fast' and 'model' by name. Pin C6 *before* importing roll,
    # including the modules fast would otherwise find under today's mk3/.
    root = Path(__file__).resolve().parents[1]
    c6 = root / "autonomy/tools/c6"
    stairs = root / "stairs/next"
    sys.path[:0] = [str(c6), str(c6 / "sim"), str(c6 / "control"), str(stairs)]
    os.environ["TREAD"] = "best"
    import spec
    import model
    import worlds
    import roll
    import mujoco

    for module, path in (
        (spec, c6 / "spec.py"),
        (model, c6 / "sim/model.py"),
        (worlds, c6 / "sim/worlds.py"),
        (roll, stairs / "roll.py"),
    ):
        if Path(module.__file__).resolve() != path:
            raise RuntimeError(f"Unexpected simulator module {module.__file__}")
    if mujoco.__version__ != "4.2.0":
        raise RuntimeError("Historical fast.py needs the MuJoCo 4.2.0 layout")
    return roll, mujoco


def windows(r):
    """Match observe.py. Exclude first riser with ground support geometry."""
    commands = np.flatnonzero(
        (r[:-1, 26] == 2) & (r[1:, 26] == 0) & (r[1:, 23] == 1)
        & (r[:-1, 23] == 1) & (r[1:, 35] == 0) & (r[1:, 24] > 1)
    ) + 1
    for k in commands:
        step = int(r[k, 24])
        end = k
        while end < len(r) and r[end, 23] == 1 and r[end, 24] == step and r[end, 35] == 0:
            end += 1
        if k < 50 or end == len(r):
            raise ValueError("Incomplete lift window")
        yield k, end, step, int(r[end, 35] > 0)


def contact_moments(mj, m, d, x, z, group):
    """World-y moment of external contacts about (x, 0, z)."""
    moments = np.zeros(4)
    rear = np.zeros(3)
    wrench = np.empty(6)
    for i, contact in enumerate(d.contact):
        first, second = contact.geom
        a, b = m.geom_bodyid[first], m.geom_bodyid[second]
        if (a == 0) == (b == 0):
            continue  # contacts internal to the robot or to the environment
        mj.mj_contactForce(m, d, i, wrench)
        # MuJoCo returns the wrench acting on the second geom, in contact axes.
        if b == 0:
            wrench *= -1
        force, torque = wrench.reshape(2, 3) @ contact.frame.reshape(3, 3)
        idx = group.get(second if a == 0 else first, 3)
        moments[idx] += (contact.pos[2] - z) * force[0] - (contact.pos[0] - x) * force[2] + torque[1]
        if idx == 2:
            rear += force
    return *moments, np.linalg.norm(rear)


def replay(path, roll, mj):
    seed = int(path.stem)
    if not (33000 <= seed < 34000):
        raise ValueError(f"{seed} is outside the nominal proof blocks")
    with np.load(path) as trace:
        if trace["o"][10] == 12:
            return
        r = trace["r"]
        if r.shape[1] != 58 or not np.array_equal(r[:, 18], np.arange(len(r)) * DT):
            raise ValueError("Expected the archived 58-column 2 ms trace")
        os.environ["MUR"] = ".6,.9" if seed >= 33800 else ".66,.75"
        if 33200 <= seed < 33400 or 33600 <= seed < 33800:
            os.environ["LOAD"] = "4"
        else:
            os.environ.pop("LOAD", None)
        f = roll.Flight(.1286, .320, n=7, jitter=.005, seed=seed)
        f.sample(np.random.default_rng(seed), 1.)
        tread = f.tread_()
        f.check()
        for key, actual in (("x", f.Xr), ("z", f.Hr), ("nb", f.nb), ("mu", f.par["mu"]),
                            ("load", f.par["load"]), ("mass", f.par["mass"])):
            if not np.array_equal(trace[key], actual):
                raise ValueError(f"{path} differs from C6 at {key}")
    m, d = f.m, f.d
    if f.sub != 1 or m.opt.timestep != DT or m.nbody != 9:
        raise ValueError("Expected the original single-substep C6 flight")
    group = {m.geom(name).id: j // 2 for j, name in enumerate(roll.FG)}
    load, compression = np.zeros(2), np.zeros(2)
    clutch = f.ix[8]
    blocks = list(windows(r))
    cursor = 0
    for n, row in enumerate(r):
        if not (np.array_equal(d.qpos[:3], row[44:47]) and np.array_equal(d.qvel[:3], row[47:50])):
            raise ValueError(f"{seed} diverged at tick {n}")
        m.dof_damping[clutch] = f.nb[7] if d.qvel[clutch] < 0 else .0005
        d.ctrl[:] = row[19:23]  # already delayed and torque limited
        roll.tread_step(*f.ptr, tread, load, compression)
        if cursor == len(blocks) or n < blocks[cursor][0] - 50:
            continue
        k, end, step, retreat = blocks[cursor]
        # implicit integration advanced qpos/qvel, while subtree_com, cvel and
        # contacts still refer to the pre-integration state used in this step.
        mj.mj_subtreeVel(m, d)
        x, z = f.Xr[step], f.Hr[step] - R_NOSE
        yield (
            seed, step, r[k, 18], n-k, retreat, f.par["mass"], row[44]-x,
            d.subtree_com[1, 0]-x, d.subtree_com[1, 2]-z, d.subtree_linvel[1, 0],
            d.subtree_linvel[1, 2], d.subtree_angmom[1, 1],
            *contact_moments(mj, m, d, x, z, group)
        )
        if n == end:
            cursor += 1
            if cursor < len(blocks) and blocks[cursor][0] - 50 <= n:
                raise ValueError("Overlapping windows")
    f.same()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("traces", type=Path)
    parser.add_argument("output", type=Path, help="centroidal samples (.csv.gz)")
    args = parser.parse_args()
    files = sorted(args.traces.glob("33[0-9][0-9][0-9].npz"))
    if not files:
        parser.error("No nominal traces found")
    roll, mj = load_simulator()
    with gzip.open(args.output, "xt", newline="") as out:
        writer = csv.writer(out)
        writer.writerow(COLUMNS)
        for file in files:
            print(file.stem, flush=True)
            writer.writerows(replay(file, roll, mj))


if __name__ == "__main__":
    main()
