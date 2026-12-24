"""Simulate the complete campus in world coordinates. Record observations, commands and contacts."""

import argparse
import ast
import hashlib
import json
import math
from collections import deque
from pathlib import Path

import numpy as np
from prepare import DT, MK3, PILOT, activate, need, sha, write

CHANNELS = [
    "swing",
    "pitch_rate",
    "roll",
    "roll_rate",
    "yaw",
    "w",
    "qF",
    "qR",
    "dF",
    "dR",
    "wl",
    "wr",
    "v",
    "vy",
    "vz",
]


def observer(r):
    # Load the original independent mission judge without importing another pilot.
    src = MK3 / "autonomy/play.py"
    tree = ast.parse(src.read_text())
    body = [
        n
        for n in tree.body
        if (isinstance(n, ast.ClassDef) and n.name == "Loads")
        or (isinstance(n, ast.Assign) and getattr(n.targets[0], "id", "") == "FOLDED")
    ]
    need(len(body) == 2, "mission judge changed")
    ns = {"np": np, "math": math, "DT": DT}
    exec(compile(ast.Module(body, []), str(src), "exec"), ns)  # noqa: S102 - the two project definitions above
    return ns["Loads"](r)


def geometry(L, r, screen):
    import mujoco as mj

    origin = np.array([L.X_STAIR - 1.0, sum(L.STAIR_Y) / 2, L.Z1])
    X = np.asarray(screen["X"])
    H = np.asarray(screen["H"])
    need(
        np.array_equal(X, np.r_[0.0, 1.0 + np.arange(7) * 0.32])
        and np.array_equal(H, np.arange(8) * L.RISE),
        "different surveyed flight",
    )
    need(
        np.allclose(origin, [6.58, -1.30, 0.12], rtol=0, atol=1e-12),
        "campus axes changed",
    )
    q = mj.MjData(r.m)
    mj.mj_forward(r.m, q)

    def ray(x, y, z, axis):
        hit = np.zeros(1, np.int32)
        d = mj.mj_ray(
            r.m, q, origin + [x, y, z], np.array(axis, float), None, 1, -1, hit
        )
        need(d >= 0, "missing stair")
        return float(d), r.m.geom(hit[0]).name

    rows = []
    for i, (x, h) in enumerate(zip(X[1:], H[1:])):
        for y in (-0.6, 0.6):
            # The landing bed is flush with the last riser up to 12 mm below the top.
            # Probe the lower block just below the 9 mm nosing and above that bed.
            forward, name = ray(x - 0.1, y, h - 0.0105, [1, 0, 0])
            down, top = ray(x + 0.1, y, h + 0.09, [0, 0, -1])
            nose, edge = ray(x - 0.1, y, h - 0.002, [1, 0, 0])
            name0 = f"stair{i}"
            need(
                (name, top, edge) == (name0, name0 + "_t", name0 + "_e"),
                "mismatched physical step",
            )
            rx = forward - 0.1
            rz = 0.09 - down
            rn = (
                nose - 0.1 - L.STEP_R + math.sqrt(L.STEP_R**2 - (L.STEP_R - 0.002) ** 2)
            )
            need(max(abs(rx), abs(rz), abs(rn)) < 2e-5, f"riser {i + 1} {rx} {rz} {rn}")
            rows.append(
                [i + 1, x + origin[0], y + origin[1], h + origin[2], rx, rz, rn]
            )
    return origin, {
        "origin_m": origin.tolist(),
        "axes": ["forward (+x)", "left (+y)", "up (+z)"],
        "scale": 1.0,
        "rise_m": L.RISE,
        "run_m": L.RUN,
        "radius_m": L.STEP_R,
        "probes": rows,
    }


def state(packet):
    return dict(pos=packet[:3], **dict(zip(CHANNELS, packet[3:])))


class Sensors:
    """Same synthetic map errors as the climb trials, including a biased heading rate."""

    def __init__(self, screen, origin):
        self.origin = origin
        self.nb = np.array(screen["errors"])
        self.g = np.random.RandomState(int(self.nb[6])).normal
        self.x0 = screen["params"]["x"]
        self.edges = self.x0 + (np.array(screen["X"]) - self.x0) * (1 + self.nb[2])
        self.h = np.array(screen["H"])
        self.n = len(self.h) - 1

    def initial(self):
        g = self.g
        a, b = g(0, 0.012) - 0.004, g(0, 0.013)
        return np.array(
            [
                self.edges[1] + a + g(0, 0.011),
                self.edges[2] + a + g(0, 0.021),
                self.h[1] + b,
                self.h[2] + b + g(0, 0.005),
            ]
        )

    def packet(self, q):
        g, n = self.g, self.nb
        obs = q.copy()
        p = q["pos"] - self.origin
        p[0] += (p[0] - self.x0) * n[2]
        p[2] += n[5]
        obs["swing"] -= n[0]
        obs["roll"] += n[1]
        obs["v"] = q["v"] * (1 + n[2]) + g(0, n[3])
        obs["vz"] += g(0, n[3])
        obs["w"] += n[16] / 0.03 * 0.00035
        return np.array([*p, *[obs[k] for k in CHANNELS]])

    def view(self, i):
        n, h, x, g = self.n, self.h, self.edges, self.g
        a = g(0, 0.0135)
        return np.array(
            [
                x[min(i + 1, n)] + a + g(0, 0.012) - 0.024,
                x[i + 2] + a + g(0, 0.015) - 0.019 if i + 2 <= n else math.nan,
                h[i] - h[i - 1] + g(0, 0.010) - 0.001,
                h[i + 1] - h[i] + g(0, 0.0045) if i + 1 <= n else math.nan,
            ]
        )


def driver(first, screen):
    import stairs

    c = stairs.StairClimber(*first, len(screen["H"]) - 1)
    c.g[34] = screen["errors"][16]
    return c


def contacts(r, k, root):
    import mujoco as mj

    d = r.d
    f = np.empty(6)
    for j in np.flatnonzero(root[d.contact.geom].any(axis=1)):
        a, b = d.contact.geom[j]
        robot, wall = (a, b) if root[a] else (b, a)
        if d.contact.exclude[j] or d.contact.efc_address[j] < 0:
            continue
        mj.mj_contactForce(r.m, d, j, f)
        sign = 1.0 if robot == b else -1.0
        normal = sign * d.contact.frame[j, :3]
        force = sign * (d.contact.frame[j].reshape(3, 3).T @ f[:3])
        yield [
            k,
            robot,
            wall,
            d.contact.dist[j],
            *d.contact.pos[j],
            *normal,
            *force,
            f[0],
            d.contact.friction[j, 0],
        ]


def telemetry(d):
    """The endpoint pose for record.tick. Leave the start-of-step contact axes intact."""
    import mujoco as mj

    rot = np.empty(9)
    mj.mju_quat2Mat(rot, d.qpos[3:7])
    yaw = math.atan2(rot[3], rot[0])
    return {
        "pitch": math.atan2(-rot[6], math.hypot(rot[0], rot[3])),
        "w": float(rot[6:] @ d.qvel[3:6]),
        "v": float(d.qvel[0] * math.cos(yaw) + d.qvel[1] * math.sin(yaw)),
    }


def run(folder, seed, out):
    manifest = activate(folder)
    import campus
    import layout as L
    import model
    import mujoco as mj
    import record
    import worlds

    screen_path = folder / f"screen-{seed}.json"
    screen = json.loads(screen_path.read_text())
    need(
        screen["manifest_sha256"] == sha(folder / "manifest.json")
        and screen["seed"] == seed,
        "screen belongs to another test",
    )
    need(
        not screen["issues"]
        and screen["result"][10] == 0
        and screen["result"][0] == L.NSTEP,
        "compiled rejection",
    )
    out.mkdir(parents=True)
    p = screen["params"]
    err = screen["errors"]
    geoms = campus.geoms()
    r = campus.robot(geoms, mu=p["mu"])
    m, d = r.m, r.d
    origin, survey = geometry(L, r, screen)
    b = r.bid["base"]
    need(
        m.opt.timestep == DT and p["load"] == 0 and abs(p["mass"] - r.mass) < 1e-9,
        "different timestep, mass or payload",
    )
    need(
        np.array_equal(m.body_ipos[b], screen["compiled_base_ipos"])
        and np.array_equal(m.body_inertia[b], screen["compiled_base_inertia"]),
        "base inertia or mast",
    )
    worlds.place(
        r, campus.height(geoms), origin[0] + p["x"], origin[1] + p["y"], p["yaw"]
    )
    for name in ("wheelL", "wheelR"):
        m.geom_friction[r.gid[name], 0] = p["mu"]
    for name in ("tipF", "tipR", "tipFi", "tipRi"):
        m.geom_friction[r.gid[name], 0] = min(p["mu"], 0.85)
    mj.mj_forward(m, d)
    need(
        r.mast == model.MAST["UP"]
        and m.body_ipos[b, 2] == r.mast0[0] + r.mast0[2] * r.mast,
        "raised mast",
    )
    signals = Sensors(screen, origin)
    first = signals.initial()
    pilot = driver(first, screen)
    import sys

    for name in PILOT[:-1]:
        need(
            Path(sys.modules[name[:-3]].__file__).resolve() == folder / "driver" / name,
            f"wrong driver module {name}",
        )
    need(
        len(pilot.mem) == manifest["mem"] and 0.8 <= L.X_STAIR - d.qpos[0] <= 1.0,
        "memory or approach",
    )
    lag = int(err[4])
    queue = deque([np.zeros(4)] * lag)
    info = {
        "take": "stairs",
        "seed": seed,
        "variant": manifest["variant"],
        "mem": manifest["mem"],
        "mass_kg": r.mass,
        "cargo_kg": 0.0,
        "friction": p["mu"],
        "driver": "StairClimber",
        "survey": survey,
        "screen_sha256": sha(screen_path),
        "manifest_sha256": sha(folder / "manifest.json"),
        "compiled_loads": screen["peaks"],
        "capture_sha256": sha(Path(__file__)),
        "prepare_sha256": sha(Path(__file__).with_name("prepare.py")),
        "md5": {
            n: hashlib.md5((folder / "driver" / n).read_bytes()).hexdigest()
            for n in PILOT
        },
        "note": "Independent simulation on seven surveyed steps. Synthetic noisy poses and map readings. No payload.",
    }
    rec = record.Recorder(r, geoms, info=info)
    meter = observer(r)
    rec.tick(mast=r.mast, s=r.state())
    root = m.body_rootid[m.geom_bodyid] == b
    names = [m.geom(i).name for i in range(m.ngeom)]
    stop = None
    status = "timeout"
    modes = []
    readings = []
    data = {
        n: []
        for n in (
            "qpos",
            "qvel",
            "packet",
            "command",
            "delayed",
            "torque",
            "phase",
            "estimate",
            "energy",
            "edge",
        )
    }
    points = []
    for k in range(int(80 / DT)):
        if k:
            # xmat left by mj_step still describes the beginning of the previous interval.
            mj.mj_kinematics(m, d)
        q = r.state()
        packet = signals.packet(q)
        if pilot.wants_view:
            look = signals.view(pilot.i)
            readings.append([k, pilot.i, *look])
            pilot.look(*look)
        command = pilot.step(state(packet))
        queue.append(command)
        delayed = queue.popleft()
        for name, value in (
            ("qpos", d.qpos),
            ("qvel", d.qvel),
            ("packet", packet),
            ("command", command),
            ("delayed", delayed),
            ("phase", pilot.mem),
            ("estimate", pilot.s),
        ):
            data[name].append(value.copy())
        mode = pilot.mode
        if not modes or modes[-1][1:] != [mode, pilot.i]:
            modes.append([k * DT, mode, pilot.i])
            print(seed, *modes[-1], d.qpos[:3], flush=True)
        r.apply(delayed, 1.0)
        data["torque"].append(r.tau.copy())
        r.step()
        need(
            not r.refined_samples,
            "unexpected loose-object subdivision in reserved lane",
        )
        points.extend(contacts(r, k, root))
        data["edge"].append(r.edge_loads().copy())
        data["energy"].append(r.energy)
        meter.step(r, (k + 1) * DT, d.xpos[b], mode)
        rec.tick(mast=r.mast, s=telemetry(d))
        if pilot.refused or pilot.gave_up:
            status = pilot.reason or "gave up"
            break
        if abs(q["lean"]) > 0.6 or abs(q["swing"]) > 1.6 or abs(q["yaw"]) > 0.8:
            status = "fell"
            break
        if pilot.done and d.qpos[0] > L.X_SQ + 0.9 and stop is None:
            stop = k + 1
        if stop is not None and k + 1 - stop >= round(1.0 / DT):
            status = "completed"
            break
        if d.qpos[0] > L.X_SQ + 3.0:
            status = "overran landing"
            break
    raw = out / "raw.npz"
    np.savez_compressed(
        raw,
        **data,
        first=first,
        views=np.asarray(readings).reshape(-1, 6),
        contact=np.asarray(points).reshape(-1, 15),
        names=names,
        channels=CHANNELS,
        final_qpos=d.qpos,
        final_qvel=d.qvel,
        dt=DT,
    )
    info.update(
        loads=meter.result(),
        modes=[[t, mode] for t, mode, _ in modes],
        phases=modes,
        end=status,
        steps=pilot.i - 1,
        elapsed_s=(k + 1) * DT,
        torque_rms=np.sqrt(np.mean(np.square(data["torque"]), axis=0)).tolist(),
        raw_sha256=sha(raw),
    )
    rec.save(out / "stairs.json")
    write(out / "checksums.json", {n: sha(out / n) for n in ("stairs.json", "raw.npz")})
    print(status, info["loads"], rec.out["forces"], flush=True)
    need(status == "completed", "campus failure, diagnostic files only")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("seed", type=int)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    run(args.directory.resolve(), args.seed, args.output)
