"""Record one independent, surveyed campus recovery using the active guided simulation."""

import argparse
import json
import math
import os
import runpy
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from snapshot import C7, MK3, build, check, digest

DT = 0.002
SURVEY = 1500
HEADING = math.radians(38.0)
JOINTS = ("wheelL", "wheelR", "armF", "armR")


def write(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")


def bootstrap(home):
    """Import the same simulation, controller and sensor models for recording and replay."""
    check(home)
    if os.getenv("GYRA_MK3_MASSES"):
        raise ValueError("external mass tables are not used in this experiment")
    os.environ.update(GYRA_MK3_SNAPSHOT=str(home), GYRA_STANDS="")
    sys.path.insert(0, str(MK3 / "demo/film"))
    import takes as t  # installs the selected simulation and control import paths

    import capture_filter
    import getup_match
    import mapped
    import recovery_sensor

    for module, folder in [
        (t.model, "sim"),
        (t.LL, "control"),
        (getup_match, "control"),
        (capture_filter, "control"),
        (recovery_sensor, "control"),
        (t.model.S, ""),
    ]:
        if Path(module.__file__).resolve().parent != home / folder:
            raise RuntimeError(f"unexpected import {module.__file__}")
    if t.DT != DT:
        raise ValueError("sensor cadence differs")
    return t, mapped.Mapped


def pack_model():
    """Use C7's own voltage and current law as a parallel calculation with identical motor speeds."""
    before = sys.path.copy()
    try:
        archived = runpy.run_path(str(C7 / "sim/model.py"))
    finally:
        sys.path[:] = before
    return archived["Robot"].apply, archived["BATTERY"][2]


class Capture:
    def __init__(self, t, mapped, robot, seed, pack):
        self.r = robot
        self.ll = t.LL.LowLevel()
        self.range = mapped(robot, self.ll, seed)
        self.sensor = t.model.Sensors(robot, seed)
        self.frames = {}
        self.imu = []
        self.commands = []
        self.estimates = []
        self.motors = []
        self.voc = t.model.S.VBUS
        self.apply, limits = pack
        self.shadow = SimpleNamespace(
            qd=robot.qd,
            mast_goal=0.0,
            vbus=self.voc,
            voc=self.voc,
            amps_max=0.0,
            rpack=limits,
            tau=np.zeros(4),
            aid=robot.aid,
            d=SimpleNamespace(ctrl=np.zeros_like(robot.d.ctrl)),
        )

    def read(self, i, truth):
        # Only the sensor models see the true pose. Keep their 17 inertial/encoder
        # fields and raw range arrays. Discard synthetic localisation and azimuth.
        from capture_filter import pack

        sample = pack(self.sensor.read())
        self.imu.append(sample)
        frame = None
        if i % 50 == 0:
            self.range.s, self.range.k, self.range.t = truth, i, i * DT
            raw = self.range.sense()
            frame = (raw["lidar"], *raw["depth"])
            for k, q in zip("LFB", frame):
                self.frames[k + str(i)] = q.copy()
        return sample, frame

    def advance(self, driver, i, sample, frame):
        demand = driver.step(i, sample, frame)
        self.commands.append([*demand, self.ll.mast])
        s = driver.s
        self.estimates.append([*s["pos"], s["yaw"], s["v"], s["vz"]])
        w = [self.r.qd(n) for n in JOINTS]
        self.apply(self.shadow, demand, self.ll.mast)
        self.r.apply(demand, self.ll.mast)
        self.motors.append([*w, *self.r.tau, *self.shadow.tau, self.shadow.vbus, self.shadow.amps])
        if not np.array_equal(self.shadow.tau, self.r.tau):
            raise RuntimeError(f"C7 battery changes delivered torque at step {i}, stop the trial")
        self.r.step()

    def save(self, path):
        np.savez_compressed(
            path, imu=self.imu, tau=self.commands, estimated=self.estimates, motors=self.motors, **self.frames
        )
        return dict(
            samples=len(self.commands),
            lowest_bus_V=float(min(row[-2] for row in self.motors)),
            peak_current_A=float(self.shadow.amps_max),
            open_circuit_V=self.voc,
            identical_torque=True,
        )


def survey(t, mapped, pack, G, h, x, y, out):
    import getup_match
    from recovery_sensor import Driver

    r = t.C.robot(G, pos=(x, y, 0.4), masses=t.model.load_masses())
    t.worlds.place(r, h, x, y, HEADING, standing=True)
    capture = Capture(t, mapped, r, 0, pack)
    driver = Driver(capture.ll)
    for i in range(SURVEY):
        capture.advance(driver, i, *capture.read(i, r.state()))
    if len(driver.logs) != 30 or capture.ll.mode != "drive":
        raise ValueError("stationary map acquisition failed")
    features = getup_match.survey_cloud(
        dict(imu=np.array(capture.imu), estimated=np.array(capture.estimates), **capture.frames)
    )
    return driver.nav, features, capture.save(out / "survey.npz")


def run(out, roll, seed, delay):
    out.mkdir(parents=True)
    home = out / "snapshot"
    signature = build(home)
    t, mapped = bootstrap(home)
    from recovery_sensor import Driver, preflight

    pack = pack_model()
    cfg = t.TAKES["getup"]
    if cfg.get("people") or cfg.get("kick") or not cfg["stowed"]:
        raise ValueError("the surveyed site must be static and the robot folded")
    x, y, yaw = cfg["at"]
    G = t.C.geoms()
    h = t.C.height(G)
    prior, features, standing = survey(t, mapped, pack, G, h, x, y, out)
    print("survey", standing, flush=True)
    r = t.C.robot(G, pos=(x, y, 0.4), masses=t.model.load_masses())
    t.worlds.place(r, h, x, y, yaw, standing=False)
    m, d = r.m, r.d
    a = math.radians(roll) / 2.0
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    d.qpos[3:7] = [cy * math.cos(a), cy * math.sin(a), sy * math.sin(a), sy * math.cos(a)]
    height = t.side_release(m, d, float(h(x, y)))
    capture = Capture(t, mapped, r, seed, pack)
    first = capture.read(SURVEY, r.state())
    start = time.perf_counter()
    alignment, match = preflight(prior, *first, features)
    match["registration_wall_ms"] = 1000 * (time.perf_counter() - start)
    print("preflight", match, flush=True)
    driver = Driver(capture.ll, prior, alignment, delay // 2)
    info = dict(
        take="getup",
        release_roll_deg=roll,
        release_height_m=height,
        mapped=driver.logs,
        survey=dict(
            manifest=signature,
            seed=seed,
            lag_ms=delay,
            heading_deg=math.degrees(HEADING),
            match=match,
            standing=standing,
            prior_sha256=digest(out / "survey.npz"),
            method="Separate stationary survey, first stereo frame registration before release",
        ),
    )
    loads = t.Loads(r)
    rec = t.Recorder(r, G, info=info)
    truth = []
    modes = []
    base = m.body("base").id
    for i in range(round(cfg["T"] / DT)):
        s = r.state()
        truth.append([*s["pos"], s["yaw"], s["v"], s["vz"]])
        packet = first if i == 0 else capture.read(i + SURVEY, s)
        capture.advance(driver, i + SURVEY, *packet)
        mode = capture.ll.mode
        loads.step(r, i * DT, d.xpos[base], mode)
        if not modes or modes[-1][1] != mode:
            modes.append((round(i * DT, 2), mode))
        rec.tick(mast=r.mast, s=s)
    info.update(modes=modes, loads=loads.result(), electrical=capture.save(out / "recovery.npz"))
    info["survey"]["recovery_sha256"] = digest(out / "recovery.npz")
    np.save(out / "actual.npy", truth)
    if check(home) != signature:
        raise RuntimeError("source changed during run")
    rec.save(str(out / "getup.json"))
    files = {
        p.name: digest(p)
        for p in (out / "getup.json", out / "actual.npy", out / "survey.npz", out / "recovery.npz")
    }
    write(out / "evidence.json", dict(manifest=signature, files=files))
    print("motion", modes, "wheels", rec.out["press"], "electrical", info["electrical"], flush=True)
    failures = [a for a in t.steps.recording(t.FS.load(out / "getup.json")) if a[1] > a[2]]
    reason = t.FS.load_limits(rec.out)
    if reason or rec.out["scrapes"] or failures or modes[-1][1] != "drive":
        raise SystemExit(
            f"Rejected take {reason}, scrapes {rec.out['scrapes']}, trajectory {failures}, final {modes[-1]}"
        )


if __name__ == "__main__":
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("out", type=Path, help="new output directory")
    args.add_argument("--roll", type=int, choices=(99, 100, 101), default=100)
    args.add_argument("--seed", type=int, default=1)
    args.add_argument("--lag-ms", type=int, default=150)
    opts = args.parse_args()
    if not 0 <= opts.lag_ms < 200 or opts.lag_ms % 2:
        args.error("choose a multiple of 2 ms below 200 ms")
    run(opts.out.resolve(), opts.roll, opts.seed, opts.lag_ms)
