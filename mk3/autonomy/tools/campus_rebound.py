"""Observe the first five seconds of the staged football's flight in campus25.

Run in an unmodified extracted package with the same arguments as campus_impulse.
Keep the packaged 1.1 s observer and its verdict. This second, passive channel
also records later collisions. It does not qualify a run for single-impact use.
"""
import hashlib
import json
from pathlib import Path
import sys

import mujoco as mj
import numpy as np


MANIFEST = "90ef70c1e125752cb519b6c27ae5f9e24ff9bac55ffb5207b42649891994e57b"
OBSERVER = "7b91e1be48d728efe2456157cd8aa5efaa6c10cc99162130bb8ee475b5ead91a"
WINDOW_S = 5.


def sha(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def measure(robot, geom, q, v, stamp):
    """Read the solver's full contact frame, including non-penetrating margins."""
    m, d = robot.m, robot.d
    pairs = []
    for j in np.flatnonzero((d.contact.geom == geom).any(axis=1)):
        contact = d.contact[j]
        first, second = contact.geom
        sign = 1. if second == geom else -1.
        other = m.geom(int(first if sign > 0 else second)).name
        force = np.zeros(6)
        mj.mj_contactForce(m, d, int(j), force)
        basis = sign * contact.frame.reshape(3, 3)
        pairs.append(dict(other=other, depth_m=float(-contact.dist),
                          normal=basis[0].tolist(), normal_N=float(force[0]),
                          tangential_N=(basis[1:].T @ force[1:3]).tolist(),
                          force_N=(basis.T @ force[:3]).tolist()))
    return dict(t=round(stamp, 10), h=float(m.opt.timestep),
                q=d.qpos[q:q+7].tolist(), v=d.qvel[v:v+6].tolist(),
                acc=d.qacc[v:v+6].tolist(), passive=d.qfrc_passive[v:v+6].tolist(),
                applied=d.qfrc_applied[v:v+6].tolist(), contacts=pairs)


class Rebound:
    """Capture attempts and keep only accepted refinements, like the recorder."""

    def __init__(self, meter, robot):
        self.steps = []
        self.samples = 0
        self.original_capture = meter._sample_contacts
        self.original_commit = meter._accept_contacts
        self.primary = self.original_capture.__self__
        self.meter, self.robot = meter, robot
        if self.primary.meter is not meter or self.primary.start != 0.:
            raise ValueError("use a fresh daily round with the packaged observer")
        meter._sample_contacts = robot.sample_contacts = self.capture
        meter._accept_contacts = self.commit

    def capture(self):
        sample = self.original_capture()
        p = self.primary
        launch = p.data["event_s"]
        stamp = sample[0] - self.meter.t0
        row = None
        if launch is not None and launch < stamp <= launch + WINDOW_S + 1.e-6:
            row = measure(self.robot, p.i, p.q, p.v, stamp)
        return *sample, row

    def commit(self, *sample):
        self.original_commit(*sample[:-1])
        self.samples += 1
        if sample[-1] is not None:
            self.steps.append(sample[-1])

    def report(self, primary):
        if self.samples != primary["samples"] or primary["observer_sha256"] != OBSERVER:
            raise ValueError("incomplete sample series or different primary observer")
        if self.steps[:len(primary["steps"])] != primary["steps"]:
            raise ValueError("the two observation channels disagree")
        return dict(start_s=0., window_s=WINDOW_S, event_s=primary["event_s"],
                    samples=self.samples, primary_steps=len(primary["steps"]),
                    observer_sha256=sha(Path(__file__)), steps=self.steps)


def main():
    if sha(Path("SHA256SUMS")) != MANIFEST:
        raise ValueError("use the trusted campus25 archive")
    root = Path.cwd() / "mk3" / "autonomy"
    sys.path[:0] = [str(root/"tools"), str(root)]
    if sha(root/"tools"/"campus_impulse.py") != OBSERVER:
        raise ValueError("unexpected impact observer")
    import campus_impulse
    import campus_take
    output = Path(sys.argv[sys.argv.index("--output")+1])
    install = campus_take.observe
    channels = []

    def observe(trial, meter, air, scans, scan_steps):
        channels.append(Rebound(meter, trial.sim.r))
        return install(trial, meter, air, scans, scan_steps)

    campus_take.observe = observe
    status = campus_impulse.main()
    channel, = channels
    impact = output/"impact.json"
    data = channel.report(json.loads(impact.read_bytes()))
    data.update(impact_sha256=sha(impact), manifest_sha256=MANIFEST)
    with (output/"rebound.json").open("x") as stream:
        json.dump(data, stream, separators=(",", ":"), allow_nan=False)
    return status


if __name__ == "__main__":
    sys.exit(main())
