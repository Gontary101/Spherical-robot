"""Read-only accepted-step observer for an independent campus replay.

Install around the archived Recorder's two callbacks. Rejected refinements
never reach the second callback. Nothing is written to the recording or
to the mission's score. The sidecar belongs to this replay only.
"""
import hashlib
import json
from pathlib import Path
import sys

import mujoco as mj
import numpy as np
from contact_log import obstacles, physical_contacts


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


class Observer:
    def __init__(self, trial, meter):
        self.trial, self.meter = trial, meter
        r = trial.sim.r
        m = r.m
        self.i = i = m.geom("ball0_0").id
        b = m.geom_bodyid[i]
        self.q, self.v = int(m.jnt_qposadr[m.body_jntadr[b]]), int(m.body_dofadr[b])
        self.sample, self.accept = meter._sample_contacts, meter._accept_contacts
        meter._sample_contacts = r.sample_contacts = self.capture
        meter._accept_contacts = self.commit
        names = obstacles(trial.sim)
        self.start = trial.sim.t
        self.data = dict(start_s=self.start, gravity=m.opt.gravity.tolist(), mass_kg=float(m.body_mass[b]),
                         offset_m=m.body_ipos[b].tolist(), geometry_m=m.geom_pos[i].tolist(),
                         damping=m.dof_damping[self.v:self.v+6].tolist(),
                         armature=m.dof_armature[self.v:self.v+6].tolist(), obstacles=sorted(names),
                         event_s=None, steps=[], samples=0)
        self.seen = 0

    def capture(self):
        sample = self.sample()
        events = self.trial.stage.log
        if self.seen < len(events):
            for e in events[self.seen:]:
                if e["event"] == "ball_hits":
                    if self.data["event_s"] is not None:
                        raise ValueError("two throws in one replay")
                    self.data["event_s"] = e["t"]
            self.seen = len(events)
        stamp = sample[0] - self.meter.t0 + self.start
        event = self.data["event_s"]
        if event is None or not event < stamp <= event+1.100001:
            return *sample, None
        r = self.trial.sim.r
        m, d = r.m, r.d
        q, v = self.q, self.v
        pairs = []
        for j in np.flatnonzero((d.contact.geom == self.i).any(axis=1)):
            x, y = d.contact.geom[j]
            sign = 1. if y == self.i else -1.
            other = m.geom(int(x if sign > 0 else y)).name
            local = np.zeros(6)
            mj.mj_contactForce(m, d, int(j), local)
            basis = sign*d.contact.frame[j].reshape(3, 3)
            pairs.append(dict(other=other, depth_m=float(-d.contact.dist[j]), normal=basis[0].tolist(),
                              normal_N=float(local[0]), tangential_N=(basis[1:].T @ local[1:3]).tolist(),
                              force_N=(basis.T @ local[:3]).tolist()))
        row = dict(t=round(stamp, 10), h=float(m.opt.timestep),
                   q=d.qpos[q:q+7].tolist(), v=d.qvel[v:v+6].tolist(), acc=d.qacc[v:v+6].tolist(),
                   passive=d.qfrc_passive[v:v+6].tolist(), applied=d.qfrc_applied[v:v+6].tolist(),
                   contacts=pairs)
        return *sample, row

    def commit(self, t, touches, now, forces, torque, edge, row):
        self.accept(t, touches, now, forces, torque, edge)
        self.data["samples"] += 1
        if row is not None:
            self.data["steps"].append(row)

    def report(self):
        if self.data["samples"] != self.meter.out["forces"]["samples"]:
            raise ValueError("observer missed accepted samples")
        return dict(self.data, contacts=physical_contacts(self.meter.out["onsets"],
                                                        set(self.data["obstacles"]), self.start))


def main():
    import campus_take
    if len(sys.argv) < 3 or sys.argv[1] != "daily_round":
        raise ValueError("use the original daily_round arguments")
    output = Path(sys.argv[sys.argv.index("--output")+1])
    install = campus_take.observe
    observer = []

    def observe(trial, meter, air, scans, scan_steps):
        observer.append(Observer(trial, meter))
        return install(trial, meter, air, scans, scan_steps)

    campus_take.observe = observe
    status = campus_take.main()
    sidecar = observer[0].report()
    sidecar.update(recording_sha256=digest(output/"daily_round.json"),
                   metrics_sha256=digest(output/"metrics.json"), observer_sha256=digest(Path(__file__)))
    with (output/"impact.json").open("x") as f:
        json.dump(sidecar, f, separators=(",", ":"), allow_nan=False)
    return status


if __name__ == "__main__":
    sys.exit(main())
