"""Accepted contacts between the campus vehicle and non-ground geometry."""


def obstacles(sim):
    # Sim.kind marks fixed and movable solids with 1 and actors with 2.
    m = sim.r.m
    return {m.geom(i).name for i in range(m.ngeom) if sim.kind[i] in (1, 2)}


def physical_contacts(onsets, obstacles, start=0.):
    """Count by thing, rearming after more than one second out of contact."""
    rows = sorted((a, b, name, force, impulse) for name, entries in onsets.items()
                  if name.split(" / ")[1] in obstacles for a, b, force, impulse in entries)
    out, current = [], {}
    for a, b, pair, peak, impulse in rows:
        part, thing = pair.split(" / ")
        first, last = round(start+a, 6), round(start+b, 6)
        if thing not in current or round(first-current[thing]["last_s"], 6) > 1.:
            current[thing] = dict(thing=thing, first_s=first, last_s=last, records=[])
            out.append(current[thing])
        event = current[thing]
        event["last_s"] = max(last, event["last_s"])
        event["records"].append(dict(part=part, first_s=first, last_s=last,
                                     peak_N=peak, first40ms_Ns=impulse))
    return out


class PulseLog:
    """Accepted substeps when the full recorder does not provide onsets.

    The simulator can roll back any trial integration. Capture copies only
    the current force values. Accumulate exclusively on acceptance.
    """
    def __init__(self, sim):
        import numpy as np
        self.r, self.kind = sim.r, np.asarray(sim.kind)
        self.start = self.last = float(sim.r.d.time)
        self.onsets, self.remaining = {}, {}
        self.samples = 0

    def capture(self):
        import numpy as np
        d, m = self.r.d, self.r.m
        normal = {}
        if d.ncon:
            # Only penetrating robot/obstacle pairs. Keep the 100 Hz
            # mission's classification, including people and loose bodies.
            k = self.kind[d.contact.geom]
            robot = k == 3
            obstacle = (k == 1) | (k == 2)
            pair = (robot[:, 0] & obstacle[:, 1]) | (robot[:, 1] & obstacle[:, 0])
            indices = np.flatnonzero(pair & (d.contact.dist < 0))
            if indices.size:
                import mujoco
                force = np.zeros(6)
                for j in indices:
                    a, b = d.contact.geom[j]
                    x, y = (a, b) if k[j, 0] == 3 else (b, a)
                    name = f"{m.geom(int(x)).name} / {m.geom(int(y)).name}"
                    mujoco.mj_contactForce(m, d, int(j), force)
                    normal[name] = normal.get(name, 0.) + float(force[0])
        return float(d.time), normal

    def accept(self, t, normal):
        dt = t-self.last
        if not 0. < dt <= self.r.m.opt.timestep+1.e-8:
            raise ValueError("missed or repeated physics step in the contact ledger")
        stamp = round(t-self.start, 6)
        for name, f in normal.items():
            rows = self.onsets.setdefault(name, [])
            if name not in self.remaining:
                rows.append([stamp, stamp, 0., 0.])
            row = rows[-1]
            row[1] = stamp
            width = min(dt, self.remaining.get(name, .040))
            if width > 1.e-10:
                row[2] = max(f, row[2])
                row[3] += width*f
        self.remaining = {name: max(0., self.remaining.get(name, .040)-dt) for name in normal}
        self.last = t
        self.samples += 1

    def tick(self):
        for row in self.r.refined_samples or (self.capture(),):
            self.accept(*row)


def observe_legacy(sim, recorder):
    """Wrap the old recorder callbacks without adding any recording columns."""
    if "onsets" in recorder.out:
        return
    log = recorder._obstacle_log = PulseLog(sim)
    capture, accept = recorder._sample_contacts, recorder._accept_contacts

    def sample():
        return *capture(), log.capture()

    def commit(*row):
        accept(*row[:-1])
        log.accept(*row[-1])

    recorder._sample_contacts = sim.r.sample_contacts = sample
    recorder._accept_contacts = commit


def attach(score, sim, recorder):
    """Report the exact recording interval. Preserve the 100 Hz score and verdict."""
    log = recorder if isinstance(recorder, PulseLog) else getattr(recorder, "_obstacle_log", None)
    if log is not None:
        if abs(log.last-sim.r.d.time) > 1.e-8:
            raise ValueError("incomplete accepted contact ledger")
        if recorder is not log and log.samples != recorder.out["forces"]["samples"]:
            raise ValueError("inconsistent contact and force sample counts")
        elapsed, onsets = log.last-log.start, log.onsets
    else:
        elapsed, onsets = recorder._forces.elapsed, recorder.out["onsets"]
    start = round(float(sim.t-elapsed), 6)
    if start < 0:
        raise ValueError("recording begins before the mission")
    events = physical_contacts(onsets, obstacles(sim), start)
    score["refined_touches"] = events
    score["score"]["refined_touches"] = len(events)
    score["contact_window_s"] = [start, round(float(sim.t), 6)]
