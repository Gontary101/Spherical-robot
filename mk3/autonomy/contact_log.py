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


def attach(score, sim, recorder):
    """Report the exact recording interval. Preserve the 100 Hz score and verdict."""
    start = round(float(sim.t-recorder._forces.elapsed), 6)
    if start < 0:
        raise ValueError("recording begins before the mission")
    events = physical_contacts(recorder.out["onsets"], obstacles(sim), start)
    score["refined_touches"] = events
    score["score"]["refined_touches"] = len(events)
    score["contact_window_s"] = [start, round(float(sim.t), 6)]
