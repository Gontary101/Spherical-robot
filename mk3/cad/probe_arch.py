"""Four unsupported front-arm states on the integrated 7075 side plate.

Both side plates are drilled CAD shapes. The frame uses its common 70 GPa
modulus and the assembled mass properties. Section labels are by centroid,
including the root above the actuator, without a material interface.

    python mk3/cad/probe_arch.py --size 1.2
    python mk3/cad/probe_arch.py --size .75
"""
import argparse

import numpy as np

import calc_drop as D

FOCUS = ((226., -68., 41.), (234., -62., -73.), (148., -65., 176.), (0., -65., 229.))


def quality(x):
    """Shape of a linear-sided tetrahedron, 1 for a regular tetrahedron."""
    q = np.array([x[i] - x[j] for i in range(4) for j in range(i)])
    return np.sqrt(2) * abs(np.linalg.det(x[1:] - x[0])) / np.mean((q*q).sum(1))**1.5


def cases(name):
    for F, at, tag, _ in D.CP.states(name, [-10., 60.], (0.,), "F"):
        if tag[2:] == (-46., -1):
            yield D.CP.say(tag), {f"arm {i}": v for i, v in enumerate(D.CP.on_ring(F, at))}


def run(h):
    if not np.isfinite(h) or h <= 0:
        raise ValueError("positive mesh size required")
    fr = D.Frame(real="R", fine=[(p, h) for p in FOCUS])
    T = fr.el["plate_R"]
    c = fr.X[T[:, :4]].mean(1)
    arch = c[:, 1] < -D.B.YO
    print(f"Integral front plate, local target {h:g} mm, {len(fr.X)} nodes, "
          f"{arch.sum()} arch elements, {len(T)-arch.sum()} plate elements, "
          f"E = {D.E_AL/1000:g} GPa", flush=True)
    D.arm_loads(fr)
    fr.solve()
    rep = D.Report(fr)
    sy = rep.SY["plate_R"]
    valid = rep.judged[rep.own == fr.names.index("plate_R")] & D.arm_mask(c, D.arm_seats(fr)[0])
    if not valid[arch].all():
        raise ValueError("arch hidden by a seat exclusion")
    volume = D.volumes(fr.X, T)
    failed = False
    for name in ("LC7", "LC7b"):
        need = D.CP.CASES[name][2]
        labels, loads = zip(*cases(name))
        if len(labels) != 2:
            raise ValueError("unexpected number of load cases")
        W = np.stack([rep.comb(load) for load in loads], 1)
        vm = fr.stress(T, W)
        if not np.isfinite(vm).all() or (vm.max(0) <= 0).any():
            raise ValueError("invalid stresses")
        for piece, mask in (("arch", arch), ("plate", ~arch & valid)):
            ids = np.flatnonzero(mask)
            if not len(ids):
                raise ValueError(f"no judged elements in {piece}")
            for j, state in enumerate(labels):
                i = ids[vm[ids, j].argmax()]
                peak = vm[i, j]
                over = volume[ids][vm[ids, j] > sy/need].sum()
                failed |= peak * need > sy
                print(f"{name} {state} {piece}: {peak:.3f} MPa of {sy/need:.3f}, SF {sy/peak:.4f} "
                      f"(need {need:g}) at {c[i].round(3).tolist()}, shape {quality(fr.X[T[i, :4]]):.5f}, "
                      f"{over:.3f} mm3 of elements above criterion", flush=True)
    return int(failed)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--size", type=float, default=1.2)
    raise SystemExit(run(parser.parse_args().size))
