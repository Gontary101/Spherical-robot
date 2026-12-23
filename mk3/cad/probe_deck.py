"""Reproduce the front deck hot spot from LC5 at b7a5db0. Simulation only.

    python mk3/cad/probe_deck.py [--refine]

Same loads, supports, allowable stress and exclusions as calc_drop.arms.
One fixed LC5 state plus the two critical states each of LC7 and LC7b. A finer calculation tests mesh sensitivity, without
searching for another worst case. The supported variants use the LC8 model
as diagnostics only. They cannot change the LC5 verdict.
"""
import argparse
from types import SimpleNamespace

import numpy as np

import calc_drop as D
import calc_plate as CP


def support(fr):
    """The relative motion of the two seats in the local arm frame (calc_drop.arms)."""
    t, a, b = D.arm_seats(fr)
    tt = np.tile(t, 2)[:, None]
    m = tt * (fr.motion(a, t * CP.C0) - fr.motion(b, t * CP.C0))
    q = tt * (fr.motion(b, t * D.TRUNNION) - fr.motion(a, t * D.TRUNNION))
    soft = (q[0, fr.key["trunnion x"]] + q[2, fr.key["trunnion z"]]) / 2
    return SimpleNamespace(C=m[:, [fr.key[f"arm {i}"] for i in range(6)]], inv={}, soft=soft)


def cases(pl):
    state, = [(F, p) for F, p, tag, _ in CP.states("LC5", [-50]) if tag == (-50, 1., -46., -1)]
    F, at = state
    original = CP.on_ring(F, at)
    yield "LC5 unsupported", {f"arm {i}": x for i, x in enumerate(original)}
    for k, play in ((1e10, 0.), (CP.K_TILT, CP.PLAY), (CP.K_LOW, CP.PLAY)):
        for gap in (0., CP.GAP):
            v, *_, reaction = CP.two_supports(pl, F, at, k, play, gap)
            # Equal and opposite reaction at the second seat. Resultant and
            # moment about the actuator must match the unsupported load.
            np.testing.assert_allclose(v + CP.on_ring(-reaction, D.TRUNNION), original, rtol=1e-10, atol=1e-8)
            yield (f"diagnostic K={k:g} gap={gap:g}",
                   {f"arm {i}": x for i, x in enumerate(v)} |
                   {"trunnion x": -reaction[0], "trunnion z": -reaction[2]})


def run(refine):
    point = (150., -56., -85.)
    level = D.FINER / 1.6 if refine else D.FINER
    fr = D.Frame(real="R", fine=[(point, level)] if refine else [])
    print(f"front LC5, -50 deg, motor +1, wheel y -46, side -1. {len(fr.X)} nodes, local size {level:g} mm", flush=True)
    D.arm_loads(fr)
    fr.solve()
    rep = D.Report(fr)
    titles, loads = zip(*cases(support(fr)))
    W = np.stack([rep.comb(load) for load in loads], 1)
    sel = (rep.own == fr.names.index("deck")) & rep.judged
    T, c = rep.T[sel], rep.c[sel]
    stress = fr.stress(T, W)
    if not np.isfinite(stress).all() or np.any(stress.max(axis=0) <= 0):
        raise ValueError("invalid stress solution")
    need, sy = CP.CASES["LC5"][2], rep.SY["deck"]
    # Volumes below count entire elements flagged at any Gauss point. They
    # describe the extent of the hot spot, not a plastic-zone prediction.
    vol = D.volumes(fr.X, T)
    for title, v in zip(titles, stress.T):
        i = v.argmax()
        print(f"{title}: {v[i]:.3f} MPa at {np.round(c[i], 2).tolist()}, SF {sy/v[i]:.4f} "
              f"(needs {need:g}), elements over {sy/need:g} / {sy:g} MPa "
              f"{vol[v > sy/need].sum():.2f} / {vol[v > sy].sum():.2f} mm3")
    failed = stress[:, 0].max() * need > sy
    # Compare like with like at the old extrema. Keep the plate exclusions
    # from calc_drop.arms and check all pieces at these two angles.
    t, _, _ = D.arm_seats(fr)
    rep.judged &= D.arm_mask(rep.c, t)
    for name in ("LC7", "LC7b"):
        q = [(CP.say(tag), {f"arm {i}": x for i, x in enumerate(CP.on_ring(F, at))})
             for F, at, tag, _ in CP.states(name, [-10., 60.], (0.,)) if tag[2:] == (-46., -1)]
        if len(q) != 2:
            raise ValueError(f"{name} load definition changed")
        rep.judge(f"{name} unsupported, two fixed states", q, CP.CASES[name][2])
    return int(failed or rep.bad > 0)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--refine", action="store_true")
    raise SystemExit(run(parser.parse_args().refine))
