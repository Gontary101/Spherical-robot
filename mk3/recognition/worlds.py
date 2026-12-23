"""Small random worlds for belief.py: points and tracks only, no driving software. Seeds 0 to 127 have been looked at (42 and 121 showed a fault of belief.py), 128 on have not.
    python3 worlds.py <seeds a-b> [mixed 0-1] [alike] [names]
Six things of 0.4 m radius, the guide and two others who walk, stand and cross each other's way for 32 s; two false names on things. mixed: share of the looks that are anybody's (0.43: one look puts the same person
before another in 65 % instead of 87 %). alike: all three are dressed the same. names: the LiDAR makes no track of the two others,
only the camera knows them, and they get a new number again and again.
Printed: share of the time (from 3 s) in which the robot follows or slowly nears the guide, nobody, somebody else; seconds in which somebody else is surely followed; worlds below 80 %."""
import math
import sys

import numpy as np

import test_recognition as T


def world(s):
    r = np.random.default_rng([s, 77])
    things = [r.uniform((2, -5), (9, 5)) for _ in range(6)]

    def way(x, t, n):
        P = [(0, *x)]
        for _ in range(n):
            for _ in range(50):
                a, p = r.uniform(-math.pi, math.pi), np.array(P[-1][1:])
                y = p + r.uniform(2, 4) * np.array([math.cos(a), math.sin(a)])
                if 1 <= y[0] <= 9 and abs(y[1]) <= 5 and all(np.linalg.norm(p + k * (y - p) - d) > .7 for k in np.linspace(0, 1, 12) for d in things):
                    break
            else:
                continue
            t += np.linalg.norm(y - p) / r.uniform(.5, 1.1)
            P.append((t, *y))
            if r.random() < .4:
                t += r.uniform(1, 5)
                P.append((t, *y))
        return P
    things = [d for d in things if np.linalg.norm(d - (1.8, 0)) > .9]
    P = way((1.8, 0), 2.0, 8)
    P.insert(1, (2.0, 1.8, 0))
    wear = r.permutation(7)
    return dict(guide=T.walk(*P), **{f"other{i}": T.walk(*way(r.uniform((3, -5), (9, 5)), r.uniform(0, 6), 8)) for i in range(2)}), things, wear


def run(s, mixed=0.0, alike=False, names=False):
    people, things, wear = world(s)
    out, _ = T.drive_belief(people, 32, things, wear={n: int(wear[0 if alike else i]) for i, n in enumerate(people)}, seed=s, search=True, mixed=mixed, untracked=[n for n in people if n != "guide"] if names else (),
                            false=[(8, 11, *(things[0] - (.4, 0))), (18, 21, *(things[-1] - (.4, 0)))])
    g, sure = people["guide"], [q for q in out if q[0] > 3 and q[1] == "follow"]
    a, b = T.right(out, g, 3, 32)
    return a, 1 - a - b, b, .1 * sum(math.dist(q[2], g(q[0])) >= .7 for q in sure)


if __name__ == "__main__":
    a, b = [int(q) for q in sys.argv[1].split("-")]
    L = np.array([run(s, float(sys.argv[2]) if len(sys.argv) > 2 else 0.0, "alike" in sys.argv, "names" in sys.argv) for s in range(a, b + 1)])
    print(f"{len(L)} worlds: guide {L[:, 0].mean():.1%}, nobody {L[:, 1].mean():.1%}, somebody else {L[:, 2].mean():.1%} (worst {L[:, 2].max():.0%}); surely followed somebody else {L[:, 3].sum():.1f} s in all, "
          f"at most {L[:, 3].max():.1f} s; below 80 %: {int((L[:, 0] < .8).sum())} {[a + int(i) for i in np.flatnonzero(L[:, 0] < .8)]}")
