"""
Loose leaves that would touch the robot, somebody or a moved thing are left out of the film:

    python3 leaves.py <fall.npz of the build that is rendered>       -> ../world/fall_out.json (names, read by wind.pose), leaves.json (which takes were checked)

Use this and not "wind.py check": that one takes the place of a shot among the shots recorded so far, the film takes its place in the whole list
(filmspec.film, "wind"), so that a recording that arrives later does not shift the wind of the others. The final render refuses a shot whose take,
leaves or place are not the ones checked here.
"""
import broke  # noqa: F401  first: no error reads like a verdict
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE]; sys.path.append(os.path.join(HERE, "..", "world"))
import filmspec as FS  # noqa: E402
import wind  # noqa: E402

real = FS.film


def film(path=None):
    F = real(path)
    for s in F["shots"]: s["start"] = s["wind"] * F["fps"]
    return F


def main():
    if len(sys.argv) != 2: sys.exit(__doc__)
    FS.film = film; wind.check(None, os.path.abspath(sys.argv[1])); FS.film = real
    d = json.load(open(os.path.join(HERE, "..", "world", wind.OUT))); shots = {}
    for s in real()["shots"]:
        if s["scene"] == "campus": o = FS.inputs(s); shots[s["id"]] = [o["rec"], o["shot"], o["wind"]]
    json.dump(dict(key=d["key"], shots=shots), open(FS.LEAVES, "w"), indent=0); print("checked:", *shots); sys.exit(0 if shots else "no shot in town has a recording")


if __name__ == "__main__": FS.checked(main)
