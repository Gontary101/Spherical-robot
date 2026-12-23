"""Many drives of trial.py, two at a time (AT_ONCE=<n> for more), for a decision with a fixed mark: it ends as soon as the mark cannot be reached any more. Drives that are there already are not repeated.
    python3 many.py <folder> <mode> <seeds ...>       "follow me", day, the person stops on the way
The mark (set by the coordinator before the table was driven): a drive is good if the person arrives with the robot, it followed the right one at least 80 % of the time, was at most 3 s in one piece behind somebody else and
touched nobody while it moved. At least 10 of 12 must be good, and at least 5 of 6 of the seeds 20 to 25, on which nothing was tuned."""
import json
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
AT_ONCE = int(os.environ.get("AT_ONCE", 2))
BAD, BAD_NEW = 2, 1                                         # so many drives may fail: of all, of the seeds from 20 on


def good(r):
    """[] if the drive reaches the mark, else what is missing."""
    s = r["share"]
    return [n for n, bad in (("not arrived", not r["finished"]), (f"right {s['right']:.0%}", s["right"] < .8), (f"{s['longest_wrong_s']} s behind somebody else", s["longest_wrong_s"] > 3),
                             ("touch while moving", r["people"]["robot_moved"] > 0), (f"less {r['less']}", r["less"] > 0)) if bad]


def read(folder, mode, seed):
    try:
        with open(f"{folder}/{mode}_{seed}.jsonl") as f:
            return next((json.loads(q) for q in f if q.startswith("{")), None)
    except FileNotFoundError:
        return None


def over(done):
    bad = [s for s, r in done.items() if r is None or good(r)]
    return len(bad) > BAD or sum(s >= 20 for s in bad) > BAD_NEW


def main(folder, mode, *seeds):
    os.makedirs(folder, exist_ok=True)
    todo, runs, done = [int(s) for s in seeds], {}, {}
    while todo or runs:
        for s, p in list(runs.items()):
            if p.poll() is not None:
                del runs[s]
                r = done[s] = read(folder, mode, s)
                print(time.strftime("%X"), mode, s, "no result, see the text" if r is None else (good(r) or "good", r["seconds"], r["share"], "touches", len(r["touches"]), [q[2] for q in r["steps"]], r["machine"]), flush=True)
        if mode == "with" and over(done):                    # the drives under way go on to their end, no new one starts
            todo = []
        while todo and len(runs) < AT_ONCE:
            s = todo.pop(0)
            r = read(folder, mode, s)
            if r is not None:
                done[s] = r
                continue
            with open(f"{folder}/{mode}_{s}.txt", "w") as f:
                runs[s] = subprocess.Popen([sys.executable, "trial.py", "follow", f"{folder}/{mode}_{s}.jsonl", mode, "day", str(s), "stops"], cwd=HERE, stdout=f, stderr=subprocess.STDOUT)
        time.sleep(2)
    n = [s for s, r in done.items() if r and not good(r)]
    print(f"{mode}: {len(n)} of {len(done)} driven are good, {sum(s >= 20 for s in n)} of {sum(s >= 20 for s in done)} from seed 20 on;", "the mark is missed" if over(done) else "the mark can still be reached" if len(done) < 12 else "the mark is reached", flush=True)


if __name__ == "__main__":
    main(*sys.argv[1:])
