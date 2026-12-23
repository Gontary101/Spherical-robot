"""Is a seed the same drive every time? Prints a checksum of every state of the robot and every command, second by second, so that two runs show from when on they
differ.    repeattest.py "<scenario>/<episode>" [seconds] [scenario/episode driven before it in the same process]
Same machine twice, other PYTHONHASHSEED, after another episode: all have to be the same to the last digit. Another kind of processor may differ in the
last digit of a sum, and the drive multiplies that: note the machine with every counted run."""
import hashlib, os, platform, sys
sys.path.insert(0, os.environ.get("AUT", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")))
import numpy as np
import bench

T = float(sys.argv[2]) if len(sys.argv) > 2 else 30.0


class Stop(Exception):
    pass


def drive(name, out=None):
    h, due = hashlib.sha1(), [1.0]
    sc, ep = name.rsplit("/", 1)

    def hook(w, sim, au):
        c = au.cmd
        h.update(np.array([*sim.plane_xy(), sim.s["yaw"], sim.s["v"], sim.s["w"], c["v"], c["w"]], float).tobytes())
        h.update(np.nan_to_num(au.map.h, nan=-9.0).tobytes())
        if sim.t >= due[0]:
            due[0] += 1.0
            if out is not None:
                out.append((round(sim.t, 1), h.hexdigest()[:8], *np.round(sim.plane_xy(), 3)))
        if sim.t > T:
            raise Stop
    try:
        bench.episode(sc, int(ep), 500, True, hook)
    except Stop:
        pass


if __name__ == "__main__":
    if len(sys.argv) > 3:
        drive(sys.argv[3])
    out = []
    drive(sys.argv[1], out)
    cpu = next((l.split(":")[1].strip() for l in open("/proc/cpuinfo") if l.startswith("model name")), platform.processor())
    print(sys.argv[1], "| code", bench.CODE, "| hash seed", os.environ.get("PYTHONHASHSEED", "-"), "| before it:", sys.argv[3] if len(sys.argv) > 3 else "-", "|", platform.node(), cpu)
    print(" ".join("%g:%s" % q[:2] for q in out))
    print("end at", *out[-1][2:])
