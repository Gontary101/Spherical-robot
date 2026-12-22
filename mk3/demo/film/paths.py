"""Where this machine keeps the programs that are not in git. For each name: the environment, then out/paths.json (this machine only, not in git), then a default.
    BPY      Blender 5.0.1 as a Python module (../cloud/setup.sh python)       FPY      python with numpy, pillow, opencv, OpenEXR, OpenColorIO: finish.py
    GPU_SH, CPU_SH, COLAB      only for rented Colab machines (render.py, up.sh, tools/robot.sh, tools/bare_test.sh): copies of mk3/handoff/tools/gpu.sh, cpu.sh, colab.sh
Without Colab: here.sh.      python3 paths.py <name>  prints one."""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__)); FILE = os.path.join(HERE, "out", "paths.json"); TOOLS = os.path.join(HERE, "..", "..", "handoff", "tools")
VENV = os.environ.get("MK3_VENV") or os.path.expanduser("~/.cache/gyra/blender")
DEFAULT = dict(BPY=f"{VENV}/bin/python", FPY=f"{VENV}/bin/python", GPU_SH=f"{TOOLS}/gpu.sh", CPU_SH=f"{TOOLS}/cpu.sh", COLAB=f"{TOOLS}/colab.sh")


def place(name):
    if os.environ.get(name): return os.environ[name]
    if os.path.exists(FILE):
        p = json.load(open(FILE)).get(name)
        if p and os.path.exists(p): return p
    return DEFAULT[name] if os.path.exists(DEFAULT[name]) or name not in ("BPY", "FPY") else sys.executable


if __name__ == "__main__": print(place(sys.argv[1]))
