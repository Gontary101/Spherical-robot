#!/usr/bin/env bash
# Prepares a Linux machine with an NVIDIA GPU (Colab) for rendering: Blender 5.0.1 as a Python module, scans, scene.
# Every step is skipped when its result exists, so it can simply be started again after an interruption.
#   bash mk3/demo/cloud/setup.sh [python]      python: stop after Blender, for a packed scene. MK3_VENV: where the Python goes (default /content/bpyenv)
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../world"
V=${MK3_VENV:-/content/bpyenv}
export MPLBACKEND=Agg                                        # Colab presets one that exists only inside its notebooks
say() { echo "[$(date -u +%T)] $*"; }

if [ "$(id -u)" = 0 ] && command -v apt-get >/dev/null && ! ldconfig -p | grep -q libXi.so.6; then
    say "system libraries"; apt-get -qq update; apt-get -qq install -y libxi6 libxkbcommon0 libsm6 libgl1 libegl1 libxrender1 libxxf86vm1 libxfixes3 >/dev/null
fi
command -v uv >/dev/null || python3 -m pip -q install uv
if [ ! -x "$V/bin/python" ]; then say "Python 3.11"; uv venv -q --python 3.11 "$V"; fi
say "Blender 5.0.1"; uv pip install -q --python "$V/bin/python" bpy==5.0.1 "numpy<3" scipy pillow matplotlib shapely mujoco
P="$V/bin/python"
[ "${1:-}" = python ] && { say "ready (Python only)"; exit 0; }
uv pip install -q --python "$P" opencv-python-headless openexr opencolorio    # for world/tools/grade.py: raw light to a finished picture
say "scans (CC0, about 1.8 GB)"; "$P" assets.py
if [ ! -e assets/derived/.done ]; then say "derived textures"; "$P" prep.py; touch assets/derived/.done; fi
if [ ! -e out/campus.blend ]; then say "scene"; "$P" build_scene.py; fi
ls -la out/campus.blend; say "ready"
