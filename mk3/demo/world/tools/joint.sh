#!/bin/bash
# One joint state: build, export for the checks, all views of tools/views.txt. Run in mk3/demo/world on a machine with a graphics card; python = Blender 5.0.1.
#   bash tools/joint.sh <out dir> [samples] [1920x1080]        about 8 min to build (2 cores) and 22 to 25 s per picture at 64 samples (T4), 3.8 GB of graphics memory
set -e
python assets.py
python prep.py leaves street marks books shop art
rm -f out/campus.blend
python build_scene.py > build.log 2>&1 || { grep -v "Read\|INFO" build.log | tail -12; exit 1; }      # also writes dressing.json, derived/wet.png, fall.npz
python export_visible.py
mkdir -p "$1"
python shots.py "$1" "$(paste -sd'|' tools/views.txt)" "${3:-1920x1080}" "${2:-64}"
# afterwards, with the system python and the dressing.json of the same build:  python3 check_overlap.py; python3 check_loose.py
