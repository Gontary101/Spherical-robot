set -e
# the CAD tools with the versions of the first machine, in an environment of their own (the simulations there keep theirs)
command -v uv >/dev/null || python3 -m pip install -q uv
[ -x /content/venv_cad/bin/python ] || uv venv -q -p 3.13 /content/venv_cad
which ccx >/dev/null && ldconfig -p | grep -q libGLU.so.1 || { apt-get update -qq; apt-get install -y -qq calculix-ccx libglu1-mesa libgl1 libxrender1 libxcursor1 libxft2 libxinerama1 poppler-utils; } > /content/apt_cad.log 2>&1 || { tail -5 /content/apt_cad.log; exit 1; }
uv pip install -p /content/venv_cad/bin/python -q pillow cadquery==2.8.0 cadquery-ocp==7.9.3.1.1 ezdxf==1.4.5 gmsh==5.0.0 matplotlib==3.11.2 networkx==3.7 numpy==2.5.3 python-fcl==0.7.0.11 reportlab==5.0.1 scipy==1.18.1 shapely==2.2.0 trimesh==5.2.5 numba==0.68.1 pypardiso==0.4.7
ccx -v | head -2
/content/venv_cad/bin/python -c "import cadquery, fcl, gmsh, shapely, ezdxf, reportlab, trimesh, numba, matplotlib, pypardiso; print('imports ok')"
