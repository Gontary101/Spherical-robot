You are working on my computer. Run a render speed test on Google Colab for my robot film and send the result back through GitHub.

REPOSITORY: https://github.com/Gontary101/Spherical-robot (public), branch `claude/pensive-bohr-u0sl8n`.
Get it with: `git clone --depth 1 -b claude/pensive-bohr-u0sl8n https://github.com/Gontary101/Spherical-robot`
Everything for this job is in `mk3/demo/cloud/`: `setup.sh` (installs Blender 5.0.1 as a Python module, downloads the free textures, builds the scene), `bench.py` (measures), `speedtest.ipynb` (the same as notebook cells). Read these three files before you start.

WHAT THIS IS FOR: the film is rendered in Blender Cycles. We need to know how many seconds one frame takes on a Colab GPU, and how much GPU memory the scene needs. The film itself is NOT rendered now; the scene is still changing.

RULES
- I have 200 Colab compute units this month. This job may use at most 5. Stop and tell me if it would take more.
- GPU: L4. If Colab has no L4 free (error 503), T4: it costs less per hour and is slower. Not an A100: it costs more and has no ray tracing hardware.
- Give the runtime back when you are done (`runtime.unassign()`), otherwise it keeps using units. Check that it is really gone.
- No passwords, tokens or keys in Colab or in any file. The repository is public, so Colab needs none. If a Google login is needed, ask me to do it in the browser.
- Do not commit to `claude/pensive-bohr-u0sl8n`: another agent works there. Results go to a branch of their own, see step 5.
- If something fails, find the cause, and tell me what you changed. Never let it fall back to the processor: `bench.py` stops with "NO GPU" on purpose.

STEPS
1. Connect to Colab, whichever works first:
   a) Google's Colab MCP server: needs `git`, Python and `uv`; MCP entry `"colab-proxy-mcp": {"command": "uvx", "args": ["git+https://github.com/googlecolab/colab-mcp"], "timeout": 30000}`. Ask me before you add it to your configuration. I then open a Colab notebook in my browser and you control it.
   b) Without it: ask me to open https://colab.research.google.com/github/Gontary101/Spherical-robot/blob/claude/pensive-bohr-u0sl8n/mk3/demo/cloud/speedtest.ipynb , choose Runtime > Change runtime type > L4 GPU, and run the cells in order. Tell me what to click, and read what I paste back.
2. Run the cells of `speedtest.ipynb` one after the other: GPU check, clone, setup, speed test. Before the setup, note the units per hour that Colab shows under Runtime > View resources.
3. The speed test is right when it ends with a line `RESULT {...}`, the backend is OPTIX (CUDA is acceptable, write it down) and the pictures show a town square, not black or pink areas. Look at every picture.
4. Bring `colab_result.zip` to my computer, make sure that it opens, then give the runtime back.
5. Put `result.json` and the pictures into a new branch `colab-results`, folder `colab/speedtest/`, together with a `notes.md`: GPU, units per hour, units used in total, minutes for the setup, everything that failed or that you changed (as a diff). Before you push, show me the list of files and ask me. Then push only that branch.
6. Tell me in three sentences: seconds per frame at 1920x1080, GPU memory, units used.

LATER: when the scene is final, the film render follows in the same way. I will send you a new prompt; do not start it on your own.
