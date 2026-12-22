"""
How fast does this machine render the film's scene? Runs with the Python of setup.sh.

    /content/bpyenv/bin/python mk3/demo/cloud/bench.py [--views street,kerb,...] [--sizes 1280x720,1920x1080] [--samples 64,192] [--out DIR] [--cpu]

Per view, size and sample count two frames: the first also loads the scene onto the GPU; the second, with the camera moved by 1 cm, is what a
frame of the film costs. Writes <out>/result.json and one JPEG per view. Without a usable GPU it stops with an error instead of falling back
to the processor (--cpu is for testing this script).
"""
import argparse
import json
import os
import subprocess
import sys
import threading
import time

import bpy

HERE = os.path.dirname(os.path.abspath(__file__))


def smi(q):
    try:
        return subprocess.run(["nvidia-smi", "--query-gpu=" + q, "--format=csv,noheader,nounits"], capture_output=True, text=True, timeout=10).stdout.strip().splitlines()[0]
    except (OSError, IndexError, subprocess.TimeoutExpired):
        return ""


class Memory(threading.Thread):
    """Largest GPU memory in use, MB."""

    def __init__(self):
        super().__init__(daemon=True)
        self.peak, self.on = 0, True

    def run(self):
        while self.on:
            v = smi("memory.used")
            self.peak = max(self.peak, int(v) if v.isdigit() else 0)
            time.sleep(0.5)


def device():
    p = bpy.context.preferences.addons["cycles"].preferences
    for t in ("OPTIX", "CUDA"):
        try:
            p.compute_device_type = t
            p.refresh_devices()
        except TypeError:
            continue
        on = [d for d in p.devices if d.type == t]
        if on:
            for d in p.devices:
                d.use = d.type == t                          # GPU alone; the two processor cores would only slow it down
            return t, on[0].name
    return None, None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", default=os.path.join(HERE, "..", "world", "out", "campus.blend"))
    ap.add_argument("--views", default="")
    ap.add_argument("--sizes", default="1280x720,1920x1080")
    ap.add_argument("--samples", default="64,192")
    ap.add_argument("--out", default=os.path.join(HERE, "out"))
    ap.add_argument("--cpu", action="store_true")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    bpy.ops.wm.open_mainfile(filepath=os.path.abspath(a.scene))
    kind, name = ("CPU", "processor") if a.cpu else device()
    if kind is None:
        sys.exit("NO GPU: Blender finds neither OptiX nor CUDA. Choose a GPU runtime (L4). nvidia-smi says: " + (smi("name") or "nothing"))
    S = bpy.context.scene
    S.render.engine = "CYCLES"
    S.cycles.device = "CPU" if a.cpu else "GPU"
    S.cycles.use_denoising, S.cycles.denoiser = True, "OPENIMAGEDENOISE"
    S.cycles.denoising_use_gpu = not a.cpu
    S.cycles.use_adaptive_sampling, S.cycles.adaptive_threshold = True, 0.02
    S.render.use_persistent_data = True
    S.render.resolution_percentage = 100
    S.render.image_settings.media_type = "IMAGE"
    S.render.image_settings.file_format, S.render.image_settings.quality = "JPEG", 93
    views = [v for v in a.views.split(",") if v] or sorted(o.name[4:] for o in bpy.data.objects if o.type == "CAMERA" and o.name.startswith("cam_") and o.name != "cam_studio")
    m = Memory()
    m.start()
    rows, res = [], dict(gpu=smi("name") or name, driver=smi("driver_version"), backend=kind, memory_total=smi("memory.total"), blender=bpy.app.version_string, rows=[])
    for v in views:
        S.camera = bpy.data.objects["cam_" + v]
        for size in a.sizes.split(","):
            S.render.resolution_x, S.render.resolution_y = map(int, size.split("x"))
            for n in map(int, a.samples.split(",")):
                S.cycles.samples = n
                t = []
                for i in range(2):
                    S.camera.location.x += 0.01 * i
                    S.render.filepath = os.path.join(os.path.abspath(a.out), f"{v}_{size}_{n}.jpg")
                    t0 = time.time()
                    bpy.ops.render.render(write_still=True)
                    t.append(round(time.time() - t0, 2))
                rows.append(dict(view=v, size=size, samples=n, first_s=t[0], frame_s=t[1]))
                print(rows[-1], flush=True)
                res.update(rows=rows, memory_peak=m.peak)
                json.dump(res, open(os.path.join(a.out, "result.json"), "w"), indent=1)
    m.on = False
    print("RESULT", json.dumps(dict(res, rows=len(rows))))


if __name__ == "__main__":
    main()
