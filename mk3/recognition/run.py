"""Runs the detectors over the test pictures and the photographs and keeps everything they say (confidence from 0.05):
    python3 run.py <dir of pictures> <plan.json> <dir of photographs> <photos.json> <dir of models> <out.json> <net,net> [part i/n]"""
import json
import os
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import camera as C  # noqa: E402
import detect  # noqa: E402


def lights(p):
    return ("sun",) if p["sun"] else ("shade",) if p["mount"] != "built" else ("shade", "dusk", "night")


def picture(d, p, light):
    im = C.unpack(cv2.imread(f"{d}/{p['id']}.jpg")[..., ::-1])
    im = im[:720] if im.shape[0] > im.shape[1] else im              # upright: only the square that goes through the network
    return C.expose(im, light, p["yaw_rate"], p["pitch_rate"], int(p["id"][2:]) + 1000 * (p["split"] == "tune"), C.mount(p["mount"])[4])[0]


def main(d, plan, rd, photos, models, out, nets, part="0/1"):
    i, n = map(int, part.split("/"))
    P = [p for p in json.load(open(plan)) if os.path.exists(f"{d}/{p['id']}.jpg")][i::n]
    F = json.load(open(photos))[i::n]
    D, R, t = {k: detect.Detector(k, f"{models}/{k}/model.onnx") for k in nets.split(",")}, {}, dict.fromkeys(nets.split(","), 0.0)
    J = [(f"{p['id']}|{x}", lambda p=p, x=x: picture(d, p, x)) for p in P for x in lights(p)] + [(f"{r['id']}|photo", lambda r=r: cv2.imread(f"{rd}/{r['id']}.jpg")[..., ::-1]) for r in F]
    for key, f in J:
        im = f()
        for k, q in D.items():
            a = time.time()
            R[f"{key}|{k}"] = q(im)
            t[k] += time.time() - a
    json.dump(R, open(out, "w"))
    print(len(J), "pictures", {k: round(v / max(1, len(J)), 3) for k, v in t.items()}, "s each", flush=True)


if __name__ == "__main__":
    main(*sys.argv[1:])
