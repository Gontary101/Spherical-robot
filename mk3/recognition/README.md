# Object recognition

What stands in front of the robot, from the colour picture of the front camera: person, bicycle, car, dog, suitcase, ball, chair (also bench, umbrella, plant).
Ready-made network, nothing trained. Every number here is measured unless it says "published", "estimate" or "assumed". Raw counts: `results.json`.

@@RESULT@@

## The network

| candidate | licence of code and weights | trained on | published accuracy (COCO AP) and speed | verdict |
|---|---|---|---|---|
| **D-FINE-S** | Apache-2.0 [1] | COCO only; its backbone started from ImageNet [2] | 48.5; 3.49 ms, "Latency is evaluated on a single T4 GPU with batch size 1, fp16, TensorRT==10.4.0" [1] | **used** |
| RT-DETRv2-S (R18) | Apache-2.0 [3] | COCO; backbone ImageNet | 48.1; 217 pictures/s, "on a single T4 GPU with batch 1, fp16, TensorRT>=8.5.1" [3] | measured beside it |
| YOLOX-s | Apache-2.0 [4] | COCO only, "we thus train all the following models from scratch" [5] | 40.5; 9.8 ms on a V100 [4] | measured beside it; the cleanest origin |
| RF-DETR (N to L) | "Apache 2.0", but "All models are pretrained with 60 epochs of Objects-365" [6] | Objects365, COCO | S 3.5 ms on a T4 [7] | **out**: "The Objects365 dataset is available for the academic purpose only." [8] |

- D-FINE itself warns: "Checkpoints trained or pretrained on Objects365 (*_obj365, *_obj2coco) may be subject to the Objects365 dataset terms and should not be assumed to be commercially cleared under the D-FINE license." [1] So only the file trained on COCO alone is used.
- **What no COCO network can promise:** the weights are free (Apache-2.0), but the photographs of COCO come from Flickr under mixed licences, some of them non-commercial, and ImageNet is given out for research. I could not open the exact terms at the source. Whoever wants "no non-commercial picture anywhere in the training" can use none of these; that would need an own training on free pictures.
- **"door" is not known to any of them** (COCO has no such class). Doors come from the map.
- Run time on the Orin NX: NOT measured, no such machine here. Estimate 11 to 19 ms per picture: RF-DETR-S, as fast as D-FINE-S on the T4 (3.5 and 3.49 ms), is published with 52.5 pictures/s = 19 ms on the Orin NX with TensorRT including Python, the smaller Nano with 78.5 = 12.7 ms, and 6 ms for the engine alone [7]. At 10 pictures per second that is 11 to 19 % of the graphics unit.

[1] github.com/Peterande/D-FINE, LICENSE and README · [2] arxiv.org/abs/2410.13842 · [3] github.com/lyuwenyu/RT-DETR, LICENSE and README · [4] github.com/Megvii-BaseDetection/YOLOX, LICENSE and README ·
[5] arxiv.org/abs/2107.08430 · [6] arxiv.org/abs/2511.09554 · [7] roboflow.com/blog/best-real-time-object-detection-models and github.com/roboflow/rf-detr · [8] objects365.org/download.html

## Files

`camera.py` place, lens and sensor of the colour camera · `detect.py` network -> boxes · `fuse.py` box + depth + LiDAR -> place on the ground · `test_recognition.py` tests (2 s) ·
`plan.py`, `poses.py`, `scenes.py`, `convert.py` the test pictures · `truth.py` what is really in them · `run.py`, `measure.py` the numbers · `photos.json` the photographs with address, licence and labels

    python3 plan.py poses.npz plan.json 48 156                                      # places, things, light
    <bpy python> scenes.py ../demo/world/out/j3.blend plan.json poses.npz things out 16 1100; python3 convert.py out
    python3 truth.py plan.json poses.npz out truth.json
    python3 run.py out plan.json real photos.json models dets.json dfine_s,rtdetr2_r18,yolox_s
    python3 measure.py plan.json truth.json out photos.json results.json dets.json

@@METHOD@@

## Sources

| what | from | licence |
|---|---|---|
| D-FINE-S weights (ONNX) | huggingface.co/onnx-community/dfine_s_coco-ONNX, sha256 cd8a49a9…; the page has no licence line, its base model ustc-community/dfine-small-coco says apache-2.0 | Apache-2.0 |
| RT-DETRv2-S weights (ONNX) | huggingface.co/onnx-community/rtdetr_v2_r18vd-ONNX, sha256 583a236a… | Apache-2.0 |
| YOLOX-s weights (ONNX) | github.com/Megvii-BaseDetection/YOLOX, release 0.1.1rc0, sha256 c5c2d13e… | Apache-2.0 |
| suitcase "vintage_suitcase" (Maximilian Schuster), balls "football" (Amal Kumar), "dirty_football" (Rohit Seervi) | polyhaven.com, "Our assets are all licensed as CC0" | CC0 |
| 101 photographs | each address in `photos.json`; found through the data set PD12M (huggingface.co/datasets/Spawning/PD12M), originals on Wikimedia Commons (100) and iNaturalist (1) | CC0 |
| people, bicycles, cars, chairs, first ball | the scene, see ../demo/world and ../demo/film | see there |

Weights, pictures and downloads are not in git.
