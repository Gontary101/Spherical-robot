# Final Cycles frame transport

These tools verify the edit, pack existing EXRs and encode one silent MP4 in
edit order. They do not start a render, move files between machines or send
messages. Camera, lens, light tree, wind, denoising, the mist pass, subtitles
and motion blur stay in the existing pipeline.

Use a separate verification tree per freeze. Keep the whole project structure,
including recorded takes, controller copies, mk3/out, fonts and actor assets.
Use absolute paths for ROBOT, CAMPUS, WORKSHOP, BPY and FILM_OUT. Never use
preview assets or overrides. Run commands below from mk3/demo/film. Use Python
3.11 or newer. SIM needs the project's simulation and preflight dependencies.
For the encoder add OpenEXR, PyOpenColorIO, Pillow, OpenCV, FFmpeg with libx264,
and ffprobe. BPY points to Blender 5.0.1 as a Python module, including its
color management directory. Use unmodified Blender AgX settings.

## Seal only after approval

The editing machine needs the final verified.json and joints.json together in
FILM_OUT, plus the same checked leaves and frozen robot as the workers. The
seal reruns preflight and refuses stale receipts. This check is necessary for
the workflow and does not replace project release approval.

```bash
"$SIM" tools/final_stream.py seal /tmp/edit.json --block 24
"$SIM" tools/frame_batches.py /tmp/edit.json list
```

Record the printed SHA-256 identity. Distribute that exact edit file to each
machine. Check the identity against the original before accepting transfers.
The format detects stale or damaged files within a trusted team. It does not
authenticate the sender.

## Check each worker and package finished frames

Set FILM_OUT to a fresh worker-specific folder. Keep the same environment
throughout the job. Assign a whole shot to one GPU kind, one Blender per
device. Do not mix takes or resume in a folder from a different edit.
The worker inventory runs before the existing production worker and reports
its entry point, device, memory and disk space. Use the existing final quality
profile only, with no draft switches or input overrides. Expose one GPU to
nvidia-smi. The worker records its full model and memory use in MiB once after
each frame, including any mist pass. This sample is distinct from peak usage.
Transfers require that sample and a consistent GPU model and backend throughout
a shot. Receipts bind the shot, actual frame, seed, Blender version, GPU mode,
full textures, resolution, sampling, light selection and denoising settings.
The worker checks those settings before the main pass and after any mist pass.
A CPU run with a visible graphics card cannot supply a production receipt.

```bash
export FILM_DEVICE=GPU
"$BPY" tools/worker_inventory.py /tmp/edit.json wide
python3 tools/frame_batches.py /tmp/edit.json pack --shot wide --first 0 \
    --raw "$FILM_OUT/raw/final" --folder /tmp/outgoing
```

The list gives the exact required frames. A block owns [first, end) in one
shot. Neighbours included for the mist pass are context only. Each tar is
published beside its SHA-256 file. Copy the tar to a temporary path on the
editing machine, rename it to its original name in the spool, then do the
same with the checksum. Never publish an incomplete delivery. The optional
read-back command works with standard Python.

```bash
python3 tools/frame_batches.py /tmp/edit.json check --shot wide --first 0 \
    --folder /tmp/incoming
```

## Encode in order

```bash
"$SIM" tools/final_stream.py encode /tmp/edit.json /tmp/incoming /tmp/film.mp4 \
    --timeout 3600 --consume
```

The timeout is per missing block, with zero meaning fail immediately. Without
--consume, all incoming transfers stay on disk. With it, accepted copies in
the spool are removed as encoding progresses. Keep the original frames on
the workers until the movie and its audit are verified. A failed encode has
no seek point. Correct the problem and resend consumed copies from the first
block. For a small editing volume transfer at most one block ahead of the
encoder, after its previous "Accepted" line. Use a smaller block when sealing
if the spool, one extracted block and final MP4 together would exceed space.
Changing block size requires resealing and repacking.

The encoder checks archive members, exact input hashes, neighbouring files,
camera-dependent mist requirements, real EXR dimensions and finite pixels.
It uses finish.compose and the original x264 profile, decodes the final stream
for frame count and color tags, then saves film.audit.json and film.mp4.
The audit binds the video to the sealed edit, sources, transfer checksums and
GPU data. Add audio separately only after checking the silent master.
