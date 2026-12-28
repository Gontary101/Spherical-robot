# BT.709 signalling on the FFmpeg 7 host

The production pipeline emits 1920 × 1080 RGB24 at 24 Hz, explicitly converts
the samples to limited-range BT.709 YUV420 and asks libx264 for the same
primaries, transfer and matrix in the bitstream. On the local build of FFmpeg
7.1.5 the wrapper flags alone left the primaries and transfer unspecified.
The launcher forwards them to libx264 as well. It refuses incompatible
production encoder settings and does not change the colour conversion.
Prepend this directory to PATH only for the local `produce.py edit` process.
The system binary must be `/usr/bin/ffmpeg`.

The control was the 96-frame shot `kerb_low`. All 96 decoded YUV frames, the
image receipts and the contact sheet matched the original grade. The same
pixel sequence was decoded from the clip before the signalling change. The
SHA-256 of the concatenated, ordered, lowercase hexadecimal FFmpeg frame
hashes was `be608328013f0f3f8ef97116f208a839a31bb5d2933e17f86bb9f072324124df`.
MP4 bytes differ between encoder builds. The master uses the original
already-tagged control clip. Every subsequent shot must pass the ordinary
BT.709 and pixel-format checks before assembly.
