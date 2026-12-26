# Gravité, sound workprint

The current film has 3,043 pictures at 24 fps. Each picture spans exactly
2,000 stereo samples at 48 kHz. The current master contains 6,086,000
sample pairs. Decoding the 24-bit WAV and listening MP3 gave −16.0 LUFS
integrated, 18.7 and 18.6 LU of range respectively and −2.9 dBTP maximum, measured with FFmpeg's
EBU R128 filter. Repeat those measurements after the cut and on the
decoded distribution file.

Sound generated three complete original instrumental scores to the cut.
Gravity was chosen for the exposed cello, the build into the climb and the
return of the solo instrument. Orbit and Inertia are separate alternatives.
All ambience and dry effects are also Sound recordings. No robot has been
measured acoustically. Loudness, resonances and surface texture are artistic
interpretations. Mechanical activity comes from the simulation.

- Chassis-relative rotation, arm torque, range and camera bearing control
  the moving sources. The inverse arrival-time map includes propagation
  delay and radial Doppler at 343.2 m/s, to first order in camera speed.
- The workshop adds twelve early reflections to mechanical sounds only.
  Assembly uses the inverse of the camera's build clock. Of 1,086
  positions, a small selection of seats, screws and latches is audible.
  These are picture cues. In the unfold simulation both wheels first
  touch the floor at 22 ms. The two events share a single transient at
  sample 553,038. The pack travel reaches zero at sample 899,480, as
  the time coordinate of the last frame is n−1. The build, scene, assets
  and proof are recorded in the edit list. The mix refuses an unmatched
  clock, an unproved assembly or a split landing until it is re-edited.
- Wheel contacts are pooled by axle before thresholding. Detect a landing
  after 100 ms of separation and a first compression on each stair tread.
  Reject impulses below 0.22 N s in the first 40 ms. These are sound editing
  choices. The safety checks use the complete solver log.
- The stair solver file must match the digest in the take. The ball cue
  on the current edit is at sample 4,592,894. Logged effects leave short
  windows in the score using gain automation.
- The working edit uses a new stair camera and source interval from 19 s,
  archived patrol scenes and no motion effects in the unrecorded lane.
  Replace the provisional takes, check the text and recompute the mix once
  the complete physics and picture audits have passed.

## Rebuilding

Keep the original WAVs outside Git in a single directory. The working
directory on Cloud is /workspace/scratch/sound/cut8. Input is stereo signed
16-bit PCM, 48 kHz. Use gravity.wav with mechanism.wav, contact.wav,
places.wav, gears.wav, street.wav, rolling.wav, contactskin.wav, workbench.wav
and contactpatch.wav. FILM selects the shot list. TAKES is a directory of
recorded shots. RAW is the corresponding stair solver NPZ. ROBOT must
contain the matching mesh, layout, animation and proof files.
The assembly used here is the mono12 study. Repeat the cue export and
listen again after every change of CAD model. From the root
run with NumPy and SciPy installed.

```sh
export ROBOT FILM
python mk3/demo/film/soundtrack.py "$SOURCES" "$TAKES" mix.wav --score gravity --stair-raw "$RAW"
ffmpeg -n -i mix.wav -af volume=0.7dB -ar 48000 -codec:a pcm_s24le master.wav
ffmpeg -n -i master.wav -codec:a libmp3lame -q:a 2 listening.mp3
ffmpeg -i master.wav -af ebur128=peak=true -f null -
```

The gain above applies to this cut only. The floating-point mix is accompanied
by mix.json with the source digests, shot lengths, contact cues, early
reflections and take hashes. Retain both files alongside the approved edit.

## Listening page

The offline player for Gravité uses the 24-bit master, its matching mix
journal and FFmpeg with libmp3lame. To build it alongside the audio files,
run the following commands at the repository root.

```sh
python mk3/demo/film/tools/test_sound_edition.py
python mk3/demo/film/tools/sound_edition.py master.wav mix.json Gravite.html
```

The embedded 320 kb/s MP3 is encoded directly from the WAV and decoded
again to check sample count and peak. The eight chapter starts come from
the shot list. The ten cue buttons seek 0.8 s before the events in the
journal. For the circular spectrum the player builder averages channel
power on a 4,096-sample Hann window centred at each frame. The waveform
uses peaks in half-frame windows. These display scales do not process the
sound. Browser seek times are approximate. Use the PCM file and the sample
indices in the journal to conform the edit.
