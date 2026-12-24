# GYRA Mk3 sound preview

The current edit covers 2,659 frames at 24 fps. Each frame spans 2,000 stereo sample pairs at 48 kHz. The WAV contains 5,318,000 pairs. The measured level is −17.3 LUFS integrated, with 13.0 LU of range and −2.2 dBTP maximum. The listening MP3 peaks at −2.0 dBTP.

Sound supplied the original instrumental score, location ambience and effects. The sounds are an interpretation of the design. Recorded simulation data determine timing. The levels and timbres are artistic decisions, with no acoustic measurements of a built robot.

- The workshop uses selected assembly clicks and short reflected copies of the dry effects. The home and clearance shots follow the archived arm contacts.
- The edit uses wheel and arm speeds relative to the chassis, absolute torque, distance from the camera and horizontal framing. Relative rotation removes chassis pitch. Gains and playback rates vary continuously.
- The stairs start at frame 1651. Ten selected first contacts mark changes of support. A geometry transition on flat paving alone is insufficient evidence of an impact.
- The ball hits at sample 3,824,547 (79.678 s). An incidental resonance in the musical pause is shifted to just after the impact.
- Lane starts at frame 2443. Only music and street ambience are present because the motion take is missing.

## Rebuild the preview

Use a separate directory for the twelve historical simulation files. Keep the six original Sound WAV files local. They are 48 kHz stereo signed 16-bit PCM, named score.wav, mechanism.wav, contact.wav, places.wav, gears.wav and street.wav. In the current cloud workspace they live in /workspace/scratch/sound/src. The mix needs NumPy, SciPy and FFmpeg. Run from the repository root with SOURCES pointing to that directory.

```sh
work=$(mktemp -d)
mkdir "$work/rec"
for archive in mk3/demo/recordings/{shots,unfold}.tar.xz
do
    tar -C "$work/rec" -xJf "$archive"
done
python mk3/demo/film/soundtrack.py "$SOURCES" "$work/rec" "$work/temp.wav"
ffmpeg -n -i "$work/temp.wav" -af 'volume=15.4dB,aresample=192000,alimiter=limit=0.78:attack=4:release=100:level=false:latency=true,aresample=48000,apad=whole_len=5318000,atrim=end_sample=5318000' -ar 48000 -codec:a pcm_s24le "$work/preview.wav"
ffmpeg -nostats -i "$work/preview.wav" -af ebur128=peak=true -f null -
```

The accompanying temp.json records source checksums, shot boundaries and cues. A second build produced identical floating-point audio and cue data. The mixer rejects a changed frame rate, changed shot lengths or order, or a newly available lane take. Revisit the sound edit when replacing recordings. Review the contacts and camera perspective against approved footage, add the lane motion and remeasure levels. This preview stays separate from finish.py and the [picture release checks](pre_render.md).
