# Replacing the outdoor volume pass

The *rolling* acquisition failed its first temporal comparison. Between
indices 0 and 2, the 99th percentile of the change in luma error over the
full picture was **6 levels on an 8-bit scale**. The limit in
[limits.json](limits.json) is 5. The original measurements remain in
the acquisition record. This check compares two independent light
transport calculations using the same beauty frames. It does not measure
the change of picture content as the vehicle moves.

## What changes in the edit

The alternative supplies Cycles volume-direct light and depth from a
separate GPU run of the same scene. There are no changes to the camera,
motion, original 1920 × 1080 beauty renders, sampling clock, frame count
or composition algorithm. A single recipe covers all replacement layers
within a shot. The input and output frame receipts are retained separately.

| Shot | Layers replaced in a new run | Extra rules |
|---|---:|---|
| rolling | 177 | Even indices 0 through 352. Keep the original GPU layer at 354 with 10 samples. |
| zebra | 97 | Even indices 0 through 190 plus 191. Only eligible after a recorded failure. |

The allowed runs use 10 or 64 samples per pixel for the 960 × 540
volume passes. The source program, clock, scene, seed policy, camera
settings and input hashes belong to the recipe. A 64-sample run does
not increase the sample count of the beauty pass. The original
distribution for *desk* and *lane* remains unchanged.

## Measurements

1. Preserve the CPU run, the three independently rendered GPU witnesses
   and the original audit, including every failed measurement. In the
   original and the selected edits, verify the SHA-256 digest of every
   beauty EXR against the acquisition.
2. Compare the three composites on the full frame and the centre. Use
   the same exposure, grade and grain. Measure the first two volume
   anchors at 12 Hz and the displayed frames 0, 1 and 2 at 24 Hz.
   Frame 1 uses the two adjacent volume passes and the compositor's
   original motion field. It has no separate volume EXR. Include the
   fixed late witness at 278 for *rolling* or 130 for *zebra*.
3. Apply the original spatial and temporal limits to the candidate
   against the GPU controls. When reviewing the single *zebra* discrepancy,
   also apply the procedure below. Retain the CPU comparisons. Check the
   camera and optical settings for every replaced layer. For *rolling*,
   repeat the check on frames 353 and 354 with the selected layer at 352.
4. Verify the raw join before editing and verify it again with the
   encoded clip receipt. Record the ordered input and output digests
   and the SHA-256 of the clip receipt. Retain the complete manifest,
   measurement reports and the successful render logs with the cut.

## Additional reference for the pedestrian crossing

The first *zebra* acquisition also failed at the 0→2 interval. Its full
frame temporal P99 was 7.2126 and the RMS was 1.6806. In the 64-sample
pilot, comparing against the original 10-sample GPU control gave P99
values of **5.1444**, 5 and 5 for 0→2, 0→1 and 1→2. The first comparison
still exceeds the limit of 5. This remains a failed measurement.

To adjudicate that discrepancy, render the same volume at 256 samples
on a separate CPU for indices 0, 2 and 130. Use the same camera, timing
and scene, including the original beauty EXRs. Rebuild index 1 using the
regular motion field. Only the exact 0→2 discrepancy from the pilot
can be reviewed this way. All spatial checks, centre checks and both
displayed transitions against the original GPU witness must still pass.
Every check against the 256-sample reference must pass, and the full
frame temporal P99 and RMS must both improve against that reference.
The limits file stays unchanged.

In the pilot, P99 relative to the 256-sample reference was 1.7874, 1
and 1 for the new layers. Over 0→2, the original GPU control scored
5.4974 against the same reference. The 256-sample render is a numerical
reference for the selected poses. Sampling errors can be correlated
across runs. These are comparison scores, not confidence bounds.

The release checker rejects a pilot in place of a finished run. It
requires the three completed reference records, the 97 replacement
layers, the original acquisition report, and both comparison reports.
It recomputes each pass/fail flag and checks every common input against
the original records. The summary retains the failed GPU control
and states which reference was used.

## Offline verification

Run the following from the `layers` directory. The report names below
describe the sealed release inputs. The motion, colour and depth checks
against the original HDR frames occur before the offline step.

```sh
python -B -m unittest -q test_combine test_seal test_native test_retake test_reference
python -B retake.py CUT_DIRECTORY REPORT_DIRECTORY PROOF_DIRECTORY --shot rolling
python -B retake.py CUT_DIRECTORY REPORT_DIRECTORY PROOF_DIRECTORY
```

- `CUT_DIRECTORY` holds each edited `SHOT.json` receipt.
- `REPORT_DIRECTORY` holds `SHOT.render.json`, `SHOT.witnesses.json`,
  `SHOT.audit.json` and the original `rolling.fade.json`.
- `PROOF_DIRECTORY` holds `SHOT.manifest.json`, `SHOT.optical.json`
  and `SHOT.join.json` for every selected replacement, plus
  `rolling.retake-fade.json`. The additional crossing reference uses both
  `zebra.acquisition.json` and `zebra.reference.json`.

A complete inventory must account for **497** layers and **12** control
pairs. The possible CPU/GPU totals are 319/178 with one replacement
and 222/275 with two. The verifier retains the rejected baseline beside
the selected results. The controls measure agreement at specific times.
They cannot guarantee optical equivalence at other times or establish
the real-world behaviour of the physical robot.
