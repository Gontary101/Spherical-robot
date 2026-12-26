# Crest30 development runs

The subsequent [sensitivity tests](SENSITIVITY.md) found three
stalled retreats and a separate compression failure on nearby inputs.
The results below describe only the original draws. See also the
[unverified hardware assumptions](HARDWARE.md).

Two runs used the same set of 1,861 development draws and exactly the
same 17 extracted files. Each draw is identified by its panel and seed.
The order prioritised difficult cases from earlier revisions. The
dispatched worker's process cap was four instead of three. Comparison
uses identifiers, independently recomputed judge flags and the original
cohort digest. All rows, including grip refusals and retries, are retained.

The B host was an AMD EPYC 7B12 using the OpenBLAS Haswell kernel. C was
an Intel Xeon using SkylakeX. The judgement on every draw agreed across
the two runs. Both produced this breakdown for seven 128.6 × 320 mm
risers with 5 mm geometric jitter.

| Panel | Draws | Grip refusals | Started | Arrived within limits | Retried in B | Retried in C |
|---|---:|---:|---:|---:|---:|---:|
| history | 628 | 128 | 500 | 500 | 113 | 113 |
| guided | 633 | 70 | 563 | 563 | 45 | 43 |
| pair | 400 | 32 | 368 | 368 | 20 | 17 |
| fresh | 200 | 18 | 182 | 182 | 12 | 10 |
| Total on each host | 1,861 | 248 | 1,613 | 1,613 | 190 | 183 |

A retry count here means the number of departures with at least one
further attempt. The largest number of retries in a flight was five.
An arrival within limits requires a normal stop after seven steps and
all thirteen checks of the pinned judge. No fall or joint excursion was
observed. Refusals are separate outcomes following a measured grip below
0.66. Historical and guided jobs can share seeds. Only the history panel
uses the legacy mass and mast treatment. The other three use the guided
mass file. Its SHA-256 is
`5698285755351ff12f6341d153fcc7dc0b3fc13c95bb164dd946ca8bc5b3953b`.

These are development data, including the inspected panel called fresh.
Do not pool the two machines or infer a population success probability.
No hardware, alternative flight dimensions or newer mass table are
qualified. The older C6 blind campaign retains its original result.

## Margins and controller behaviour

| Quantity on departures | B | C |
|---|---:|---:|
| Smallest front upper-stop margin, mrad | 2.245 | 2.184 |
| Smallest rear upper-stop margin, mrad | 14.334 | 14.413 |
| Maximum edge load, N | 524.41 | 534.98 |
| Maximum tread load, N | 759.94 | 771.52 |
| Maximum front arm root load, N | 565.73 | 565.73 |
| Maximum rear arm root load, N | 541.04 | 541.04 |
| Maximum excess compression, mm | 0.1342 | 0.1342 |
| Maximum simultaneous source power estimate, W | 1,271.32 | 1,230.63 |
| Maximum source energy estimate, J | 2,701.29 | 2,674.07 |
| Median arrival time, s | 33.390 | 33.380 |
| Maximum arrival time, s | 46.696 | 46.754 |

Load filters and thresholds remain those in `cl.py`. The peak repeated
impact count reaches its allowed maximum of one on each host. The power
estimate sums positive shaft power and copper losses with fixed phase
resistance and no credit for energy recovery.

In the last ascending crossing, excluding retreat, there was no tick
with all three vertical reaction groups nonpositive. Both logs show two
rear withdrawal commands issued while the wheels carried no vertical
load. They occurred on history/33484 and guided/33484. The wheel reaction
returned 6 ms later. Across the 1,613 transfers the median start of
sustained wheel support was 64 ms before the command.

Every departure had a short interruption of front reaction while both
arms were commanded down on the last riser. The longest such interval
per departure ranged from 2 to 32 ms, with a median of 4 and nearest
95th percentile of 8 ms. The latter was 6 ms in crest26B. The largest
estimated peak roller clearance dropped from 1.373 to 0.910 mm. The
seventh-riser result says nothing about uninterrupted support on earlier
risers. See the [support replay](SUPPORT.md) for phase definitions,
short interruptions and the force history of the 32 ms event.

## Sensitivity to numerical environment

The two runs differ in duration on 815 draws, by up to 7.250 s. These
are all in the 816 guided-mass departures with 2 or 4 kg of cargo.
The unloaded and legacy durations agree. A separate local comparison
of the reconstructed base inertia tensors under the two OpenBLAS kernels
showed a largest component difference of 2.78 × 10⁻¹⁶ kg m² at 4 kg and
zero at 0 kg. This identifies a possible source of small perturbations.
It does not attribute the timing differences to a single cause.

## Earlier observations

The coverage of interrupted runs differs. Counts below describe only
the rows obtained. The last two columns count departures with a
nonpositive joint margin anywhere and departures with all three
vertical reaction groups absent on the last ascending crossing.

| Run | Draws | Started | Arrived within limits | Joint | Support |
|---|---:|---:|---:|---:|---:|
| 26B | 1,861 | 1,613 | 1,613 | 19 | 24 |
| 27B partial | 969 | 890 | 890 | 0 | 9 |
| 27C partial | 1,016 | 933 | 932 | 0 | 9 |
| 28C partial | 913 | 841 | 841 | 0 | 14 |
| 29B partial | 1,637 | 1,430 | 1,427 | 1 | 0 |
| 29C partial | 898 | 835 | 833 | 1 | 0 |
| 30B | 1,861 | 1,613 | 1,613 | 0 | 0 |
| 30C | 1,861 | 1,613 | 1,613 | 0 | 0 |

`guided/33601` stopped after six steps in 27C. `pair/37307` fell and
`pair/37395` exceeded a compression limit in both 29 runs.
`history/33607` exceeded the tread load limit in 29B. All four cases completed
within the limits on both 30 runs.

## Evidence identifiers

The [builder and scoring instructions](README.md) reproduce the pilot
and score the logs. The zip file contains the exact launch packets,
the original rows, per-panel summaries, a paired analysis and the
separate 37-draw local instrumentation check. SHA-256 values for the
received byte order are provided below. A new run can have another row
order due to process scheduling.

| File | SHA-256 |
|---|---|
| GYRA-crest30-campagnes.zip | `39d2ef3c18f027d7c508eafb5b135717d8c0962288ad505c7df3a17f6e3192dd` |
| results/crest30B.jsonl | `d4fbcc28d05b82b205e5b486e3a26ba1a5ef446290910dc5babaff9ee2ad2c83` |
| results/crest30C.jsonl | `0422de32fd4ca66a9c7d2fce3c97dab7613ebcf6594c9955a3b5bb4c2470d323` |
