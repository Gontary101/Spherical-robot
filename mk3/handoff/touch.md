# Measuring surface contact on the evaluated meshes

The collision test still asks about every candidate pair on every checked frame. The only geometry stored across frames by this change is a list of axis-aligned boxes for the triangles of an immutable world mesh. No assumption of equal pose is made for the robot, its deformed tread, moving scenery or a person.

## Why this test is conservative

A mesh can span a whole staircase. Its overall box can contain a part even when the tread of the nearest step is far below the part. For each triangle of the fixed mesh, `touch.separate` looks for at least one axis on which its interval is strictly outside the other part's interval. If *every* triangle has such an axis, no triangle can cross the surface of that part. Only the list of surface intersections can then be set to empty. A part entirely inside another can still represent a collision. Both directions of the original containment, ray parity and nearest-point tests remain active.

Both the original coordinates and their Blender single-precision conversions are enclosed. Rounding to binary32 is monotone, so conversion of the coordinate minima and maxima suffices. The moving part's box gets an additional 0.1 mm **outward** guard, which can only send more pairs to the original test. Touching boxes, close cases and meshes larger than 150,000 triangles retain the full BVH overlap query in the original order. At 48 bytes per triangle in the cache, this caps each retained table at 7.2 MB. Unused tables expire with the same 12-frame horizon as unused trees.

The triangle rings use a boolean table indexed by vertex number. On valid Blender indices this is the same predicate as membership in the frontier. The sorted vertex order, search limits, normals and thresholds are unchanged. During tree construction the temporary Python lists contain lists and numbers and cannot create cycles. Cyclic collection is suspended for this call and restored in a `finally` block. Per-frame cleanup remains in the verifier.

## Comparison

Samples from the original early stair frames put 55.8% of the time in tree construction (2,249 samples at 25 Hz). This suggested testing the exact rejection before the first tree is built. The experiment below uses Blender Python 5.0.1, NumPy 1.26.4 and a single CPU. Each variant receives cold copies of identical evaluated meshes. The comparison requires exact tuple equality and identical SHA-256 digests of the ordered answers, including the location returned by `depth`. These answers are compared before any allowance for parts that meet in CAD.

| Pose | Source time, s | Terrain pairs | Strictly disjoint | Robot pairs | Original CPU, s | New CPU, s | Result SHA-256 prefix |
|---|---:|---:|---:|---:|---:|---:|---|
| Stair transfer | 20.5417 | 434 | 413 | 1,635 | 20.485 | 9.817 | `cb248750ea6a3512` |
| Mission | 5.1250 | 61 | 38 | 1,580 | 17.485 | 7.073 | `9cdd358cba8db40e` |
| Workshop | 2.8500 | 0 | 0 | 1,630 | 13.493 | 6.946 | `2ae718a0209fff9b` |

* The stair sample is from the guided ascent at seed 33001. Both main wheels have zero normal load from 20.402 to 20.670 s. Both arms still support the robot.
* The mission sample comes from the earlier diagnostic `daily_round` recording at mission time 227.0083 s, over the lowered kerb. It is a geometry fixture only.
* The workshop sample uses the recorded unfolding motion, with the studio placement applied by `filmspec.shot_rec`. Both ends of the arms are above the axle. The pressed tread clears the floor, leaving only self-pairs at this instant.

Across these three poses the queries cover 5,340 pairs. Depths above zero occur in 26, 26 and 27 raw CAD pairs, respectively. All terrain depths are zero. The separate positive control drives a cube 3 mm into a fixed floor and compares the answer to the same floor queried without the broad phase. Other controls cover containment, near-tangent geometry, 160 randomized meshes, cache expiry and restoration of the cyclic collector.

These are CPU times for the depth queries only. They exclude loading, posing, tread deformation and all other tests. The figures come from one run per pose. The fixture loads only the named floor objects from the actual scenes. No crowd or loose objects enter these comparisons. Messages about missing distant objects in the fixture are expected. Contact answers in these samples cannot qualify a film shot. Changing `touch.py` changes the film fingerprints. Rerun the full verifier on the final storyboard with `--every 1`.

## Repeat

Run from the root of the guided checkout with `BPY` pointing to Blender Python. The pad table must be at `mk3/out/pad_on_edge.json` for the tyre and recorded tests. Set `ROBOT` to the directory containing the corresponding robot GLB and metadata. Set `CAMPUS` and `WORKSHOP` to the packed scenes. Supply the three JSON recording paths in `STAIRS`, `KERB` and `HOME_TAKE`. The commands create a fresh output directory.

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
out=$(mktemp -d)
git show 6ba72d2:mk3/demo/film/touch.py > "$out/baseline.py"
export TOUCH_BASELINE="$out/baseline.py"
test_file=mk3/demo/film/test_touch.py
"$BPY" "$test_file" -v
for sample in stairs kerb home
do
    case "$sample" in
        stairs) take="$STAIRS" ;;
        kerb)   take="$KERB" ;;
        home)   take="$HOME_TAKE" ;;
    esac
    TOUCH_CASE="$sample" TOUCH_TAKE="$take" TOUCH_REPORT="$out/$sample.json" \
        "$BPY" "$test_file" -v || exit 1
done
```

The test validates the baseline digest before importing it. These are the SHA-256 prefixes of the measured inputs.

| Input | SHA-256 prefix |
|---|---|
| Baseline `touch.py` | `84c43548aa8ab53b` |
| Optimized `touch.py` | `428f06ea033b056f` |
| `robot.glb` | `151aaae7b575d45f` |
| `pad_on_edge.json` | `17a2d65429fd682f` |
| `stairs.json` | `3c9c834e670c45da` |
| `round_kerb_low.json` | `2be401efb52b28b4` |
| `unfold.json` | `c65a444202201001` |
