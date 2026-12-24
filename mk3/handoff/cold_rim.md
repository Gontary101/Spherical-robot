# Cold rim and frame transfer

The 170 N input in the former frame calculation underestimated the cold rim reaction. An imposed frame load of 240 N now covers the largest computed reaction rounded up to 10 N. It is a demand for a structural check. PA12, metal, bearing and bolt allowables stay unchanged. No strain concession is used in this check.

## Geometry and load

The cold model uses E = 2400 MPa, a clamped root and a 0.5 mm outward build offset. Resolve the wheel contacts for each of two shell models, two combinations of mass and drop height, five offsets and 24 increments of pitch. At each sample store the 87 forces actually populated on the rim mesh and the five components of the hub reaction at that same instant. This produces 480 fields. The warm assembly with moving fasteners requires its own calculation.

The small-strain screen considers every field. For a finite displacement replay let f be the assembled reference nodal force and uₗ the clamped small-displacement solution. Solve the coupled equations

    g(u) = k f
    fᵀ u = fᵀ uₗ

using the symmetric tangent K. If a and b solve K a = k f − g(u) and K b = f, then Δk = (fᵀ uₗ − fᵀ u − fᵀ a)/(fᵀ b) and Δu = a + b Δk. A nonpositive tangent compliance, element inversion or failure to converge invalidates the solve. The second equation holds the work-conjugate displacement fixed. The external work along a nonlinear loading path need not equal fᵀ u. The pattern is fixed during this replay. A new fully coupled impact solution could redistribute the contacts.

Principal engineering extensions are σᵢ(F) − 1, using singular values of the deformation gradient. A rotation changes neither their values nor the result of the strain test. The symmetric part of the displacement gradient, evaluated on top of a large rigid rotation, had counted some rotation as compression. Only the linear model uses that approximation now.

| Criterion selecting the field | Pitch | Linear force | Replayed force | Largest absolute extension |
|---|---:|---:|---:|---:|
| Maximum force | 300° | 234.8968 N | 235.3136 N | 1.6381% |
| Maximum linear strain | 315° | 161.4769 N | 159.1885 N | 2.0435% |

Both extrema use the nominal shell at 155 mm, 35.7 kg and 0.22 m. Peak linear strain was 2.0344%. Both replayed values lie below 2.50%. These two nonlinear calculations do not bound the 478 remaining nonlinear responses or manufacturing variation.

## Reproduction

From the repository root with the CAD environment and sparse solver, run the following separately.

```sh
python -m pytest -q mk3/cad/test_finite_rim.py mk3/cad/test_cold_transfer.py mk3/cad/test_room.py
python mk3/cad/calc_room.py
python mk3/cad/calc_drop.py
python mk3/cad/paired_frame.py --export cold.json
python mk3/cad/paired_frame.py cold.json
```

The independent frame replay preserves each simultaneous load vector. It compares the historical radius used for the rim moment to the actual radial strip centres, applying the corresponding moment correction at the hub. This is a sensitivity test on load transfer. It does not certify the contact distribution or durability of the physical print. Individual component passes alone cannot approve the assembly.


## Simultaneous frame replay

On the guided 664,107-node frame the 173 basis solutions give a comparison for 480 distinct load fields. Each field includes the matching hub wrench and all 87 unilateral station forces. The largest moment correction from relocating the roller forces to their actual strip centres was 4.830 N m. No limit in this replay failed in either model.

| Part | Historical arm | Station centres | Minimum |
| --- | ---: | ---: | ---: |
| Left plate | 3.229 | 3.229 | 1.15 |
| Right plate | 2.373 | 2.374 | 1.15 |
| Belly pan | 1.72261 | 1.72214 | 1.15 |
| Deck | 4.667 | 4.666 | 1.15 |
| Mast box | 2.828 | 2.834 | 1.15 |
| Drive ring | 1.828 | 1.828 | 1.15 |
| Drive housing | 1.836 | 1.836 | 1.15 |

The minimum belongs to the pan. The maximum hub rotation was 8.5 mrad and the maximum projected mast displacement along the forward axis was 1.14 mm. The 480 fields here are the small-strain rim solutions. The peak nonlinear rim reaction is also checked with the separate 240 N design load. These margins describe the model and inputs above, pending the complete assembly freeze and physical tests.
