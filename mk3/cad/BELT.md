# Removable belt supports

## Scope and release decision

Each belt carries a camera, lights, a loudspeaker and a switch or socket. The rear belt also carries antennas. The old three-insert joint is insufficient in the landing calculation. The high M4 at 15° is closest to the line of the other two. They have little leverage to resist overturning. The unsupported camera bridges and shell also bend under inertia.

Retain the three original plate holes, M4 screws, bushes and inserts. Print a continuous PA12 shoulder on each panel. Its load passes through a sacrificial polyurethane sector to the **fixed outer cylinder** of the corresponding arm actuator. The carrier already holds the arm. Include both demands on its ten screws. The widened camera jamb backs the 16.7 mm window rebate. Its limits at y = −17.55 and +18.70 preserve the original clear aperture and leave 0.45 mm to the nearest rear antenna strip. Check that space on the actual print. The two M3 screws still locate the camera. Four compliant silicone beds support the housing on its sides.

The result is a design conditional on qualification. **Do not release the assembly for use until the joint, case and removal tests below pass.** A passing simulation does not establish that the manufacturer's case accepts this load, that an adhesive has these properties on the actual finishes, or that a camera still works after a drop.

## Drawing and procurement

All lengths below are in millimetres. Read the front panel in the vehicle frame and rotate 180° about z for the rear.

| Feature | Installed geometry | Requirement |
|---|---|---|
| PA12 shoulder | About the actuator axis, radius 62.3 to 66.0, y 18.5 to 33, angles −80° to +80° | Same print and process as the panel. At service temperature and moisture, elastic modulus 1.6 GPa, yield at least 42 MPa. |
| Fixed stator bed | Radius 60.0 to 62.3, y 18.5 to 31.4 over the same arc | Two-part PU tested on primed PA12 and the actual case. Cured thickness 2.0 to 2.6. Effective normal modulus 10 to 14 MPa. Combined normal and shear strength at least 3 and 2 MPa respectively. |
| Camera beds | Two each on the faces at y = ±12.5. Each 22 by 43, 1 to 23 from the rear face and 0.5 to 43.5 on each side of the centre along the long axis | Two-part silicone tested on the actual finishes. Thickness 0.20 to 0.30. Effective normal modulus 1.3 to 1.9 MPa. Normal and shear strength at least 1.6 and 1 MPa respectively. |

Require an effective shear modulus of the matching normal modulus divided by 2.95 over the working strain, temperature and loading-rate range. Measure the installed load-displacement curves using the drawing aspect ratios. The input is a **joint** stiffness. A bulk modulus or a hardness reading cannot establish it. The constitutive law is linear for this calculation. Significant hysteresis, stiffening, damage, large shear-normal coupling or departures from the model require a new check.

Treat density 1.10 g/cm³ as the mass allocation for the cured beds including primer and embedded cord. The nominal added mass is 41.47 g for both panels, including the additional PA12. Weigh both assemblies with the cord, process residue and any service hardware. Check the vehicle mass budget after every substitution. The BOM prices are allowances. No adhesive vendor or cure schedule is qualified by this design.

## Make and replace

1. Inspect the printed shoulder, wall, camera aperture and insert bosses before assembly. Remove powder and burrs. Reject cracks, voids, partial fusion and distortion. Confirm the pocket and bond thicknesses by dry fit on the three M4 seats. Measure the actuator shell, camera and the nonrotating extent of the cylinder on the received parts. Reject a mismatch with the model.
2. On the bench, mask the lenses, microphone, ports, window and plug. Clean and prime to the qualified process. Fit the camera on its two M3 screws and gauge the four filled pads. Keep the sealant off the optical face. Cure and check alignment, field of view, plug clearance and camera operation. To replace the camera, remove the window, unplug the lead and remove the two M3 screws. Separate each bed with a protected thin cutting line inserted through the open pocket. Renew all four pads and the window seal.
3. Isolate both batteries and support the vehicle. Follow the relevant arm or rim job in the service guide. Remove the drawer and disconnect the panel leads. Mask the output, seals, vents, fasteners, wheel, arm, cables and all bonded areas still needed for access. Form the stator joint with the panel in its gauged, fastened position. Use a removable mold or a qualified wet assembly process with accessible fill and vent paths. Verify wetting and continuous fill. Keep the adhesive off all rotating surfaces.
4. During casting embed one low-density, nonconductive, abrasion-resistant U-shaped cutting cord, diameter at most 0.25, at mid-thickness. Keep the two legs inside the 0.6 edge allowances and the return inside the upper 2° end allowance. Capture the two ends in the lower 2° allowance for access after removing the drawer. No loose tails or metal wire. The cord displaces adhesive. The drawing shows their combined occupied volume. Exclude both 0.6 edge strips and both 2° end strips from the resisting area.
5. Keep the fixture in place until the qualified cure and witness checks pass. Inspect for squeeze-out, gauge the gap, verify unrestricted arm travel, check seals, rotation and camera operation. Never energize with an uncured bond.
6. On removal, support the panel. With the drawer out, use protected tools to draw both ends and cut the PU bed. Do not lever on the stator or pull the panel off against live adhesive. Confirm separation before translating the front panel along +x or the rear along −x. Strip both seats, inspect for coating damage and repeat the complete bonding process. Replace a damaged case or print. Every cut joint is single-use.

The assembly and service solvers handle cured sealants as consumables. Their rigid translations test the solids after separation. They cannot prove that the mold, cord, tools and operator fit and work. Demonstrate filling, cutting and repeated removal on a representative assembly before accepting the procedure.

## Calculations

Run from the root of a complete checkout with the project CAD environment and current landing data.

```sh
python3 mk3/cad/test_belt.py
python3 mk3/cad/calc_modules.py table
python3 mk3/cad/calc_belt.py --case all
python3 mk3/cad/calc_belt.py --mesh 8 --case all
```

The mechanical freeze includes `calc belt` on its own shared build after the time-domain landing step. The separate finer run is a mesh sensitivity check. Preserve all failures and verify that the same zones carry the loads on both meshes. If a finer mesh crosses a limit, withhold release and resolve it. Run the normal freeze as well for collisions, wheel and arm sweep, assembly, maintenance and the remainder of the vehicle.

- `calc_modules.py` retains the acceleration sweep, stiffness ratio 0.4 across each screw and additive pull/shear interaction. It prints the hypothetical factor with no PU. The installed seat adds a distributed normal and two shear springs at each station. The minimum over stiffness cases is judged. Axial insert stiffness spans 1 to 150 kN/mm and includes unequal grip cases up to 505/130/130 kN/mm. The stiff limits bracket a 205 GPa steel M4 shank on 5.1 and 20.1 mm grips. Measure the joint compliances. A more compliant, stiffer or substantially asymmetric joint requires a new calculation.
- For each panel the rigid calculation and `calc_belt.py` include the window, front glass, camera screws, three inserts and all new compounds. The rear group includes both Wi-Fi antennas and LTE. The code transfers the complete stator force and moment to the same ten M4 joints already supporting the arm. Per bolt, it adds the independent worst utilization with the arm to the worst additional utilization. This triangle bound deliberately allows the peaks to coincide. No support from friction or the moving bearing is credited.
- The panel check uses quadratic tetrahedra with PA12 at 42 MPa and a factor of 1.15. It retains all element Gauss points and the maximum equivalent stress, including the bosses. The mesh command gives a maximum size. Local sizes at the inserts, stator and camera are 2.6 to 2.9 on the 10 mesh. The 8 mesh scales these too. The insert bore surfaces are held. Accessories use resultant- and moment-preserving force patches. The panel uses positive lumped mass. The camera has six degrees of freedom coupled by both M3 attachment zones and the four actual side beds. The fixed-case joint uses the smaller contact area on the inner radius. Compliant rectangles use positive tributary areas. Mesh points farther than 3 from an interface quadrature point stop the check.
- For linear responses the maxima of norms and support projections over the acceleration samples occur on the convex hull. Every case uses that exact hull or all samples. The panel checks nominal, jointly soft and jointly stiff properties. Other parameter combinations and intermediate states remain unverified. Each bond must satisfy `1.15 × (abs(normal) / normal_limit + shear / shear_limit) ≤ 1`. The output gives each separate peak and the simultaneous interaction. A projection onto the original outward normal bounds approach to the cylinder. Keep the existing 0.2 camera deflection budget at 5 g and the 1.25 remaining tolerance stack. The original tolerance check remains in `calc_body.py`.
- The calculation treats the arm casing and plate seats as rigid relative to each other. It uses the project landing acceleration envelope. The flexible body, adhesive dynamics, motor-shell ovalization, dimensional drift, clearance under combined motion and shock survival of bought parts still require measurement. A geometric sweep with rigid parts is only one part of that evidence.

## Physical acceptance before release

1. Verify the actuator manufacturer's permitted fixed-case loading, bearing alignment, coating compatibility and cooling. Instrument a mounted stator at the actual ten screw seats. Apply the full radial, axial and torsional load envelope with the arm present. Reject fretting, cracking, permanent indentation, bearing drag, insulation or sealing damage, loss of preload, optical misalignment or contact with the moving assembly.
2. Test aged coupons and full-scale joints on the actual substrates and surface preparation. Include the thinnest and thickest installed sections, cut cord and menisci, combined tension, compression and shear, peel, creep, humidity, fluid exposure, thermal cycling, fatigue and loading rates covering the shock. Reject voids inside the credited footprint, local debonding or measured strength or compliance outside the drawing. Verify the screw, insert and camera boss capacities separately.
3. Measure panel modes, substrate movement and response with accelerometers and high-speed displacement measurement. Begin at reduced energy on a restrained rig. Check camera-to-case, arm-to-panel and wheel-to-body clearances throughout travel, with production tolerances. Stop on any contact outside the designated seating, bond damage or increase in backlash. Repeat on each side at the specified drop conditions only after the preliminary tests pass. Inspect all load paths and verify camera calibration and full travel after the tests.
4. Demonstrate repeated replacement on both ends. Reject inaccessible pull ends, cord breakage, gouging, damaged wiring, loss of bond area or any interference. Recheck mass and clearance after replacement. Record the adhesive lots, surface process, dimensions, cure history, test curves, images, rejected units and acceptance results.
