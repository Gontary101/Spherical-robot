# GYRA Mk3 · Engineering handoff

**Status on 29 December 2026** — the simulation film is complete. Hardware release and autonomous operation around people remain unqualified. There are no physical test results. The [run guide](mk3/README.md) and this handoff supersede the work queues in earlier notes.

## Establish the baseline

Use `main` and record `git rev-parse HEAD` for every new study. Run `python mk3/current.py check` first. The reference assembly has **1,261 parts, 454 screwed joints and 35.686142 kg** empty. Its centre of mass is 20.31 mm below the axle. Use the per-body [CAD mass table](mk3/evidence/mechanics/mass_properties.json) for comparisons. Scaling total mass alone changes the dynamics differently.

| Evidence | What it covers |
|---|---|
| [Mechanical record](mk3/evidence/mechanics/) | CAD, material assumptions, fit and load cases. The later `be2170f` checkpoint records six passed stages of 28. |
| [Motion record](mk3/evidence/motion/) | Paired runs with original and corrected inertias. Earlier successful routes do not establish success on the corrected model. |
| [Gravité](mk3/handoff/film_edition.md) | 22 shots from selected simulation trials and studio animation. The seven-step excerpt and guided market shot use earlier configurations. |
| [Release procedure](mk3/handoff/freeze.md) | A single revision must supply all required results. The 26 stages passed at `b30959c` and the partial repeat at `2e7f77c` cannot be combined. |

## Next engineering work, in order

### 1. Keep the arms folded under shock

The fastened rear arm sets the retention requirement. Its first mass moment is 0.304322 kg·m, so a 5 g equivalent acceleration demands **14.927 N·m** at the stop without pivot friction. The chamfered pin provides **11.463 N·m** in the [contact model](mk3/cad/arm_detent.py). The film omits that contact.

- Recompute the spring and cam on a new two-hole coupon at radii 63.13 and 74.58 mm. Measure the installed gap, tolerance extremes and residual ligament. The 15.13 N·m lower bound belongs to a different hole pattern.
- Test retention, release and return over the measured gap range. Require ≥14.927 N·m retention, opening factor ≥1.50 and closing factor ≥1.10. Check impact escape with the arm restrained before changing the full assembly.
- Repeat the folding sweep with a 32° front lead and ±2° tracking error per arm. Check that the retained package clears the loaded wheel and drawer.

[Detent comparisons](mk3/evidence/mechanics/#keep-the-two-detent-experiments-separate) · [Load derivation](mk3/handoff/load_basis.md#stow-retention-and-release)

### 2. Close the mechanical load path

| Open point | Next decision and evidence required |
|---|---|
| Arm pivot and tip clutch, LC7 | The trunnion gives 1.465 against 1.50 and the single clutch 1.213 against 1.30. Measure installed load sharing or specify sufficient capacity. Check the bonded boss, effective lap and shaft engagement separately. |
| Drawer and plate, LC8 | One replay left **0.04864 mm** raw clearance. Measure output tilt through 80 N·m, targeting ≤3 mrad. Sweep correlated deflections, assembly errors and contact loads. Require positive clearance throughout the tolerance stack. |
| Deck and printed rim | Keep the machined 7075-T651 channel for the next comparison. Verify stock, fasteners and fatigue. A cold rim replay between sampled orientations reached **242.89 N** above the 240 N frame input. Refine the controlling angles and offsets and replay the matched hub and rim loads together. |
| Wheel bearings and drops | Both inner 6910LLU bearings missed the 1.50 shock target even with ideal sharing across the 480 cold cases. Establish a feasible arrangement and check housing engagement before any drop qualification. Keep 220 mm empty and 200 mm loaded as study cases. |

The earlier 2.94% allowance applies only to one tilted-landing study. Keep the separate strain, force and repeated-load checks. See [mechanical findings](mk3/evidence/mechanics/), [load definitions](mk3/handoff/load_basis.md) and [frame transfer](mk3/handoff/cold_rim.md).

### 3. Resolve braking and the final stair transfer

**Braking.** On an 8° descent the corrected run peaked at 1.160 m/s for a 0.496 m/s command. Log the command, axle speed, brake torque, contact and slip on the same 500 Hz clock. On the separate level course the 2 m/s service manoeuvre still travelled 7.822 m after the request and failed one of eight sensitivity cases. Define a stopping envelope from available visibility, delay, grade and measured friction. Test service and emergency stopping separately before increasing operating speed. [Braking study](mk3/bench/getup_power/BRAKING.md)

**Stairs.** Replay all seven risers, including riser four, at corrected inertias. Inspect wheel support, front and rear normal forces, rear penetration, lateral roll and momentum across arm release. Repeat with finer closed-loop integration and unchanged sensor timing. The corrected run lost contact for 4 ms on riser four. During the seventh transfer the front unloaded for up to 10 ms. Separate open-loop probes on the film take found 5.625–7.344 ms with no normal force. Geometric contact alone cannot establish support.

Revision 35 finished 1,613 admitted starts on each of two machines, with 248 grip refusals per machine. Both used the same development cases. Freeze the admission rule and controller before an independent cohort. Keep the original target of **zero falls and at least 95% of started climbs completed**. Report refusals, retries, safe stops, force violations and support gaps separately. Validate tread geometry before committing to a climb.

[Stair replay](mk3/stairs/) · [Paired development trials](mk3/bench/stair_crest/travel/FOLLOWUP.md#revision-35) · [Contact refinement](mk3/bench/stair_take/INERTIAS.md)

### 4. Recover the right guide and finish the route

- **Guide identity.** The original campus trial reached four waypoints in all three depth variants. The corrected model reached none. Moving expiry before association admitted a wrong guide for 200 consecutive observations. Preserve tracks that were seen apart as distinct. On ambiguous identity, stop, require fresh observations and request explicit reauthorization. The protective veto reached only 3/4. Require 4/4 with fresh correct detections at each arrival, no identity switches, contacts or falls on independent scenes. [Acquisition and recovery evidence](mk3/evidence/motion/#cooperative-following-fails-on-the-corrected-table)
- **Localisation and planning.** Oriented faces reduced horizontal p95 error from 49.63 to 11.62 mm in one night pair. Both reached 2/5 goals in 240 s. Replay common scans with fixed timing and compare steering, speed and progress at the first divergence. Evaluate mission completion and safety alongside pose error. [Shared scans](mk3/slam/SWEEPS.md)
- **Route safety.** D41 reached 20/20 objectives. Two football impacts failed the contact criterion. Reproduce the launch, inspect the predicted swept volume and braking distance, then vary launch time on held-out routes. Keep contact failures visible. [Route record](mk3/autonomy/tools/route/)
- **Recognition.** Keep object reporting offline. Test convincing lookalikes, absent targets, correct first reports and abstentions on independent routes. Preserve reserved seeds 10–17. [Protocol](mk3/recognition/report_study/PROTOCOL.md) · [Proposed evaluation](mk3/recognition/report_study/VALIDATION.md)

### 5. Requalify one configuration

Keep electrical and thermal studies **paused**. Their existing findings remain open. Once the design is stable and those studies resume, run all 28 release stages on one commit with the corresponding simulation model. Save inputs, raw logs, failed cases, code and environment identities with the report. Require physical measurements of the assumed material, bearing, friction and retention properties before any hardware sign-off.

For historical commands and archived alternatives use the [study index](mk3/handoff/) and [Git recovery instructions](mk3/README.md#recover-earlier-work). Keep old evidence attached to its original revision.
