# What would falsify the stair model on a bench

**Simulation only.** The current evidence does not authorise a
physical ascent. The [historical safety decision](../../../handoff/stairs.md)
still applies. The following are proposed measurements on isolated
components, captive fixtures and controller replays. They have not
been performed. A result outside a model assumption calls for a new
model and a new evaluation. Passing an individual check cannot qualify
the machine for operation on stairs.

## First check the source of the numbers

The [development runs](CAMPAIGN.md) reused seeds. Only 1,113 of the
1,613 departures on each host used the guided mass table. The other
500 used the historical assembly. The campus film is a separate
unloaded simulation. The values below come from the simulated model
unless identified as fixture targets or proposed tests.

For each physical specimen, record its assembly revision, serials,
fasteners, tyre and pad batches, payload position, temperature, supply
voltage, test fixture, instrument calibration, sample times and
measurement uncertainty. Store raw unfiltered signals with common
timestamps as well as derived peaks. Distinguish a measured zero from
a value below the instrument resolution. Classify an interval spanning
a limit as unresolved.

The [local impact replays](TRANSIENT.md) revisit three of the
short blows and the sharing of forces at the actuator. Use those
records with the proposed component tests below.

## Timing, sensing and effort

| Model assumption | Proposed experiment | Evidence that would invalidate use of the present result |
|---|---|---|
| A 2 ms control period and a constant two- or three-sample motor delay for a whole flight | On a dynamometer, replay the four command channels with the actual bus, controller load, low and high battery states and warm drives. Time-stamp the estimator state, command, bus delivery, shaft current and output torque. Resolve response onset and rise time separately. | One missed command, delay switching between cycles or a torque response inconsistent with either fixed 4 or 6 ms history invalidates this delay model. A matching mean latency cannot establish it. |
| Free arm torque follows measured rate changes with the controller's assumed inertia, friction and gravity | Replay first-riser retractions on an instrumented joint. Compare the selected history to time-stamped applied torque. Repeat with encoder quantisation, IMU filtering, load and clock offsets present. | A short-delay selection while a longer command history still drives the joint invalidates the shortcut on that run. Preserve abstentions and the rejected transitions. |
| The arm can stop within the available travel | Locate each physical stop relative to the encoder in both directions. Measure backlash, load deflection, thermal drift and torque-reversal delay using a restrained joint. Replay the fastest extensions with a noncontact displacement probe and a separate safety catch. | The shortest simulated front margin was 2.184 mrad, about 0.125°. Any measured early engagement or combined uncertainty meeting or exceeding this margin consumes the numerical clearance. The corresponding 400 mm arm arc is only 0.874 mm. An arc length is not a vertical tip gap. |
| The nominal 48 V torque-speed model and friction law apply | Measure torque against shaft speed and sign, phase current, bus sag, braking energy, bus overvoltage and torque slew over the complete command records. Compare measured torque with applied torque from the simulator after its limits. | Current limiting, thermal derating, voltage collapse or late torque reversals affecting the replay require repeating it with the measured drive law. A peak torque rating by itself gives no response-time bound. |

The campaign's largest single-tick phase-current estimate is
80.81 A peak. The largest estimated simultaneous source power is
1.271 kW, equivalent to 26.49 A at 48 V with ideal conversion. The
source estimate in `meter.py` includes fixed-resistance copper losses
and positive shaft power. It does not specify inverter current,
battery protection settings, available regenerative absorption, motor
temperature or continuous-duty capacity. The 120 N·m output cap gives
80.81 A peak under the assumed torque constant of 2.1 N·m per RMS
ampere. The current estimate therefore follows from the model cap.

### Two error scales worth measuring

For a 10 N·m change in front request, the lag classifier accepts an
effort estimate within 2.5 N·m of one of the candidates. At a 2 ms
sample period, the inertial terms alone contribute

    error = (0.14 Δe_arm_rate − 0.11 Δe_pitch_rate) / 0.002.

A 0.0357 rad/s change in arm-rate error or 0.0455 rad/s change in
pitch-rate error alone can consume the whole window. These are
differences of errors at successive samples. They are not per-sensor
ratings. A twice-differenced angle with independent rounding to a step
of q radians can contribute up to 2 × 0.14 q / (0.002)² N·m. Using
the entire window for this one error gives q below 35.7 µrad, before
any allowance for acceleration coupling, shaft compliance or filtering.
A drive that supplies rate directly needs a separate error measurement.

The wheel-momentum observer divides a residual angular impulse by
0.012 s × 0.2945 m. A 20 N·m total drive step with a 4 ms timing error
corresponds to about 22.6 N before the filter's decay. Its traction
reference varies between 5.19 and 20.78 N before the angle projection.
Thus timing error alone can approach the signal used to regulate
load transfer. Instrument the wheel reactions independently. Compare
estimated tangential effort to tangential force, and compare the
separate signed vertical channels with the [support audit](SUPPORT.md).

## Ground, payload and survey

| Model assumption | Proposed experiment | Evidence that would invalidate use of the present result |
|---|---|---|
| The entire flight belongs to the tested geometry | Use a traceable survey of all seven nosings in the gravity frame. Propagate bounds on registration, floor datum, axle pose and the first nose. Feed the intervals to the [survey screen](../../../autonomy/stair_survey.py). Check tread width and nosing radius separately. | Any incomplete scan, cumulative x or z discrepancy including uncertainty above 5 mm, approach interval outside 0.8–1.0 m or approach slope outside ±1° fails the screen. A local spacing check cannot bound cumulative error. The controller does not independently verify the whole flight. |
| The approach grip test represents each rolling and braking surface | Measure representative tread and riser coupons with the actual tyre over realistic normal loads, slip speeds, temperatures and contamination. Compare approach estimates to independently measured traction. Repeat with different approach and tread finishes. | An accepted approach paired with low grip on any step disproves a guaranteed lower bound. On the existing uniform-surface development draws, 7 of 72 with simulated friction below 0.66 already started. Of 248 refusals, 183 had simulated friction at or above 0.66. The gate uses an estimate. |
| The simulated mass distribution and raised mast match the assembly | Weigh the assembled machine and measure its centre of mass and inertia with the mast raised, empty and with the intended 2 and 4 kg loads secured. Measure cargo movement during a restrained replay. | The guided table assumes 35.5804 kg empty and a fixed added point load 140 mm below the axle on the centreline. A different tensor, load location or moving load needs its own replay. Aggregate mass alone is insufficient. |
| Wheel and roller compliance, one-way clutch drag and landing loads match simulation | Use separate force plates for the main wheels and each tip. With the robot mechanically restrained, measure force versus deflection, rebound, tangential force and reverse creep at operating temperature. Test each rear roller separately over a gap. | Reactions missing while the observer predicts support, excessive compression or transmission of a larger load than analysed invalidate the corresponding landing model. One positively loaded group cannot establish static stability. |

## Structural checks and resolution

Use the [load-basis note](../../../handoff/load_basis.md) and
[component tests](../../../cad/README.md) to identify the relevant
part, load direction, bandwidth and duration. The frozen stair judge
uses different signals from the general recording checks. Preserve
both the physical peak and a separately filtered comparison signal.
The 2 ms simulation samples cannot resolve all 5–7 ms landing peaks.
For example, a 10 kHz instrument gives 50 samples in a 5 ms event if
the transducer, amplifier and antialias filter support that bandwidth.

- The simulated axial arm-root limits are 600 N front and 570 N rear
  at 100 Hz. The largest development values were 565.73 and 541.04 N.
  These leave only 34.27 and 28.96 N to those model limits. They are
  not measured structural safety factors. Preserve front and rear
  channels separately and record peak duration.
- The [CAD fixture specification](../../../cad/README.md) asks for
  opposed deflections on the actuator output. At a 400 mm lever and
  200 mm gauge radius the two-direction reading difference must not
  exceed 1.4 mm under 10 N or 4.4 mm under 200 N. Check the original
  low-force reading again after unloading. Permanent deformation or
  rough rotation rejects the specimen. This test alone leaves impact
  ratings and actuator housing strength unresolved.
- The same specification requires a rear roller sleeve bond test at
  1,650 N and a one-roller 1,000 N fixture load for five seconds at
  mid-roller and 10° offset. Inspect rotation, pins and slots. Under
  350 N, the lateral rolling pull must stay below 35 N. Verify the
  clutch and 61902 trunnion exceptions in [freeze](../../../handoff/freeze.md)
  against the actual hardware revision. A prior acceptance of an
  analytical margin provides no test evidence for the supplied parts.
- At the edge the repeated simulated limit is 600 N per main wheel.
  The development maximum was 534.98 N. Characterise the actual TPU
  rib and printed rim under the intended load cycles and temperatures.
  Inspect bond tearing, permanent set, fastener slip and loss of
  clearance before declaring a service interval.

The proposed tests leave out a free ascent, a descent and any trial
with people on or below the flight. Outstanding work includes a
separate safety case for restraint, independent shutdown, stopping
space, loss of a drive, asynchronous sensor faults and recovery after
a hard landing. No film or campaign result supplies that safety case.
