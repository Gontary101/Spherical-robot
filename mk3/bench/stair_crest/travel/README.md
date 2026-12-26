# Preventing front and rear end-stop incursions between risers

The surveyed run uses a 2 ms controller tick and a hidden motor-command delay
of two or three ticks. A body pitch change can remove the front contact while
the state machine still expects it. A positive motor torque that would have
maintained the roller force then accelerates the free arm. Reducing the
force throughout this phase can starve the next crest of pitch momentum.

See the [follow-up campaigns](FOLLOWUP.md) for paired failures,
including the force history after a rollback. The [transient impact
checks](TRANSIENT.md) compare raw and filtered loads with flexible
contact, bearing reactions and two isolated plate meshes.

The [landing fold study](FOLD.md) records the failed retraction trial
and the comparison of delayed braking with contact dynamics.

## Optional revisions 34 and 35

The [last-riser reach test](REACH.md) allows a limited drive reserve
when the searching front cannot reach the landing. The subsequent
distance test accounts for the command delay and the estimated
braking distance during nominal descent. Both builders accept
`--revision 34` and `--revision 35`. The default remains 30.

## Optional revision 33

The [normal approach guard](DESCENT.md) restricts the additional
front velocity limit to the commanded landing phase at nominal delay.
The longer horizon after a measured late response is unchanged.
Both builders accept `--revision 33`. The default remains 30.

## Optional revision 32

A fixed delay of 10 ms exceeded the compression limit on one selected
trial of revision 31. The optional [braking projection](BRAKING.md)
uses the existing evidence of a late response to predict loss of rear
leverage over a longer horizon. Both `build_travel.py` and
`build_scan.py` accept `--revision 32`. The default remains 30.

## Optional revision 31

The [stress panel](SENSITIVITY.md) identified loaded retreats after
small changes to starting position and motor latency. The
[reserve controller](RESERVE.md) is available as an explicit option
with `build_travel.py /tmp/travel31 --revision 31`. Use the same
option with `--verify`. The default remains the original revision 30.
All revisions remain simulation-only development controllers.

## Evidence and laws

The upper joint limit in the MJCF is 4.2656 rad. The controller
uses the slightly more conservative value radians(244.4). A negative
angular margin denotes entry into the soft MuJoCo limit. The bench's
existing force, contact and penetration limits remain unchanged.

On the archived h33022, continuous pressure to hold the front roller after
crossing interferes with wheel loading. An unchanged terminal impedance
applied to every intermediate crossing removed this failure but led to
other regressions. The intermediate solution in project.patch (crest25)
keeps the previous travel profile up to the point where stopping requires
the spare angle. On intermediate crossings after rear release, and while
settling on treads between crossings, it subtracts 8 ms of current motion
and a 2 mrad reserve. If stopping over the remaining angle would require
at least 80 rad/s², it limits front torque using the kinetic energy of a
0.14 kg m² joint and the available angle, down to a bound of −80 Nm.
The front upper-stop rule for the final crossing is unchanged.

In the 25C trace of g33405, the front skate has no reaction on step 2.
At 14.692 s the remaining travel is 10.4 mrad and speed 0.64 rad/s.
The three pending torque requests of about 20.45, 14.49 and 23.95 Nm
continue to accelerate the arm. The coasting budget allows one more push.
At 14.694 s a maximum brake is requested. At 14.700 s, when that command
first acts, the angular speed is already 1.83 rad/s and the nominal joint
range has been exceeded. The peak excursion is 1.65 mrad. The same
sequence appears on h33501 at step 6 and f35017 at step 4.

The independent rear.patch (crest26) applies the existing 950 Nm/rad,
18 Nm·s/rad upper-limit impedance to an extending rear arm in search
of the lower tread, 15 mrad short of the mechanical limit. In this
phase pitching down can lift the rear pivot past the range of the arm.
The cap leaves a seated rear arm available for propulsive support.

The supplemental pending.patch (crest27, applied to crest26) predicts the
two delayed histories separately. Immediately before request k, slots 112
and 113 hold the previous front requests k−3 and k−2. The torque array
still holds request k−1. Outside the final crossing, shift the history
once per tick. The last crossing retains its use of 112 for slip, initialized
at the first lift tick when 111 is zero. No additional storage is needed.

For a short free swing, model the gravitational holding torque g as
constant and the inertia J as 0.14 kg m². For each delayed request u,
integrate angular speed w and position q over one tick h using

    a = (u − g)/J
    q += h(w + ha/2)
    w += ha.

After each of the two look-aheads, bound the next request so the
predicted state at the end of its tick can stop with half the available
braking torque. With A = 40/J, solve for the maximum next speed v

    h(w + v)/2 + v²/(2A) <= QMAX − 0.002 − q
    v = sqrt(max(0, 2A(QMAX − 0.002 − q − hw/2) + (hA/2)²)) − hA/2
    u_max = max(−80, g + J(v − w)/h).

Use the smallest bound and never increase the native request. This
additional cap only acts in the intermediate stages above when both
measured and projected speeds are positive. Negative discriminants mean
the nominal 40 Nm budget is no longer viable. The saturated response
and previous projection still apply. The model omits coupling, impact,
motor slew, and changes of gravity over at most 8 ms. This is a causal
predictor, not a proof of stopping margin.

## Constant transport delay and the two-history prediction

The delay is fixed within a bench flight. On guided draw 33601 in the
SkylakeX run, the dual prediction of crest27 reduced a 14.1 Nm push to
−2.6 Nm on the third riser under a hypothetical 6 ms lag. The simulated
lag was 4 ms. The later seventh crossing stalled twice despite early
tyre support. This led to the estimator in crest28.

During the first free retraction after riser one, the wrapper observes
the last front shaft velocity w, body pitch rate Ω and pitch-corrected
gravity term g. A difference of successive momentum samples estimates
the effort that drove the preceding 2 ms interval, in Nm,

    effort = Δ(0.14 w − 0.11 Ω) / h + g + 0.15 w − 0.8.

Only the link follows absolute pitch. The rotor adds 0.03 kg m² of
relative inertia. The friction sign applies to retraction. The previous
interval used request k−3 or k−4. The estimator votes only on a command
step of at least 10 Nm and accepts an effort within a quarter of that
step from one request. Two votes for k−3 select the shorter history.
A single k−4 vote vetoes this shortcut. Ambiguous cases retain both
histories. This assumes a constant delay and uses idealized rate
measurements. A switching delay or a loaded arm can defeat the model.

Slots 79 and 80 hold the previous momentum and command only in that
initial free swing. The wrapper clears the votes in slot 111 on entry
to dual support at the final crossing. The seventh crossing uses 112
and 113 for radial speed and wheel momentum. At rear release the slip
latch replaces 112 before reading it and 111 becomes elapsed time.
The tests in `_transfer.py` exercise these transitions and the veto.

## Transferring vertical load before rear lift

In the crest28C log, 14 of 841 starts lacked any upward force at a
sample in the last crossing. These intervals lasted 2–10 ms. For a
40 ms horizon T, the controller seeks to close at most one nominal
tyre deflection (2.5 mm). Radial axle speed vN is positive outward,
calculated from the noisy velocity and estimated edge angle α and
filtered with coefficient h/(12 ms + h). Set

    d = clamp(0.0025 + T vN, 0, 0.0025)
    F = 2 M d / (T² max(0.5, cos α)) × time_gain × traction_gain.

M is the controller's assumed 35.3 kg, independent of the sampled
payload. The time gain rises from 0 to 1 as predicted rear release
approaches from 80 to 40 ms, stays at 1 for 20 ms, then tapers to zero.
The prediction uses the rear tip Jacobian, estimated clearance, stopping
distance and 8 ms transport allowance. It can miss early link release.
Removing F from the two arm requests in the following proportions
preserves the nominal vertical pitch moment. The horizontal pivot
offset is p and the vertical tip Jacobian magnitudes are jf and jr.

    Ff = F (p + jr) / (2 p + jf + jr)
    Fr = F − Ff
    ΔuF = −jf Ff,   ΔuR = −jr Fr
    (p + jf) Ff = (p + jr) Fr.

The wheel commands stay unchanged. Saturation, pitching and link
acceleration can alter the actual reactions.
### Traction from wheel momentum

With two rolling wheels, define the angular momentum pW, assumed
bearing loss B and reaction estimate Ftan by

    pW = (0.24215 + 0.030) (wL + wR) − 2 × 0.24215 Ω
    B = 2 + 0.02 (wL + wR)
    e = pHat + h (last_requested_drive − B) − pW
    pHat = pW + (1 − h/τ) e
    Ftan = e / (τ × loaded_radius),    τ = 12 ms.

Initialize pHat from measured momentum upon entry or if either wheel
stops or reverses. For constant reaction F and an exact drive model,
e[k] = (1−h/τ) e[k−1] + h × loaded_radius × F. This converges to
τ × loaded_radius × F. The drive request can lead delivered torque
by 2–4 ms. A 20 Nm step with 4 ms of mismatch can perturb the estimate
by about 23 N. A free wheel and an unloaded rolling wheel can both
indicate negligible traction.

Crest29 used traction reference A = 0.60 × 0.10 × M g and gain

    clamp(2 − Ftan max(0.5, cos α) / A, 0, 1).

This closed short gaps but three failures appeared in 1,430 starts
in the partial Haswell log. Paired 37307 fell sideways and crossed
the rear stop by 19.03 mrad. Paired 37395 exceeded the roller
compression allowance. Historical 33607 reached 1,499 N on a tread.
The sustained wheel loads on their earlier crest26 trajectories
already began 100, 160 and 136 ms before rear release, respectively.
The first two failures also appear in the 835-start SkylakeX log.
They must remain in any comparison. The logs have different coverage.

### Preserving front effort on a sliding tyre

Crest30 uses the existing 12 ms filtered maximum absolute tangential
slip speed of either wheel, including the yaw-rate correction.
It reduces the traction reference toward one quarter when slip is
substantial. Even a modest positive traction signal suggests contact
when a sliding tyre is close to its friction limit.

    stick = clamp((0.20 − filtered_slip) / 0.07, 0, 1)
    A = 0.60 × 0.10 × M g × (0.25 + 0.75 stick)

The 0.13 and 0.20 m/s endpoints reuse the existing steering cutoffs.
The quarter reference is an experimental choice. To avoid requesting
upward motion during the transfer itself, scale both deductions by
the same fraction if needed, so that jf Ff cannot exceed the positive
part of native front torque minus gravity compensation. Preserve any
stronger native braking. Limiting only this effort had still left
paired 37307 and 37395 outside the force or compression limits.

All three regressions cleared in a local Haswell-kernel screen of
37 selected draws with the combined law. At the final crossing, no
sample lacked all three upward reactions. The longest interval without
an upward front reaction under dual support commands was 24 ms.
The smallest front and rear upper-stop margins were 3.48 and
15.01 mrad. Selection targeted earlier failures, so these numbers
cannot estimate reliability. Only sampled reactions are available.
The campaign contact statistics cover the seventh crossing while
climbing, excluding retreat. The joint margins cover the entire run.

## Reproduction

From the repository root with GNU patch and the benchmark environment,
run the following commands. Use an unused work directory. The isolated
C6 bench is reconstructed from the pinned sources. Only ctlb.py differs
in control logic from crest21C. The observation wrapper expands the
telemetry from 52 to 78 fields. It samples every 2 ms.

```sh
D="$PWD/mk3/bench/stair_crest/travel"
python "$D/test_travel.py"
python "$D/build_travel.py" /tmp/travel
python "$D/build_travel.py" --verify /tmp/travel
cd /tmp/travel
NUMBA_DISABLE_JIT=1 TREAD=best N=7 python -I -B "$D/_travel.py"
NUMBA_DISABLE_JIT=1 TREAD=best N=7 python -I -B "$D/_transfer.py"
OPENBLAS_NUM_THREADS=1 python worker.py >study.log 2>&1
python "$D/report.py" results.out >summary.json
```

The default build is crest30. Use the same `--revision 27`, `28` or
`29` on both build and verify commands to recover intermediate
controllers. The additional transfer tests exercise revision 30.
The builder checks each intermediate digest before the next change.

The worker checks the versions of MuJoCo, Numba and NumPy. It uses three
processes and 1,861 tests taken from development runs with archived and
guided mass properties. Keep every refusal and failure in results.out.
The first printed job is a compilation warm-up and is repeated in the
saved file. Store the CPU model and OpenBLAS choice with the result.

The reports validate the complete list of label/seed pairs and recompute
all thirteen flags against the pinned judge. Use `--partial` only for
an interrupted or ongoing experiment. A seed with historical inertia
and the same seed with guided inertia are separate jobs. Do not combine
two CPU runs as independent samples. The panel named `fresh` contains
previously inspected draws and belongs to development.

The controller implements a conservative estimate for a detached joint
in free motion. The hard stops, tip forces and complete support intervals
in the telemetry require independent review. This run is neither a fresh
blind test nor a hardware qualification. The new frame's mass table must
be tested separately before making a claim about that drawing.

## Campus replay for 33001

The unloaded [campus take](../../stair_take/README.md) is a separate
experiment with the same controller. Its steps have no jitter and
its nominal rise is exactly 0.9/7 m. The plant uses the active campus
model. It starts again on the simulated paving. A benchmark result
for the same seed cannot qualify this trajectory.

From the repository root, after building crest30 in /tmp/travel above,
use fresh work and take directories. BPY and CAMPUS have the meanings
in the campus bench instructions.

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMBA_NUM_THREADS=1
p=mk3/bench/stair_take
python "$p/prepare.py" work 33001 --ctl /tmp/travel/ctl.py --ctlb /tmp/travel/ctlb.py --mem 114
python "$p/capture.py" work 33001 take
python "$p/audit.py" work take
python mk3/bench/stair_crest/travel/take_support.py work take >support.json
"$BPY" "$p/mesh.py" "$CAMPUS" take mesh.json
```

The independent replay reproduced the same 16,607 commands and all
147,460 active contacts in the 33.214 s simulation. The observed 6 ms
actuator delay was retained. The complete trajectory had minimum upper
stop margins of 16.39 and 266.48 mrad. The final rear release command
at 26.848 s followed the start of uninterrupted wheel support by 88 ms.
The front and rear reactions ended 6 and 8 ms after that command. While
both arms were commanded down on this final crossing, the highest
measured gap to the nearer front roller was 0.189 mm and the longest
interval without upward front force was 6 ms.

The only absence of upward reaction from all six contact elements was
the initial 20 ms of settling before the grip test. A single sample at
17.662 s on riser four had only 5.27 N of total upward force at the rear
roller. The first riser had 36 ms without front reaction during dual
support. Continuous front support remains unproved. The support script
uses the signed vertical components including friction, while the
original campus audit measures compressive normal force.

The proposed 19–29 s excerpt at 24 frames/s shows the last three
crossings. Its minimum sampled total upward reaction was 89.43 N. On its
last frame the axle was 0.894 m above its initial height. This excerpt
has a separate driver, load and telemetry check because the default
campus audit uses a later window. The maximum measured distance from
a loaded point to the visible mesh was 4.745 mm on approach paving
and 2.614 mm on the staircase. No distance exceeded the declared 5 mm
survey range. The visual mesh check does not measure stress or certify
clearance of the assembled robot. No physical robot was tested.

## Development campaign and all-riser audit

The [paired results](CAMPAIGN.md) cover all 1,861 draws on each host,
including refusals and retries. The [support replay](SUPPORT.md) uses
the same controller and an additional pass over the recorded forces.
It distinguishes signed reaction, geometric clearance and controller
phase, including intervals that extend beyond a phase boundary.
