# Preventing front and rear end-stop incursions between risers

The surveyed run uses a 2 ms controller tick and a hidden motor-command delay
of two or three ticks. A body pitch change can remove the front contact while
the state machine still expects it. A positive motor torque that would have
maintained the roller force then accelerates the free arm. Reducing the
force throughout this phase can starve the next crest of pitch momentum.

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

## Reproduction

From the repository root with GNU patch and the benchmark environment,
run the following commands. Use an unused work directory. The isolated
C6 bench is reconstructed from the pinned sources. Only ctlb.py differs
in control logic from crest21C. The observation wrapper expands the
telemetry from 52 to 78 fields. It samples every 2 ms.

```sh
D="$PWD/mk3/bench/stair_crest/travel"
python "$D/build_travel.py" /tmp/travel
python "$D/build_travel.py" --verify /tmp/travel
cd /tmp/travel
NUMBA_DISABLE_JIT=1 TREAD=best N=7 python -I -B "$D/_travel.py"
python worker.py >study.log 2>&1
```

The worker checks the versions of MuJoCo, Numba and NumPy. It uses three
processes and 1,861 tests taken from development runs with archived and
guided mass properties. Keep every refusal and failure in results.out.
The first printed job is a compilation warm-up and is repeated in the
saved file. Store the CPU model and OpenBLAS choice with the result.

The controller implements a conservative estimate for a detached joint
in free motion. The hard stops, tip forces and complete support intervals
in the telemetry require independent review. This run is neither a fresh
blind test nor a hardware qualification. The new frame's mass table must
be tested separately before making a claim about that drawing.
