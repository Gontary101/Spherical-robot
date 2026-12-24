# Lifting both arms at rest

On a flat floor, both arms can rise together from support to horizontal with the mast fully raised. This leaves an approximately **1.25 m** front-to-back envelope at axle height. Allow room for the tips during turns. The following checks use an empty 35.580425 kg robot, with the simulator's 0.50 kg moving mast raised 120 mm.

## Geometry and balance

For front/rear sign `s = +1/−1`, joint travel `q` in radians from stow, elevation `a = radians(154.4) − q` and nose-down pitch `θ`, the ideal tip gap in mm is

```
295 − 185 s sin(θ) + 400 sin(a − s θ) − tip_radius
```

The CAD radii are 40 mm front and 37.8 mm rear. MuJoCo uses 40 mm for both floor contacts. In 1,001 equally spaced poses, I scaled each elevation from its zero-gap angle at the current pitch to zero, solving for pitch with the mass centre directly above the wheel contact line at each pose. Both gaps increased at every step. At horizontal (`q = 2.694788` rad), equilibrium pitch was −0.117°, the mass centre was 26.55 mm below the axle and the front/rear gravity compensation was −2.97/−2.99 N·m. The nominal gaps were 256.19/256.01 mm with CAD radii and 256.19/253.81 mm with simulation radii.

## Mast clearance

I regenerated the arm, tip and mast surfaces and used the interval checks in `cad/sweep.py` with its 1 mm requirement. The whole 0–120 mm mast stroke cleared both arms for independent elevations within either of two ranges. Both arms can be between −42° and +90°, or both can be between 142° and stow at 154.4°. Arm-to-arm clearance also passed in each range. This covers the moving groups only, with rigid parts.

The ranges are disconnected. At 120° elevation (`q = 0.6004` rad), either tip housing intersects the mast cap at 20 mm lift and the LiDAR at 120 mm lift. Retract the mast before crossing. For a full fold, reverse the staggered `cad/sweep.unfold` path with the rear arm going in first and retain the `control/arms.py` interlocks. Raising the mast once the arms are latched is geometrically possible. Sensor visibility and latch operation remain untested here.

## One simulated transition

Set the plant and controller to the same mass table, initial axle height 297 mm, both joints 3.386 rad, zero velocity. Use `WBC(up=0.06/robot.mass)` with exact `Robot.state()`, 2 ms steps and zero speed command. Use the default `Ref()` for 1 s. Save the two measured angles as `q0`. Over the next second set both `Ref.lift` targets through `arms.order` to `q0 + (STOW − q0) u² (3 − 2u)`, where `u` runs from 0 to 1. Hold for 3 s.

The last tip load occurred 24 ms into the lift. From the command onward, absolute pitch stayed below 0.10° and the simulated arms never touched each other or the mast. During the hold the smallest tip gap was 253.4 mm. This tests a stationary transfer with exact state feedback. Driving, delayed sensors, disturbances and hardware require separate tests.
