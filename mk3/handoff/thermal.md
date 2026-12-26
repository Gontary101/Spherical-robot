# Stationary computer cooling

The working environment for this check is dry air at 40 °C at sea level, with
the wheels stopped. The [J401 carrier](https://wiki.seeedstudio.com/J401_carrierboard_Hardware_Interfaces_Usage/)
has a 60 °C upper operating temperature. Use 99 °C at the Orin junction as the
design ceiling. The normal 15 W check retains the project's additional factor
of 1.15. The 25 W check tests a sustained excursion.

## Two paths to the room

The 40 mm square module pad feeds a 45 × 40 × 8.5 mm aluminium spreader.
A film transfers heat to the machined left plate. Specify both interfaces under
the installed preload, including both contacts in each measurement (ASTM D5470).
The pad must achieve at most 0.80 K cm²/W at 0.50 mm compressed thickness and
the film at most 0.24 K cm²/W. Use 0.131 K/W from junction to module face.
Validate this stack, contact pressure, flatness and the permissible load on the
module with the supplier before release. Conductivity minima for the block
and plate are 160 and 130 W/(m K).

The carrier, storage, router, fan and auxiliaries put 9.5 W into the housing.
Air enters from the core, passes through the housing and exhausts into the
wheel cavity. The balance returns that enthalpy to the core. The auxiliary
source on the bottom plate adds another 2 W. The closed air circuit gains
no credit for fresh air at its inlet. The room sinks use equivalent
conductances 0.53/(1/6+1/8) W/K through the wheel and
0.15/(1/6+1/8)+2 W/K through the core. The latter includes 2 W/K by
natural ventilation. The effective surface coefficients include radiation,
8 W/(m² K) on open plate surfaces and 13 W/(m² K) in the mixed housing.
These are boundary assumptions to measure on the assembled robot.

## Calculation and release tests

Run `calc_body.py` on the actual assembly. In `thermal.py` the solver integrates
the pad footprint over 3D block cells, conducts to a perforated sheet only
where metal remains, and solves the sheet, block and air temperatures together.
It uses harmonic conduction at changes in thickness. Repeat with and without
heat transfer through the tray floor. Report separate worst values over
2, 1.5 and 1 mm grids with 3, 4 and 5 layers in the block. The registrations
also change between grids. Grid spread measures sensitivity to discretisation.
It does not cover material or air-flow uncertainty.

On the drilled plate before the arch reinforcement, the highest values across
those cases were 75.60 °C at the junction and 53.26 °C in the housing at 15 W.
At 25 W they reached 97.42 °C and 56.44 °C. These values assume **1.0 L/s
measured through the assembled housing**. The [Noctua NF-A4x10 5V PWM](https://www.noctua.at/en/products/nf-a4x10-5v-pwm/specifications)
free delivery of 8.9 m³/h and shutoff pressure of 1.95 mm of water apply to
opposite ends of its curve. Neither establishes the installed flow.

At 25 W with the conducting floor on the 2 mm grid, a drop to 0.50 L/s gives
61.21 °C in the housing. At zero forced circulation this model predicts
77.26 °C. Verify through-flow with wheel, wiring and cover installed, then
instrument the carrier inlet, its hottest air pocket, the plate and the
module during a 40 °C stationary soak to equilibrium. Exercise a blocked
inlet and a stopped fan. Require temperature and tachometer supervision
and a safe shutdown before the limits during either fault. These hardware
checks and the shutdown behaviour remain unverified.
