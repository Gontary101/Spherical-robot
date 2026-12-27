"""Balanced 13S3P packs under positive DC load. SI, see POWER.md."""
from dataclasses import dataclass
import math

EMPTY_V = 13 * 3.2                    # open circuit
NOMINAL_V = 13 * 3.6
PACK_OHM = 13 * .022 / 3 + .035      # cells, strips, BMS, fuse and leads
BUS_MIN_V, BUS_FACTOR = 30., 1.15
WAGO_A, AVERAGE_FACTOR = 41., 1.5
DRIVER_IDLE_W = 3.

# consumer: W on the 12 / 24 V side (the last one on the bus): all on | as the software runs today | sleeping while it drives by day | standing, awake | parked
# est = my estimate, to be measured on the bench. "today": nothing is throttled, only the coil driver holds the contactor by itself. The range uses "today";
# "sleeping" needs perception inside 10 W and one camera at 15 Hz, the rear one only for driving backwards and for stairs: not shown yet
LOADS = {
    "Orin NX 16 GB (nvpmodel 15 W | 15 W | 10 W | 10 W, half loaded | suspend, wake by CAN or network)": (15.0, 15.0, 10.0, 6.5, 0.8),
    "J401 carrier, NVMe, exhaust fan incl. 0.35 W max (est)": (5.0, 5.0, 3.0, 2.6, 0.5),
    "Mid-360 (sampling, parked: standby, est)": (6.5, 6.5, 6.5, 6.5, 2.0),
    "2 x D435i (both 30 Hz | both 30 Hz | front one 15 Hz | front one 6 Hz | off)": (3.8, 3.8, 1.9, 1.5, 0.0),
    "router RUT241, switch (WiFi and LTE | same | idle)": (3.5, 3.5, 2.5, 2.5, 2.0),
    "2 x CAN, IMU, receiver": (1.5, 1.5, 1.5, 1.5, 0.6),
    "light seams (40 % | 40 % | 10 % by day | breathing 5 % | off)": (7.9, 7.9, 2.0, 1.0, 0.0),
    "head and tail lights (50 % | 50 % | off by day)": (6.0, 6.0, 0.0, 0.0, 0.0),
    "contactor coil, relays (no driver | driver holds at 45 % PWM after 0.2 s: 1/5 of 7 W, est)": (7.0, 1.9, 1.9, 1.9, 0.0),
    "mast servo, amplifier (powered | powered | servo torque off, amplifier shut down)": (1.5, 1.5, 0.4, 0.4, 0.0),
    "4 actuators, electronics (est; parked: contactor open)": (4 * DRIVER_IDLE_W,) * 4 + (0.,),
}
EFF = 0.90                                                         # converters


def auxiliary():
    """Columns at the pack bus, including the four drivers' idle draw."""
    loads = list(LOADS.values())
    return tuple(sum(q[k] for q in loads[:-1]) / EFF + loads[-1][k] for k in range(5))


def copper(torque, motor):
    return 1.5 * motor["R_line"] * (torque / motor["kt"]) ** 2


def stairs(motor):
    """Average, simultaneous peak and one-pack peak demands, in W."""
    idle = auxiliary()[0]
    loss = lambda t: copper(t, motor)
    average = 2 * loss(60) + 2 * loss(40) + 2 * 40 * .5 + 33 + idle
    peak = 2 * loss(120) + 2 * loss(80) + 2 * 120 * 1.0 + idle
    single = 4 * loss(80) + 160 + idle
    return average, peak, single


def ratings(packs):
    """Component, current rating, required factor, resisting parallel paths."""
    if packs not in (1, 2):
        raise ValueError("one or two packs required")
    return (
        ("BMS", 60., 1.5 if packs == 2 else 1.2, packs),
        ("cells 50S", 25., 1.5, 3 * packs),
        ("SBS50 per pack", 50., 1., packs),
        ("contactor SW60B", 80., 1.2, 1),
        ("10 AWG from the contactor", 110., 1.2, 1),
    )


@dataclass(frozen=True)
class Discharge:
    demand_w: float
    current_a: float
    voltage_v: float
    ceiling_w: float

    @property
    def reserve_w(self):
        return self.ceiling_w - self.demand_w


def discharge(demand_w, packs=2, voc=EMPTY_V, pack_ohm=PACK_OHM):
    """High-voltage solution of P=I(Voc−RI). Never clip the requested load."""
    if not all(map(math.isfinite, (demand_w, voc, pack_ohm))) or demand_w < 0 or voc <= 0 or pack_ohm <= 0:
        raise ValueError("invalid discharge inputs")
    current_limit = min(amps * paths / factor for _, amps, factor, paths in ratings(packs))
    r = pack_ohm / packs
    discriminant = voc * voc - 4 * r * demand_w
    if discriminant < 0:
        raise ValueError("requested power exceeds the source maximum")
    voltage = .5 * (voc + math.sqrt(discriminant))
    # Restrict the ceiling to the stable branch and apply the voltage margin.
    limit = max(0., min(current_limit, voc / (2 * r), (voc - BUS_FACTOR * BUS_MIN_V) / r))
    return Discharge(demand_w, demand_w / voltage, voltage, limit * (voc - r * limit))
