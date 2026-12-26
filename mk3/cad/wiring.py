"""
Wiring table of Mk3 (the parts are in body.py).   python3 mk3/cad/wiring.py [--csv]     prints it and checks every wire and fuse; exits non-zero if one is too small

Power path: two packs 13S3P, each with its own BMS, 60 A fuse and touch-safe connector -> battery bus (rear blocks of both bowls, joined by the rear harness) ->
contactor in the left bowl (pre-charge beside it) -> motor bus (front blocks of both bowls, joined by the front harness) -> four actuators, regen clamp with
brake resistor in the right bowl. The minus blocks of a bowl are joined under the hub, those of the two bowls by the front harness. The converters (right bowl) hang on
the battery bus, so the computer (left bowl) stays on when the emergency stop opens the contactor.
Data: everything ends in the computer's housing in the left bowl. Two USB-CAN adapters for the actuators, the camera cables and the adapter boards are inside it; the front
harness carries CAN 0, CAN 1, the front camera, Ethernet and USB-C, the rear one 12 V, 24 V and the rear camera. Nothing plugs into the drawers..
Emergency stop loop: 12 V -> button on the console (2 NC in series) -> relay of the radio receiver -> coils of the pre-charge and the contactor relay. Whatever
opens it takes the 48 V from the motors without software; the computer only reads the loop and may refuse to close it.
"""
import os
import sys

AMP = {6: 100, 8: 70, 10: 50, 12: 37, 14: 28, 16: 20, 18: 14, 20: 10, 22: 6, 24: 4, 26: 2.5, 28: 1.6}      # A, silicone 200 C, short, 30 K rise; half of it inside a bundle
MOHM = {6: 1.3, 8: 2.1, 10: 3.3, 12: 5.2, 14: 8.3, 16: 13.2, 18: 21, 20: 33, 22: 53, 24: 84, 26: 134, 28: 213}               # per metre of one wire
BL, BR = "battery bus L (WAGO, bowl L rear)", "battery bus R (WAGO, bowl R rear)"
ML, MR = "motor bus L (WAGO, bowl L front)", "motor bus R (WAGO, bowl R front)"
V12 = "12 V board (PTC fuses, bowl R)"
# from, to, AWG, parallel wires per pole, length m, connector, volt, amp continuous, amp peak (seconds), fuse
# AMASS XT catalogue pp.13-14, XT30(2+2) power contacts. No pulse rating credited.
# Confirm the exact mating pair and 14 AWG termination before release, see BRANCH.md.
MOTOR_PEAK_A = 20
W = [
    ("cells L", "BMS L", 10, 2, 0.15, "spot weld / M4 lug", 48, 30, 60, "BMS 60 A"),
    ("cells R", "BMS R", 10, 2, 0.15, "spot weld / M4 lug", 48, 30, 60, "BMS 60 A"),
    ("BMS L", "connector pack L", 10, 1, 0.15, "Anderson SBS50", 48, 27, 60, "MIDI 60 A 70 V in the pack"),
    ("BMS R", "connector pack R", 10, 1, 0.15, "Anderson SBS50", 48, 27, 60, "MIDI 60 A 70 V in the pack"),
    ("connector pack L", BL, 10, 1, 0.08, "ferrule, one way of the WAGO", 48, 27, 60, "pack L"),
    ("connector pack R", BR, 10, 1, 0.08, "ferrule, one way of the WAGO", 48, 27, 60, "pack R"),
    (BL, BR, 10, 1, 0.55, "ferrule, rear harness", 48, 27, 60, "packs"),
    (BL, "contactor SW60B", 10, 1, 0.35, "ferrule / M6 ring lug", 48, 40, 80, "packs"),
    ("contactor SW60B", ML, 10, 1, 0.30, "M6 ring lug / ferrule", 48, 40, 80, "packs"),
    (ML, MR, 10, 1, 0.55, "ferrule, front harness, plus and minus", 48, 20, 40, "packs"),
    ("minus L rear, R rear", "minus L front, R front", 10, 1, 0.56, "ferrule, under the hub", 48, 20, 40, "packs"),
    (BL, "pre-charge relay, 47 R 50 W, " + ML, 20, 1, 0.60, "ferrule / solder", 48, 0.1, 1.2, "resistor limits to 1.2 A"),
    (ML, "drive L (RS04)", 14, 1, 0.35, "XT30(2+2) of the actuator", 48, 12, MOTOR_PEAK_A, "actuator electronics"),
    (MR, "drive R (RS04)", 14, 1, 0.35, "XT30(2+2) of the actuator", 48, 12, MOTOR_PEAK_A, "actuator electronics"),
    (ML, "arm R (RS04), on the left plate", 14, 1, 0.45, "XT30(2+2) of the actuator", 48, 8, MOTOR_PEAK_A, "actuator electronics"),
    (MR, "arm F (RS04), on the right plate", 14, 1, 0.45, "XT30(2+2) of the actuator", 48, 8, MOTOR_PEAK_A, "actuator electronics"),
    (MR, "regen clamp, brake resistor 2.2 R 50 W, bus capacitor", 14, 1, 0.30, "ferrule / solder", 48, 1, 25, "clamp current limit"),
    (BR, "DC-DC 12 V (D42V110F12), DC-DC 24 V (D42V55F24)", 16, 1, 0.35, "solder", 48, 3.5, 5, "FHAC 15 A"),
    (BR, "console NL4MP 48 V", 14, 1, 0.80, "Neutrik NL4FX", 48, 8, 10, "FHAC 10 A"),
    (BR, "charge socket NL4MP, rear panel", 12, 1, 0.80, "Neutrik NL4FX", 53.3, 10, 10, "charger 10 A; BMS"),
    ("DC-DC 12 V", V12, 18, 1, 0.10, "solder", 12, 6, 9, "DC-DC 9 A"),
    (V12, "J401 DC jack, housing in bowl L", 18, 1, 0.75, "ferrule / 5.5 x 2.5", 12, 3, 5, "PTC 5 A"),
    (V12, "LiDAR", 22, 1, 1.10, "M12-A 12 pin", 12, 0.7, 1.5, "PTC 2 A"),
    (V12, "mast servo, through its adapter in the front bay", 20, 1, 0.80, "5264-3", 12, 0.5, 2.5, "PTC 3 A"),
    (V12, "light seams, head and tail lights (2 MOSFETs)", 20, 1, 0.80, "JST SM", 12, 2.4, 2.8, "PTC 3 A"),
    ("MOSFET of the light lines, bowl R", "light line R", 26, 1, 0.30, "insulated 2-pin feed and sliding flex, see LED_FLEX.md", 12, 0.37, 0.45, "6.8 R 3 W and latched 0.45 A limiter at driver"),
    ("MOSFET of the light lines, bowl R", "light line L, through the front harness", 26, 1, 0.95, "insulated 2-pin feed and sliding flex, see LED_FLEX.md", 12, 0.37, 0.45, "6.8 R 3 W and latched 0.45 A limiter at driver"),
    (V12, "emergency stop loop and relay coils", 24, 1, 1.00, "M3 ferrule", 12, 0.6, 1.2, "PTC 2 A"),
    ("DC-DC 24 V", "console NL4MP 24 V, router (bowl L), Ethernet switch", 20, 1, 0.80, "Neutrik NL4FX / 2 x 4 pin", 24, 2, 4, "DC-DC 4 A"),
    ("reg 5 V (D24V25F5), on 12 V in the housing", "cover fan, full speed, tachometer to board", 28, 1, 0.22, "4-pin detachable, common ground, PWM open", 5, 0.07, 0.15, "regulator 2.5 A"),
    ("reg 5 V (D24V25F5), on 12 V in the housing", "loudspeaker amplifier, radio receiver", 24, 1, 0.40, "solder", 5, 0.8, 1.5, "regulator 2.5 A"),
    ("amplifier", "two loudspeakers 8 R in parallel", 22, 1, 0.80, "JST SM", 5, 0.5, 1.0, "amplifier"),
    # data
    ("CAN 0 (USB2CAN in the housing)", "drive L, drive R", 26, 1, 0.75, "3.5 mm terminal, XT30(2+2); twisted, 120 R at both ends", 3.3, 0.05, 0.1, "-"),
    ("CAN 1 (USB2CAN in the housing)", "arm F, arm R, IMU on the deck", 26, 1, 0.85, "3.5 mm terminal, XT30(2+2), GH 1.25; twisted, 120 R at both ends", 3.3, 0.05, 0.1, "-"),
    ("CAN of the J401, 250 kbit/s", "BMS L, BMS R", 26, 1, 0.70, "JST GH; the pair passes the pack with the leads", 3.3, 0.05, 0.1, "-"),
    ("J401 USB 3, upper left", "camera F (front harness)", 24, 1, 0.60, "USB-A / USB-C, moulded cable", 5, 0.7, 0.9, "USB port"),
    ("J401 USB 3, lower left", "camera R (rear harness)", 24, 1, 0.60, "USB-A / USB-C, moulded cable", 5, 0.7, 0.9, "USB port"),
    ("J401 USB, upper and lower right", "2 x USB2CAN", 26, 1, 0.15, "USB-A / USB-C", 5, 0.1, 0.2, "USB port"),
    ("J401 USB-C", "console, recovery port", 28, 1, 0.70, "USB-C; USB 2 pairs only", 5, 0.1, 0.5, "USB port"),
    ("J401 40 pin header", "amplifier (I2S), coil driver, relays", 28, 1, 0.15, "2.54 mm header, sleeved", 3.3, 0.02, 0.05, "-"),
    ("J401 40 pin header", "servo adapter in the front bay (UART, 115 200 baud)", 26, 1, 0.75, "2.54 mm header; twisted with ground", 3.3, 0.02, 0.05, "-"),
    ("LiDAR, console RJ45", "Ethernet switch in the front bay", 26, 1, 0.50, "PicoBlade", 3.3, 0.05, 0.1, "-"),
    ("Ethernet switch", "router LAN 2 (front harness)", 26, 1, 0.70, "PicoBlade / RJ45", 3.3, 0.05, 0.1, "-"),
    ("router LAN 1", "J401 RJ45", 26, 1, 0.12, "patch cable", 3.3, 0.05, 0.1, "-"),
    ("router: LTE, 2 x WiFi", "antennas behind the rear belt panel", 28, 1, 0.45, "RG174 coax, SMA", 3.3, 0.05, 0.1, "-"),
]


def check():
    bad = []
    for a, b, g, n, L, con, U, i, ip, fuse in W:
        dv = 2 * i * MOHM[g] / n * L / 1000
        if b.startswith("light line "):
            # Include the 80 mm flex pair, contacts and feedthrough. Check
            # hot resistance at current limit as well as normal operation.
            hot = 1 + .00393 * (80 - 20)
            rf = .01724 * 2 * .080 / (.55 * .018)
            dv = max(i, ip) * ((2 * MOHM[g] * L / (1000*n) + rf) * hot + .10)
        if i > 0.8 * AMP[g] * n:
            bad.append((a, b, f"{i} A in {n} x AWG {g}"))
        if ip > 2.2 * AMP[g] * n:
            bad.append((a, b, f"peak {ip} A in {n} x AWG {g}"))
        if U >= 5 and dv > 0.03 * U:
            bad.append((a, b, f"drop {dv:.2f} V of {U}"))
    return bad


def main():
    H = ("from", "to", "AWG", "n", "m", "connector", "V", "A", "A peak", "fuse")
    if "--csv" in sys.argv:
        import csv
        out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "out", "wiring.csv")
        with open(out, "w", newline="") as f:
            csv.writer(f).writerows([H, *W])
    print(f"{H[0]:27s} {H[1]:58s} {'wire':8s} {'m':>4s} {'V':>5s} {'A':>5s} {'peak':>5s}  {'connector':52s} fuse")
    for a, b, g, n, L, con, U, i, ip, fuse in W:
        print(f"{a[:27]:27s} {b[:58]:58s} {n} x {g:<4d} {L:4.2f} {U:5.4g} {i:5.4g} {ip:5.4g}  {con[:52]:52s} {fuse}")
    bad = check()
    print(f"{len(W)} connections, {len(bad)} too small" + "".join(f"\n   {q}" for q in bad))
    return len(bad)


if __name__ == "__main__":
    sys.exit(1 if main() else 0)
