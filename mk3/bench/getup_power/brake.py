"""Build a private service-brake trial. The released driver remains unchanged."""
import argparse
from pathlib import Path

import prepare
import rolling


DRIVER = "1e826684bfd0550efb439bde3d59fab3b341f1526218e4638a8e930bae4d2af1"

# Keep the cruise and the 0.28 m/s² plateau. Only the two braking ramps change.
PROFILE = '''def profile(t):
    if t <= SLOW:
        up, du = ramp(t - BEGIN, SPEED / ACC)
        return ACC * up, ACC * du
    elapsed = t - SLOW
    left = max(0.0, STOP - t)
    if elapsed < RISE:
        return SPEED - BRAKE * elapsed**2 / (2 * RISE), -BRAKE * elapsed / RISE
    if left < RELEASE:
        return BRAKE * left**2 / (2 * RELEASE), -BRAKE * left / RELEASE
    return SPEED - BRAKE * (elapsed - RISE / 2), -BRAKE
'''


def build(src, masses, target):
    rolling.build(src, masses, target)
    folder = target / "bench/rolling"
    path = folder / "control/rolling_driver.py"
    source = prepare.expected(path, rolling.DRIVER)
    source = source.replace("STOP = SLOW + SPEED / BRAKE + 2.0",
                            "RISE, RELEASE = 0.50, 1.25\nSTOP = SLOW + SPEED / BRAKE + (RISE + RELEASE) / 2")
    left = source.index("def profile(t):")
    right = source.index("\n\nclass Driver:", left)
    path.write_text(source[:left] + PROFILE + source[right:])
    prepare.expected(path, DRIVER)
    prepare.expected(folder / "audit.py", rolling.AUDIT)
    prepare.expected(folder / "take.py", "0ecb94598d9e8fc73adceb4a446b99ea9891df06e7968222bf9f779aa038667a")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("mk3", type=Path)
    p.add_argument("masses", type=Path)
    p.add_argument("target", type=Path)
    args = p.parse_args()
    build(args.mk3.resolve(), args.masses.resolve(), args.target.resolve())
