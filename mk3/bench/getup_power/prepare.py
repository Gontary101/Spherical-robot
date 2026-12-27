"""Prepare the isolated recovery controller test from the guided b30959c tree."""
import argparse
import difflib
import hashlib
from pathlib import Path
import shutil


def expected(path, sha256):
    content = path.read_bytes()
    if hashlib.sha256(content).hexdigest() != sha256:
        raise ValueError(f"{path} differs from b30959c")
    return content.decode()


# Wheel peak torque, delay before braking, speed gain, pitch reference cap.
PROFILES = {
    "p64":  (64., ".20", "2.", "1."),
    "p64b": (64., ".10", "2.", "1."),
    "p60":  (60., ".10", "2.6", "1.20"),
}


def patch(src, profile):
    torque, delay, gain, cap = PROFILES[profile]
    original = expected(src / "bench/getup/braked.patch",
                        "865b3a1829f1033e25a042b82090b34e087c6fe5f56871beee27cee641d8eba4")
    original = original.replace("self.t - self.escape_t > .20 ", f"self.t - self.escape_t > {delay} ")
    original = original.replace("ref = W.clamp(2. * self.ve, -1., 1.)",
                                f"ref = W.clamp({gain} * self.ve, -{cap}, {cap})")
    before = expected(src / "autonomy/tools/c7/control/aloft.py",
                      "ead98cab8e500b3078a5ae8e410f8537ca9f09f6034660bd406e8a4ed6dc6d67")
    after = before.replace("PEAK, RATE = 100.0, 19.0", f"PEAK, RATE = {torque:.1f}, 19.0")
    return original + "".join(difflib.unified_diff(
        before.splitlines(True), after.splitlines(True), "a/control/aloft.py", "b/control/aloft.py"))


def prepare(src, dest, profile, reverse=False):
    """Keep the original simulator, scene and sensor preflight. Use an empty target."""
    body = patch(src, profile)
    pinned = {
        "audit.py": "013216367f33880a510df663dd5f736e4c01d44cdc99a5d8826fc0afc4580772",
        "take.py": "9220e35203b74c7c6f5abe336920722d3dd03c56d9e8a1ec3860fa114d7cbb8b",
        "snapshot.py": "e2ece4dbf256cfd2dfd9b8f824cde2c268adbad43527691fefb6151599aa3522",
    }
    for name, signature in pinned.items():
        expected(src / "bench/getup" / name, signature)
    if src == dest or src in dest.parents:
        raise ValueError("choose a new directory outside the guided source")
    dest.mkdir(parents=True, exist_ok=False)
    ignore = shutil.ignore_patterns("__pycache__", "*.pyc")
    bench = dest / "bench/getup"
    shutil.copytree(src / "bench/getup", bench, ignore=ignore)
    (bench / "braked.patch").write_text(body)
    if reverse:
        # Supplemental fixture. The different take.py digest enters the manifest.
        driver = bench / "take.py"
        harness = expected(driver, pinned["take.py"])
        harness = harness.replace('    x, y, yaw = cfg["at"]', '    x, y, yaw = cfg["at"]\n    yaw += math.pi')
        harness = harness.replace('        release_roll_deg=roll,',
                                  '        fixture_reversed=True,\n        release_roll_deg=roll,')
        driver.write_text(harness)
    shutil.copy2(src / "spec.py", dest / "spec.py")
    shutil.copytree(src / "sim", dest / "sim", ignore=ignore)
    for name in ("autonomy", "control", "cad"):
        (dest / name).symlink_to(src / name)
    demo = dest / "demo"
    demo.mkdir()
    for path in (src / "demo").iterdir():
        if path.name not in ("film", "__pycache__", "rec"):
            (demo / path.name).symlink_to(path)
    shutil.copytree(src / "demo/film", demo / "film",
                    ignore=shutil.ignore_patterns("__pycache__", "*.pyc", "assets", "out"))
    (demo / "film/assets").symlink_to(src / "demo/film/assets")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mk3", type=Path, help="mk3 directory of guided b30959c")
    parser.add_argument("dest", type=Path)
    parser.add_argument("--profile", choices=PROFILES, required=True)
    parser.add_argument("--reverse", action="store_true", help="supplemental 180 degree initial heading")
    opt = parser.parse_args()
    prepare(opt.mk3.resolve(), opt.dest.resolve(), opt.profile, opt.reverse)
