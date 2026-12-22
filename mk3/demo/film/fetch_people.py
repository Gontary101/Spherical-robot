"""Pedestrians and their walks (not in git): downloads exactly the files that the film was made with, checked by sha256, then builds assets/people.blend and assets/gaits.npz.
    $BPY fetch_people.py [--check]        BPY: Blender's python, see here.sh. 340 MB, licences in ASSETS.md. --check: only compare the addresses with the sums"""
import hashlib
import os
import subprocess
import sys
import urllib.error
import urllib.request

A = os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets")
AV = "rocketbox-avatars-glb/resolve/0df5f539f8a243eca03e3eff5ef0e0297059e381/engine", "rocketbox"
MO = "rocketbox-motions-glb/resolve/68ac3d12356eb5708b5ba0025d70bf364bcc060c/skeleton", "rocketbox/idle"
CM = "cmu-mocap-glb/resolve/acfbd6e18d3f928a83767fa677de1b390f52291d/skeleton", "cmu"
FILES = [
    (AV, "male-adult-07", "c86a9ca02de2c6ae44fc380be561ab64beae4c9ae4137f1f8129246534b8a4e6"),
    (AV, "female-adult-14", "2d06fe4b9e397bb63b503c34637aae7dc305816ed7028c20a2c607f0f1048a65"),
    (AV, "male-adult-12", "638d835aae7b027e0b72fd560765d18d13ea84879a377ae77dc93298017d94e0"),
    (AV, "female-adult-05", "face41e20c04cd0f2af8e03d73c8b7f1750ce2be70e99227729a2bf1d4cc69a4"),
    (AV, "male-adult-02", "46ade31f43d34e742119238b2969607b8e9a2e7b93335ab99c6a07010e157042"),
    (AV, "female-adult-09", "c0b05f6acae3023d492977a7a71b19b25ab01b37ceeda9348a0748daaca4cd1d"),
    (AV, "male-adult-08", "c013c80f26b54582869b8b3975e1fb10e7293010e203298eae375dae34613fb1"),
    (AV, "female-adult-13", "75d2ea26d4ae00de890fb0d88e7b1266998d546e260c7b4df7398ecb74bf302f"),
    (MO, "m-idle-look-around-02", "187f1822b4ae99023b5443fa0aa9246adcce1939552c35ae36447026aa7679af"),
    (MO, "f-idle-neutral-01", "09275219671dd78059c39774cbb3de831df99fc7b937642adec286dbdad0d364"),
    (MO, "m-idle-waiting-01", "7e8341defd3d650699cddb84beb021a6d19d1ad8865d4cd9d7ebd378728202b7"),
    (MO, "f-cell-phone-textmessage", "9c532a7ce1f016bcaeba5eea0f71871f9633766b62b9a2735fefd7687ab2297f"),
    (MO, "m-idle-neutral-01", "b395e3dfd08d51d84adb7eeab32a85c09d5071532f88c7674361ff567159bb0e"),
    (MO, "f-idle-look-around-01", "85ece2769636651dc9cccdb3fc3a7aacf81e1aaba06c2cbfd837a946aeb51259"),
    (MO, "m-gestic-listen-accept-01", "0d4ff617ea719ab8b26b5f75feda8889784fee51ade77474ec6d37bd69a55396"),
    (MO, "f-gestic-listen-accept-01", "8c1c92d1ccf7dc43dd78437df3136c8e08d8a0d8f39d2ac0b713e006686f878d"),
    (CM, "07_02-walk", "cd5e9f015644c9b571377417ea9cf57ebea2ec1f269c7393e660b991c2cf08f6"),
    (CM, "08_03-walk", "f8f4554538491db73421c4492ff045ba5e164141ca084946bc06af5100727ca7"),
    (CM, "12_02-walk", "e004b8dffee887659a2fa2e4f53e00759d7fe81c4b938661d87402d0ae3d447c"),
    (CM, "16_15-walk", "94554f29927bc8c06154c0a81cc67206068e4a7e704035fd1647e44595af70a4"),
]


class Stay(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *a): return None


def main():
    bad = 0
    for (at, to), name, sha in FILES:
        url, f = f"https://huggingface.co/datasets/codepawl/{at}/{name}/{name}{'_skeleton' if to == 'cmu' else ''}.glb", os.path.join(A, to, name + ".glb")
        if "--check" in sys.argv:
            for _ in range(3):                                  # large files: the server names the sum; small ones are fetched
                try: h = urllib.request.build_opener(Stay).open(urllib.request.Request(url, method="HEAD"), timeout=60).headers
                except urllib.error.HTTPError as e: h = e.headers
                got = (h.get("x-linked-etag") or "").strip('"') or (hashlib.sha256(urllib.request.urlopen(url, timeout=60).read()).hexdigest() if to == "cmu" else "")
                if got: break
            ok = got == sha; bad += not ok; print("ok " if ok else "BAD", name); continue
        if os.path.exists(f) and hashlib.sha256(open(f, "rb").read()).hexdigest() == sha: continue
        os.makedirs(os.path.dirname(f), exist_ok=True); print("fetching", name, flush=True); b = urllib.request.urlopen(url, timeout=600).read()
        if hashlib.sha256(b).hexdigest() != sha: sys.exit(f"{url}: not the file that the film was made with")
        open(f + ".part", "wb").write(b); os.replace(f + ".part", f)
    if "--check" in sys.argv: sys.exit(bad)
    P = os.path.join(os.path.dirname(os.path.abspath(__file__)), "people.py")
    if not os.path.exists(os.path.join(A, "people.blend")): subprocess.run([sys.executable, P, "build"], check=True)
    if not os.path.exists(os.path.join(A, "gaits.npz")): subprocess.run([sys.executable, P, "gaits"], check=True)


if __name__ == "__main__":
    main()
