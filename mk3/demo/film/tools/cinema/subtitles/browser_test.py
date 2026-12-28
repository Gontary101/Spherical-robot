"""Measure native WebVTT subtitle bounds over a silent black test pattern."""

import argparse
import base64
import io
import json
import shutil
import subprocess
import tempfile
from pathlib import Path

from PIL import Image
from playwright.sync_api import sync_playwright

from subtitles import ROOT, require


def uri(path, kind):
    return "data:" + kind + ";base64," + base64.b64encode(path.read_bytes()).decode()


def check(browser, root, lang, w, h, vid):
    page = browser.new_page(viewport={"width": w, "height": h})
    page.route("**/*", lambda route: route.abort())
    tr = uri(root / f"{ROOT}.{lang}.vtt", "text/vtt")
    page.set_content(f"""<style>body{{margin:0;background:#000}}video{{display:block;width:100vw;height:100vh}}</style>
    <video id="v" preload="auto" muted src="{vid}">
    <track kind="subtitles" srclang="{lang}" default src="{tr}"></video>""")
    page.evaluate("v.textTracks[0].mode='showing'")
    page.wait_for_function(
        "v.readyState>=2 && v.textTracks[0].cues?.length===33", timeout=6000
    )
    cues = page.evaluate(
        "Array.from(v.textTracks[0].cues,c=>[c.startTime,c.endTime,c.line,c.position,c.text])"
    )
    boxes = []
    for i, (start, end, line, pos, text) in enumerate(cues):
        require(line == 5, "top placement lost")
        page.evaluate(
            """async ([t,n])=>{
            await new Promise(resolve=>{v.onseeked=resolve;v.currentTime=t})
            await new Promise(resolve=>requestAnimationFrame(()=>requestAnimationFrame(resolve)))
            if(v.textTracks[0].activeCues[0]?.id!==String(n))throw Error("wrong cue")
            }""",
            [(start + end) / 2, i + 1],
        )
        im = Image.open(io.BytesIO(page.screenshot())).convert("L")
        rect = im.point(lambda p: 255 if p > 120 else 0).getbbox()
        require(rect is not None, f"no subtitle {lang} {w} {i}")
        l, t, r, b = rect
        require(
            0 < l < r < w and 0 < t < b < h * 0.25,
            f"outside top quarter {lang} {w} {i} {rect}",
        )
        require((pos == 74) == (i in (30, 31)), "market positioning")
        if pos == 74:
            require(l > w / 2, f"market guide {l}/{w}")
        boxes.append([l, t, r, b])
    page.close()
    return {
        "size": [w, h],
        "language": lang,
        "native_cues": len(cues),
        "rectangles": boxes,
        "max_bottom_frac": max(q[3] for q in boxes) / h,
        "min_edge_px": min(min(q[0], w - q[2]) for q in boxes),
    }


def run(root):
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "blank.mp4"
        subprocess.run(
            [
                "ffmpeg",
                "-v",
                "error",
                "-nostdin",
                "-filter_threads",
                "1",
                "-f",
                "lavfi",
                "-i",
                "color=black:s=384x216:r=1:d=127",
                "-an",
                "-c:v",
                "libx264",
                "-preset",
                "ultrafast",
                "-threads",
                "1",
                str(path),
            ],
            check=True,
        )
        vid = uri(path, "video/mp4")
    with sync_playwright() as pw:
        browser = pw.chromium.launch(
            executable_path=shutil.which("chromium"),
            headless=True,
            args=[
                "--no-sandbox",
                "--disable-dev-shm-usage",
                "--disable-background-networking",
                "--disable-gpu",
                "--renderer-process-limit=1",
                "--no-first-run",
                "--disable-component-update",
                "--disable-sync",
            ],
        )
        try:
            stats = [
                check(browser, root, lang, w, h, vid)
                for w, h in ((384, 216), (1280, 720))
                for lang in ("fr", "en")
            ]
            return {"chromium": browser.version, "checks": stats}
        finally:
            browser.close()


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder", type=Path)
    print(json.dumps(run(cli.parse_args().folder), indent=2))
