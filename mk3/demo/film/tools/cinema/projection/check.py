"""Offline browser test for the movie player. A silent binary MP4 verifies actual frame stepping."""

import argparse
import hashlib
import json
import re
import shutil
import time
from pathlib import Path

from playwright.sync_api import sync_playwright


def require(q, why):
    if not q:
        raise AssertionError(why)


def sha(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def wait(page, expression, seconds=25):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if page.evaluate(expression):
            return
        page.wait_for_timeout(40)
    raise AssertionError(expression)


def sibling(route, mp4):
    # A virtual local origin only, no server or listening port.
    req = route.request
    size = mp4.stat().st_size
    range_header = req.headers.get("range", "")
    if not range_header:
        route.fulfill(path=mp4, content_type="video/mp4")
        return
    match = re.fullmatch(r"bytes=(\d+)-(\d*)", range_header)
    require(match, range_header)
    start = int(match[1])
    end = int(match[2]) if match[2] else size - 1
    if start >= size:
        route.fulfill(status=416, headers={"Content-Range": f"bytes */{size}"})
        return
    end = min(size - 1, end)
    headers = {
        "Accept-Ranges": "bytes",
        "Content-Range": f"bytes {start}-{end}/{size}",
        "Content-Length": str(end - start + 1),
    }
    if start == 0 and end + 1 == size:
        route.fulfill(status=206, path=mp4, content_type="video/mp4", headers=headers)
    else:
        with mp4.open("rb") as stream:
            stream.seek(start)
            route.fulfill(
                status=206,
                body=stream.read(end - start + 1),
                content_type="video/mp4",
                headers=headers,
            )


FRAME = """(counter)=>{
    let code=null;
    if(counter){
        const c=window.frameProbe??=document.createElement('canvas');
        if(c.width!==1920){c.width=1920;c.height=1;}
        const g=c.getContext('2d',{willReadFrequently:true});
        g.drawImage(video,0,800,1920,1,0,0,1920,1);
        const row=g.getImageData(0,0,1920,1).data;
        code=0;
        for(let i=0;i<12;i++)if(row[(240+128*i)*4]>128)code+=1<<i;
    }
    return {
        code, displayed:state.frame, presented:state.presented,
        pts:video.currentTime, shot:state.shot, chapter:state.chapter,
        title:$('name').textContent, note:$('note').textContent,
        cursor:+$('seek').value, overflow:document.documentElement.scrollWidth-innerWidth,
        active:rows.indexOf(document.querySelector('.shot[aria-current=true]'))
    };
}"""


def frame(page, n, counter):
    wait(
        page,
        "state.ready && video.readyState>=2 && !video.seeking && state.sought===null",
    )
    data = page.evaluate(FRAME, counter)
    require(data["displayed"] == data["cursor"] == n, data)
    require(
        data["shot"] == data["active"]
        and len(data["note"]) > 40
        and data["overflow"] == 0,
        data,
    )
    if counter:
        require(data["code"] == n, data)
    if data["presented"] != n:
        wait(page, f"state.presented==={n}", seconds=12)
        data = page.evaluate(FRAME, counter)
        require(data["presented"] == n, data)
    return data


def captions(page, end, mobile, real, click, shot):
    """Check all cue edges, controls and letterboxing, including landscape touch."""
    require(page.evaluate("selector.value==='' && strip.hidden"), "captions default off")
    entries = page.evaluate("film.captions")
    require(len(entries) == (9 if end==726 else 33), "caption count")
    q = entries[0]
    page.evaluate("n=>jump(n)", q["start"])
    frame(page, q["start"], not real)
    page.keyboard.press("s")
    require(page.text_content("#captions")==q["fr"] and page.is_visible("#captions"), "S French")
    page.keyboard.press("s")
    require(page.text_content("#captions")==q["en"], "S English")
    page.keyboard.press("s")
    require(page.is_hidden("#captions"), "S off")
    page.locator("#subtitle").select_option("fr")
    click("#back")
    frame(page, q["start"]-1, not real)
    require(not page.text_content("#captions"), "empty before cue")
    click("#forward")
    frame(page, q["start"], not real)
    require(page.text_content("#captions") == q["fr"], "frame step into cue")
    shot("captions")
    check = """() => {
      const area = x=>x.getBoundingClientRect();
      const bounds=area(strip), controls=area($('transport')), picture=area(video);
      const screen=area($('screen')), picker=area(selector);
      const issues=[];
      if(bounds.top < picture.bottom-.5 || bounds.bottom>controls.top+.5 ||
         screen.right>area(player).right+.5 || picker.width<28 || bounds.height<20)
        issues.push([picture.bottom,bounds.top,bounds.bottom,controls.top,screen.right,picker.width]);
      const prev=state.frame;
      for (const q of film.captions){
        for (const n of [q.start-1,q.start,q.end-1,q.end]){
          display(n);
          const expected=n>=q.start&&n<q.end?q[selector.value]:'';
          const r=document.createRange(); r.selectNodeContents(strip);
          const box=r.getBoundingClientRect();
          if(strip.textContent!==expected || strip.hidden ||
             (expected && (box.left<bounds.left || box.right>bounds.right ||
              box.bottom>bounds.bottom+.5 || box.top<bounds.top-.5)) ||
             Math.abs(area(strip).height-bounds.height)>.5)
            issues.push([n,strip.textContent,box.left,box.top,box.right,box.bottom]);
        }
      }
      display(prev);
      return issues;
    }"""
    layouts = []
    view = page.viewport_size

    def inspect():
        for lang in ("fr", "en"):
            page.locator("#subtitle").select_option(lang)
            faults = page.evaluate(check)
            require(not faults, (lang, page.viewport_size, faults[:3]))
        layouts.append([*page.viewport_size.values(), page.evaluate("full()")])

    inspect()
    click("#screen")
    wait(page, "full()")
    inspect()
    shot("captions-full")
    if mobile:
        page.set_viewport_size({"width":844,"height":390})
        inspect()
        page.set_viewport_size(view)
    click("#screen")
    wait(page, "!full()")
    for w,h in ([(320,666),(360,740),(412,920),(768,1024)] if mobile else
                [(881,700),(1024,720),(1100,800),(1920,1080)]):
        page.set_viewport_size({"width":w,"height":h})
        inspect()
    page.set_viewport_size(view)
    target=entries[-2]
    page.evaluate("n=>jump(n)",target["start"])
    frame(page,target["start"],not real)
    require(page.text_content("#captions")==target["en"],"late English cue")
    page.locator("#subtitle").select_option("")
    require(page.is_hidden("#captions") and not page.text_content("#captions"), "captions off")
    page.evaluate("jump(0)")
    frame(page,0,not real)
    return {"captions":len(entries), "layouts":layouts}


def visit(browser, html, mp4, mobile, real, captures, short, muted_start=False):
    tag = "mobile" if mobile else "desktop"
    page = browser.new_page(
        viewport={"width": 390, "height": 844}
        if mobile
        else {"width": 1366, "height": 845},
        is_mobile=mobile,
        has_touch=mobile,
        offline=True,
        accept_downloads=True,
    )
    page.set_default_timeout(90000)
    url = "http://localhost:8765/index.html"
    faults = []
    requests = []
    page.on("pageerror", lambda exc: faults.append(str(exc)))
    page.on("request", lambda r: requests.append(r.url))
    page.route(url, lambda r: r.fulfill(path=html, content_type="text/html"))
    manual = mobile or real
    page.route(
        "**/*.mp4", lambda r: r.fulfill(status=404) if manual else sibling(r, mp4)
    )
    page.goto(url, wait_until="domcontentloaded", timeout=120000)

    def shot(name):
        if captures:
            page.screenshot(path=captures / (tag + "-" + name + ".png"))

    def click(selector):
        item = page.locator(selector)
        item.tap() if mobile else item.click()

    timeline = page.evaluate("""()=>({
     frames:film.frames, fps:film.fps, file:film.filename, draft:film.draft,
     chapters:film.chapters,
     shots:cuts.map(({id,start,length,chapter,title,sheet})=>({id,start,length,chapter,title,hasThumb:!!sheet}))
    })""")
    shots = timeline["shots"]
    end = timeline["frames"] - 1
    require(end in (726, 3042) and timeline["fps"] == 24, "programme")
    require(len(shots) == (8 if end == 726 else 22), "plan total")
    require(len(timeline["chapters"]) == (2 if end == 726 else 7), "chapter total")
    require(
        [c["start"] for c in timeline["chapters"]]
        == [0, 607, 727, 1459, 1843, 2275, 2534][: len(timeline["chapters"])],
        "chapter markers",
    )
    require(page.locator(".shot").count() == len(shots), "shot buttons")
    if not timeline["draft"]:
        require(all(p["hasThumb"] for p in shots), "absent contact sheet")
    require(
        page.evaluate(
            "rows.every((r,i)=>!cuts[i].sheet||r.firstChild.style.backgroundImage.startsWith('url('))"
        ),
        "thumbnails",
    )
    if manual:
        wait(page, "$('message').textContent.startsWith('Placez ')")
        require(
            page.is_visible("#cover") and page.is_hidden("#download"),
            "missing-file guide",
        )
        shot("missing")
        if not real:
            page.set_input_files(
                "#source",
                {
                    "name": "bad.mp4",
                    "mimeType": "video/mp4",
                    "buffer": b"Invalid fixture",
                },
            )
            wait(page, "$('message').textContent.includes('illisible')")
        with page.expect_file_chooser() as picker:
            click("#choose")
        picker.value.set_files(mp4, timeout=90000)
    wait(page, "state.ready && video.readyState>=2", seconds=75)
    require(page.is_hidden("#cover") and page.is_visible("#download"), "load movie")
    require(
        page.locator("#download").get_attribute("download") == timeline["file"],
        "MP4 name",
    )
    require(
        page.evaluate(
            "video.videoWidth===1920 && video.videoHeight===1080 && video.paused"
        ),
        "dimensions",
    )
    controls = []
    shot("opening")
    opening_check = None
    if muted_start:
        click("#mute")
        require(page.evaluate("video.muted && video.paused"), "muted before opening")
        target = "#start .watch" if page.locator("#start .watch").count() else "#start"
        click(target)
        wait(
            page,
            "!video.paused && video.muted && state.presented>=20 && state.frame>=20 && $('busy').hidden",
        )
        opening_check = page.evaluate("""() => {
            const b=video.getBoundingClientRect();
            const top=[];
            for(const x of [.03,.25,.5,.75,.97])for(const y of [.03,.25,.5,.75,.97]){
                top.push(document.elementFromPoint(b.x+b.width*x,b.y+b.height*y)===video);
            }
            return {presented:state.presented,ui:state.frame,seconds:video.currentTime,
                unobstructed:top.filter(Boolean).length,muted:video.muted,
                playing:!video.paused,controlsBelow:$('transport').getBoundingClientRect().top>=b.bottom-.5,
                posterHidden:$('start').hidden&&$('cover').hidden&&$('busy').hidden};
        }""")
        require(
            opening_check["unobstructed"] == 25
            and all(
                opening_check[k]
                for k in ("playing", "muted", "posterHidden", "controlsBelow")
            ),
            opening_check,
        )
        shot("playing")
        click("#play")
        wait(page, "video.paused")
        require(
            page.is_hidden("#start") and page.is_hidden("#cover"),
            "poster reappeared at pause",
        )
        controls.append("muted start and unobstructed picture")
        if not real:
            click("#mute")
    checked = []
    for i, plan in enumerate(shots):
        # Each boundary is checked while paused. No audio samples are extracted.
        for n in [plan["start"], plan["start"] + plan["length"] - 1]:
            if n == plan["start"]:
                page.eval_on_selector(f'.shot[data-sequence="{i}"]', "e=>e.click()")
            else:
                page.evaluate("n=>jump(n)", n)
            data = frame(page, n, not real)
            require(
                data["shot"] == i
                and data["chapter"] == plan["chapter"]
                and data["title"] == plan["title"],
                (n, data),
            )
            checked.append(n)
            if n == plan["start"] and i in (1, 7, 15):
                shot(plan["id"])
    controls.append("all cut boundaries")
    for j, c in enumerate(timeline["chapters"]):
        page.locator("#chapters").select_option(str(j))
        frame(page, c["start"], not real)
    controls.append("chapter menu")
    page.evaluate("jump(71)")
    frame(page, 71, not real)
    click("#forward")
    frame(page, 72, not real)
    click("#back")
    frame(page, 71, not real)
    controls.append("frame buttons")
    page.keyboard.press("ArrowRight")
    frame(page, 72, not real)
    page.keyboard.press("Shift+ArrowRight")
    frame(page, 288, not real)
    page.keyboard.press("End")
    frame(page, end, not real)
    page.keyboard.press("Home")
    frame(page, 0, not real)
    controls.append("keyboard")
    click("#clock")
    require(page.evaluate("state.number && $('now').value==='Image 1'"), "counter")
    click("#clock")
    click("#shelf")
    require(page.is_hidden("#summary") and page.is_hidden("aside"), "hide panel")
    click("#shelf")
    require(page.is_visible("#summary") and page.is_visible("aside"), "show panel")
    controls.append("notes")
    click("#screen")
    wait(page, "full()")
    click("#screen")
    wait(page, "!full()")
    controls.append("full screen switch")
    caption_report = captions(page, end, mobile, real, click, shot)
    controls.append("FR / EN / off, each caption edge, full screen")
    click("#about")
    page.wait_for_selector("#modal[open]")
    click("summary")
    require(
        page.is_visible("#credits") and "Rocketbox" in page.text_content("#credits"),
        "information",
    )
    click("#close")
    if not real:
        click("#mute")
        require(page.evaluate("video.muted"), "mute")
        for value in ("0.5", "1.5"):
            start = page.evaluate("state.frame")
            page.locator("#rate").select_option(value)
            click("#play")
            wait(
                page,
                f"!video.paused && video.playbackRate==={value} && state.frame>{start}+1",
            )
            click("#play")
            wait(page, "video.paused")
        controls.append("muted playback at half and 1.5 speed")
        require(page.evaluate("$('download').href===video.src"), "MP4 target")
        controls.append("MP4 link targets current source")
        if not short:
            # Browser downloads of the synthetic local origin are outside
            # Playwright's intercepted media requests in offline mode.
            # Exercise byte-for-byte copying with a local Blob on both layouts.
            if not manual:
                page.set_input_files("#source", mp4, timeout=90000)
                wait(page, "state.ready && !!state.url && video.readyState>=2")
            with page.expect_download() as grab:
                click("#download")
            saved = grab.value
            require(
                saved.suggested_filename == timeline["file"]
                and sha(saved.path()) == sha(mp4),
                "download bytes",
            )
            saved.delete()
            controls.append("download SHA-256")
    for w, h in (
        [(320, 666), (412, 920), (768, 1024)]
        if mobile
        else [(923, 666), (1280, 720), (1920, 1080)]
    ):
        page.set_viewport_size({"width": w, "height": h})
        require(
            page.evaluate("document.documentElement.scrollWidth<=innerWidth"),
            ("overflow", w, h),
        )
    require(not faults, faults)
    require(
        all(
            x in (url, url.replace("index.html", timeline["file"]))
            or x.startswith("blob:")
            for x in requests
        ),
        "external resource",
    )
    page.close()
    return {
        "viewport": tag,
        "manual": manual,
        "subtitleCheck":caption_report,
        "checked": checked,
        "controls": controls,
        "missing": [p["id"] for p in shots if not p["hasThumb"]],
        "openingProbe": opening_check,
        "sampleSource": "mediaTime" if real else "mediaTime and decoded binary strip",
    }


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("html", type=Path)
    cli.add_argument("video", type=Path)
    cli.add_argument("--shots", type=Path)
    cli.add_argument(
        "--real",
        action="store_true",
        help="local file only, paused, no download or binary strip",
    )
    cli.add_argument(
        "--muted-start",
        action="store_true",
        help="exercise the opening button with double muting",
    )
    cli.add_argument("--quick", action="store_true", help="skip download verification")
    cli.add_argument("--chromium", default=shutil.which("chromium"))
    args = cli.parse_args()
    if args.shots:
        args.shots.mkdir(parents=True, exist_ok=True)
    report = {
        "html": sha(args.html),
        "movie": sha(args.video),
        "synthetic": not args.real,
    }
    with sync_playwright() as pw:
        browser = pw.chromium.launch(
            executable_path=args.chromium,
            headless=True,
            args=[
                "--no-first-run",
                "--disable-background-networking",
                "--disable-component-update",
                "--disable-extensions",
                "--disable-dev-shm-usage",
                "--disable-gpu",
                "--mute-audio",
            ],
        )
        report["browser"] = browser.version
        for mobile in [False, True]:
            result = visit(
                browser,
                args.html,
                args.video,
                mobile,
                args.real,
                args.shots,
                args.quick,
                args.muted_start,
            )
            report[result["viewport"]] = result
        browser.close()
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
