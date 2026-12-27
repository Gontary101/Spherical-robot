"""Offline regression and visual spot checks for the D41 reader."""

import argparse
import hashlib
import json
import math
import shutil
import time
from pathlib import Path

from playwright.sync_api import sync_playwright


def check(ok, where):
    if not ok:
        raise AssertionError(where)


def sha(blob):
    return hashlib.sha256(blob).hexdigest()


def wait_for(page, expression):
    deadline = time.monotonic() + 25
    while time.monotonic() < deadline:
        if page.evaluate(expression):
            return
        page.wait_for_timeout(30)
    raise AssertionError(expression)


def open_reader(browser, raw, mobile=False, damaged=False):
    # No listening server, network or preview. Only this in-memory response exists.
    page = browser.new_page(
        viewport={"width": 390, "height": 844}
        if mobile
        else {"width": 1366, "height": 845},
        is_mobile=mobile,
        has_touch=mobile,
        offline=True,
    )
    page.set_default_timeout(25000)
    url = "http://localhost:8765/index.html"
    faults = []
    page.on("pageerror", lambda e: faults.append(repr(e)))
    page.on("request", lambda r: None if r.url == url else faults.append(r.url))
    page.route(url, lambda route: route.fulfill(body=raw, content_type="text/html"))
    page.goto(url)
    if damaged:
        wait_for(page, "()=>$('status').textContent.includes('Empreinte invalide')")
        check(
            not page.evaluate("!!document.documentElement.dataset.ready"),
            "tampered block accepted",
        )
    else:
        page.wait_for_selector("html[data-ready=true]")
    return page, faults


STATE = """() => {
    const m=read(s.t), [t,x,y]=m.pose;
    const screen=a=>[X(a[0]),Y(a[1])];
    const c=$('map').getContext('2d');
    const region=(p,r=14)=>{
        const u=Math.round(p[0]*s.px),v=Math.round(p[1]*s.px);
        const data=c.getImageData(u-r,v-r,2*r+1,2*r+1).data;
        const pixels={orange:0,gold:0,car:0,person:0,dog:0,red:0};
        const keys={'255,129,75':'orange','255,223,79':'gold','255,194,209':'car',
                    '165,220,255':'person','236,160,238':'dog','251,99,68':'red'};
        for(let i=0;i<data.length;i+=4){
           const key=keys[[data[i],data[i+1],data[i+2]].join()];
           if(key)pixels[key]++;
        }
        return pixels;
    };
    const robot=screen([x,y]), ball=screen(m.ball);
    return {t:s.t,w:s.w,h:s.h,zoom:s.zoom,scale:s.scale,k:s.sc,rate:s.rate,pose:m.pose,step:m.step.number,
            robot,ball,ballWorld:m.ball,door:m.door,hit:m.hit,actors:m.actors,run:s.run,plan:m.plan?.[0],
            actorPixels:m.actors.map(p=>p&&region(screen(p))),robotPixels:region(robot,19),ballPixels:region(ball,6),
            actorScreen:m.actors.map(p=>p&&screen(p)),mobile:innerWidth<=860,overflow:document.documentElement.scrollWidth-innerWidth,
            chart:Number($('seek').value),page:s.page,heading:$('currentName').textContent,
            labels:s.buttons.map(e=>e.index),timeline:$('clock').value,
            active:document.querySelector('#stepsList [aria-current=step] .id')?.textContent};
}"""


def state(page):
    v = page.evaluate(STATE)
    check(v["overflow"] == 0, ("overflow", v["overflow"], v["t"]))
    check(abs(v["chart"] - v["t"]) < 0.000001, "scrubber synchronization")
    check(abs(v["scale"]["pixels"] / v["scale"]["metres"] - v["k"]) < 1e-8, "map scale")
    check(v["step"] == int(v["active"]), "step indicator")
    return v


def check_point(v, p):
    check(0 < p[0] < v["w"] and 0 < p[1] < v["h"], ("offscreen", v["t"], p))


def exercise(browser, raw, src, shots, mobile):
    page, faults = open_reader(browser, raw, mobile)
    label = "mobile" if mobile else "desktop"
    stats = {"stepChecks": 0, "eventChecks": 0, "hits": []}

    def click(selector):
        item = page.locator(selector)
        item.tap() if mobile else item.click()

    def shot(name=""):
        if shots:
            page.screenshot(path=shots / (label + name + ".png"))

    first = state(page)
    check(
        first["t"] == 0 and not first["run"] and first["pose"] == src["frames"][0],
        "paused at first sample",
    )
    check(first["robotPixels"]["orange"] > 30, "start marker")
    check(len(first["labels"]) >= 6, "legible labels")
    check(
        page.evaluate(
            "() => frames.every(q => X(q[1])>=0 && X(q[1])<=s.w && Y(q[2])>=0 && Y(q[2])<=s.h)"
        ),
        "overview",
    )
    check(
        page.evaluate("samples.filter(z=>z===-1000).length") == 57600,
        "unobserved cells",
    )
    check(
        page.evaluate(
            "s.page==='steps' && document.querySelectorAll('#stepsList button').length===20"
        ),
        "milestones",
    )
    stats.update(
        bounds=[first["w"], first["h"]],
        pxPerMetre=first["k"],
        overviewTags=len(first["labels"]),
    )
    shot()
    for i, step in enumerate(src["steps"]):
        # Include genuine pointer interactions at the first and last targets.
        sel = f"#stepsList button:nth-child({i + 1})"
        if i in (0, 19):
            click(sel)
        else:
            page.eval_on_selector(sel, "e=>e.click()")
        v = state(page)
        check_point(v, v["robot"])
        check(v["t"] == step["t"] and v["step"] == i + 1, ("step", i + 1))
        check(v["zoom"] > 1.5 and v["robotPixels"]["orange"] > 20, ("marker", i + 1))
        dist = math.dist(v["pose"][1:3], step["target"][:2])
        check(abs(dist - step["off"]) < 0.014, ("target miss", i + 1, dist))
        stats["stepChecks"] += 1
        if i == 19:
            stats["returnOffsetMetresAtRecordedTime"] = round(dist, 5)
    click("#eventsTab")
    for i, event in enumerate(src["events"]):
        click(f"#eventsList button:nth-child({i + 1})")
        v = state(page)
        dt = (0.1, 0, 0.002, 0, 0.1, 0.002, 0.002)[i]
        check(abs(v["t"] - event["t"] - dt) < 1e-7, ("event", i, v["t"]))
        check_point(v, v["robot"])
        check(v["zoom"] > 1.25, ("scene magnification", i))
        if i in (0, 4, 5):
            j, key = {0: (8, "car"), 4: (10, "dog"), 5: (9, "red")}[i]
            check_point(v, v["actorScreen"][j])
            check(v["actorPixels"][j][key] > 0, ("missing actor", key))
            shot({0: "-street", 4: "-park", 5: "-market"}[i])
        if i == 1:
            check(
                any(a and a["person"] > 0 for a in v["actorPixels"][:8]),
                "pedestrians absent",
            )
        if i == 2:
            check(v["page"] == "ball" and v["rate"] == 0.1, "launch")
            check_point(v, v["ball"])
            click("#eventsTab")
        if i == 3:
            delta = page.evaluate("Math.abs(read(544).door[2]-read(542.7).door[2])")
            check(delta > 0.03, ("door motion", delta))
            stats["doorYawChangeRad"] = round(delta, 5)
        if i == 6:
            check(v["actors"][9] is None, "barrier still closed")
        stats["eventChecks"] += 1
    click("#ballTab")
    for i, episode in enumerate(src["rebounds"]):
        click(f"#hits button:nth-child({i + 2})")
        v = state(page)
        check_point(v, v["ball"])
        centre = page.evaluate(
            "i=>flight.find(q=>q[0]>d.rebounds[i].interval_s[0]).slice(1)", i
        )
        check(math.dist(centre, episode["centre_m"]) < 1e-10, ("sphere centre", i))
        check(
            v["hit"] == i and abs(v["t"] - episode["interval_s"][0]) < 1e-8,
            ("cue clock", i),
        )
        check(v["ballPixels"]["gold"] > 4, ("ball pixel", i))
        check(
            math.dist(v["ballWorld"], episode["centre_m"]) < 0.002,
            ("flight centre jump", i),
        )
        check(v["plan"] is not None and 0 <= v["t"] - v["plan"] <= 0.5, "planned path")
        stats["hits"].append(
            {
                "t": v["t"],
                "pixel": [round(k, 2) for k in v["ball"]],
                "z": round(v["ballWorld"][2], 6),
            }
        )
        if i == 0:
            shot("-ball")
    click("#replay")
    wait_for(page, "s.t>478.11")
    check(page.evaluate("s.run && s.rate===.1 && s.t<480.322"), "slow motion")
    click("#play")
    check(not page.evaluate("s.run"), "pause")
    click("#reset")
    click("#plus")
    check(state(page)["zoom"] > 1, "zoom")
    click("#follow")
    check(
        page.evaluate("s.follow && Math.abs(X(read(s.t).pose[1])-s.w/2)<.01"),
        "tracking",
    )
    click("#overview")
    click("#legend")
    click("#showAll")
    click("#showPlan")
    click("#showHeight")
    click("#showTags")
    check(not state(page)["labels"] and page.is_hidden("#futureKey"), "layer switches")
    click("#legend")
    click("#info")
    check(
        page.is_visible("#notes") and page.locator("#digests dd").count() == 6,
        "provenance",
    )
    click("#close")
    if not mobile:
        page.locator("#speed").select_option("32")
        click("#play")
        wait_for(page, "()=>s.run && s.t>1 && s.rate===32")
        click("#play")
        check(not state(page)["run"], "transport")
        page.locator("#seek").press("End")
        check(state(page)["t"] == 1370.4, "end")
        click("#prev")
        check(state(page)["t"] == 1370.3, "previous")
        page.locator("#seek").press("Home")
        click("#next")
        check(state(page)["t"] == 4, "next")
        box = page.locator("#seek").bounding_box()
        page.mouse.click(box["x"] + box["width"] / 2, box["y"] + 12)
        check(abs(state(page)["t"] - 685.2) < 3, "pointer scrub")
        page.mouse.move(110, 265)
        page.mouse.down()
        page.mouse.move(180, 305)
        page.mouse.up()
        check(abs(page.evaluate("s.cx") - 22) > 1, "pan")
    for w, h in (
        [(320, 666), (412, 920), (768, 1024)]
        if mobile
        else [(923, 666), (1280, 720), (1920, 1080)]
    ):
        page.set_viewport_size({"width": w, "height": h})
        page.evaluate("()=>{full();refresh()}")
        v = state(page)
        check_point(v, v["robot"])
        check(
            page.evaluate("()=>document.querySelectorAll('button').length>30"),
            "buttons",
        )
    check(not faults, faults)
    page.close()
    return stats


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("html", type=Path)
    cli.add_argument("compact", type=Path)
    cli.add_argument("--shots", type=Path)
    cli.add_argument("--chromium", default=shutil.which("chromium"))
    args = cli.parse_args()
    if args.shots:
        args.shots.mkdir(parents=True, exist_ok=True)
    raw = args.html.read_bytes()
    blob = (args.compact / "d41.json").read_bytes()
    check(
        sha(blob) == "701fd3d564d8cd9f25f4903ed9e69b296c9ddd3ed45882af45b146df977b3f9e",
        "fixture",
    )
    src = json.loads(blob)
    with sync_playwright() as pw:
        browser = pw.chromium.launch(
            executable_path=args.chromium,
            headless=True,
            args=[
                "--disable-background-networking",
                "--disable-component-update",
                "--disable-extensions",
                "--no-first-run",
                "--disable-dev-shm-usage",
                "--disable-gpu",
            ],
        )
        report = {
            "chromium": browser.version,
            "html_sha256": sha(raw),
            "transport": "in-memory local response, offline context",
        }
        for mobile in (False, True):
            report["mobile" if mobile else "desktop"] = exercise(
                browser, raw, src, args.shots, mobile
            )
        i = raw.index(b'const DATA=["') + len(b'const DATA=["') + 150
        bad = raw[:i] + (b"A" if raw[i] != 65 else b"B") + raw[i + 1 :]
        page, faults = open_reader(browser, bad, damaged=True)
        check(not faults, faults)
        report["corruptPayloadRejected"] = True
        page.close()
        browser.close()
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
