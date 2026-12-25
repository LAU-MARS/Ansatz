"""Exercise the offline RotarySession page with real Chrome and WASM."""

import argparse
import math
from pathlib import Path

PAGE = Path(__file__).resolve().parents[2] / "local-data/fusion360/lab/rotary.html"


def close(actual, expected):
    assert math.isclose(actual, expected, abs_tol=1e-7), (actual, expected)


def value(page, key):
    return float(page.locator("#"+key).get_attribute("data-value"))


def check(page, *, stopped="", active=None):
    assert page.locator("#error").is_hidden(), page.locator("#error").text_content()
    state = page.locator("#state")
    assert state.get_attribute("data-running") == "false"
    assert state.get_attribute("data-stop") == stopped, state.text_content()
    assert state.get_attribute("data-reached") == ("false" if stopped else "true")
    if not stopped:
        close(value(page, "applied"), value(page, "requested"))
    points = page.locator("#markers circle")
    pairs = page.locator("#pairs details")
    assert points.count() == pairs.count() == value(page, "contacts")
    if active is not None:
        assert bool(points.count()) == active
    for marker, pair in zip(points.all(), pairs.all()):
        assert marker.get_attribute("data-pair") == pair.get_attribute("data-pair")
        assert abs(float(pair.get_attribute("data-gap"))) < 1e-7
        x, y, z = map(float, marker.get_attribute("data-point").split(","))
        assert all(math.isfinite(t) for t in (x, y, z))


def run(path, screenshots):
    from playwright.sync_api import sync_playwright

    if screenshots:
        screenshots.mkdir(parents=True, exist_ok=True)
    errors = []
    with sync_playwright() as pw:
        browser = pw.chromium.launch(channel="chrome", headless=True,
                                     args=["--enable-unsafe-swiftshader"])
        page = browser.new_page(viewport={"width": 1380, "height": 886}, offline=True)
        page.on("pageerror", lambda error: errors.append(str(error)))
        page.on("console", lambda message: errors.append(message.text) if message.type == "error" else None)
        page.goto(path.resolve().as_uri())
        assert not errors, errors
        assert page.locator("#error").is_hidden(), page.locator("#error").text_content()
        canvas = page.locator("#viewport canvas")

        def click(key):
            page.locator("#"+key).click()

        def select(key):
            click(key)
            page.wait_for_selector("#"+key+"[aria-pressed=true]")
            check(page)

        def seek(deg, **state):
            page.locator("#target").fill(str(deg))
            check(page, **state)
            close(value(page, "requested"), deg)

        def capture(name):
            if screenshots:
                page.mouse.move(0, 0)
                page.screenshot(path=screenshots / ("rotary-"+name+".png"))

        # Cam, with and without an ideal seating return.
        select("cam")
        close(value(page, "output"), 0)
        initial = canvas.screenshot()
        click("front")
        page.mouse.move(0, 0)
        assert canvas.screenshot() != initial
        click("home")
        page.mouse.move(0, 0)
        assert canvas.screenshot() == initial
        click("annotations")
        assert page.locator("#markers").is_hidden()
        click("annotations")
        seek(90, active=True)
        close(value(page, "output"), math.sqrt(17**2-5**2)-12)
        x, y, z = map(float, page.locator("#markers circle").get_attribute("data-point").split(","))
        close(math.hypot(x-5, y), 14)
        close(math.hypot(x, y-value(page, "output")-12), 3)
        close(z, 0)
        capture("cam")
        seek(180, active=True)
        close(value(page, "output"), 10)
        capture("cam-maximum")
        seek(360, active=True)
        close(value(page, "output"), 0)
        click("preload")
        click("probe")
        check(page, active=False)
        close(value(page, "output"), 10)
        capture("free")
        click("preload")
        click("play")
        page.wait_for_function("Number(document.getElementById('applied').dataset.value)>8")
        click("play")
        check(page, active=True)
        print("cam passed", flush=True)

        # The free rotation when reversing depends on circular tooth thinning.
        select("gears")
        check(page, active=False)
        assert page.locator("#meshes tr").count() == 1
        seek(60, active=True)
        first = value(page, "output")
        close(first, -(60-math.degrees(.07/15))/2)
        seek(120, active=True)
        close(value(page, "output")-first, -30)
        capture("gears")
        click("inspect")
        capture("teeth")
        click("home")
        old = value(page, "output")
        click("back")
        check(page, active=False)
        close(value(page, "output"), old)
        close(value(page, "applied"), 119.9)
        seek(119, active=True)
        assert value(page, "output") > old
        assert page.locator('#events [data-kind="release"]').count() > 0
        print("gears passed", flush=True)

        # A reversing pawl may descend the ramp, then locks at a whole pitch.
        select("ratchet")
        seek(76, active=True)
        assert 0 < value(page, "output") < 4
        assert page.locator('#events [data-kind="drop"]').count() == 2
        click("reverse")
        page.wait_for_selector('#state[data-running="false"]')
        check(page, stopped="locked", active=True)
        close(value(page, "applied"), 60)
        close(value(page, "output"), 0)
        capture("ratchet")
        seek(-720, stopped="locked", active=True)
        close(value(page, "applied"), 60)
        click("step")
        check(page, active=True)
        close(value(page, "applied"), 60.1)
        print("ratchet passed", flush=True)

        # The two stages share a shaft. The output cam and wheel share another.
        select("reducer")
        seek(540, active=True)
        assert page.locator("#meshes tr").count() == 2
        close(value(page, "p2"), value(page, "p3"))
        close(value(page, "p4"), value(page, "p5"))
        for pair in ("1-2", "3-4", "5-6"):
            assert page.locator('#pairs [data-pair="'+pair+'"]').count() >= 1
        before = [value(page, "p"+str(i)) for i in range(1,7)]
        capture("reducer")
        click("separate")
        capture("layers")
        assert before == [value(page, "p"+str(i)) for i in range(1,7)]
        seek(900, active=True)
        close(value(page, "p2")-before[1], -180)
        close(value(page, "p4")-before[3], 60)
        seek(1080, active=True)
        assert 9.9 < value(page, "output") <= 10.0
        capture("maximum")
        click("travel")
        click("probe")
        check(page, stopped="joint_limit")
        close(value(page, "output"), 6)
        close(value(page, "requested"), 4320)
        last = value(page, "applied")
        assert 0 < last < 1080
        capture("limit")
        click("probe")
        check(page, stopped="joint_limit")
        close(value(page, "applied"), last)
        click("back")
        check(page)
        close(value(page, "applied"), last-.1)
        close(value(page, "output"), 6)
        seek(0, active=True)
        assert value(page, "output") < 6
        click("reset")
        for i in range(1, 30):
            page.locator("#target").fill(str(i*60))
            if page.locator("#state").get_attribute("data-stop") == "joint_limit":
                break
        check(page, stopped="joint_limit")
        close(value(page, "applied"), last)
        close(value(page, "output"), 6)
        click("travel")
        click("probe")
        check(page, active=True)
        close(value(page, "applied"), 4320)
        print("reducer passed", flush=True)

        for width, height in ((390,844), (320,664), (815,690), (1024,768)):
            page.set_viewport_size({"width": width, "height": height})
            for key in ("cam","gears","ratchet","reducer"):
                select(key)
                seek(76, active=True)
                assert page.evaluate("document.documentElement.scrollWidth <= innerWidth"), (key, width)
                assert page.evaluate("document.querySelector('aside').scrollWidth <= document.querySelector('aside').clientWidth"), (key, width)
                if width==390 and key=="reducer" and screenshots:
                    page.screenshot(path=screenshots/"rotary-mobile.png", full_page=True)
        browser.close()
    assert not errors, errors


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--page", type=Path, default=PAGE)
    parser.add_argument("--screenshots", type=Path)
    args = parser.parse_args()
    run(args.page, args.screenshots)
