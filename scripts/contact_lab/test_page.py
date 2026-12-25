"""Drive the bundled ContactSession fixtures offline and check the displayed poses."""

import argparse
import math
from pathlib import Path

PAGE = Path(__file__).resolve().parents[2] / "local-data/fusion360/lab/contact.html"


def check(page, driver, follower, second, pairs, *, blocked=False):
    assert page.locator("#error").is_hidden(), page.locator("#error").text_content()
    state = page.locator("#state")
    assert state.get_attribute("data-running") == "false"
    assert state.get_attribute("data-stop") == ("blocked" if blocked else "")
    assert state.get_attribute("data-reached") == ("false" if blocked else "true")
    wedge = page.locator("#wedge").get_attribute("aria-pressed") == "true"
    expected = dict(driver=driver, applied=driver, follower=follower,
                    followerDelta=follower if wedge else follower-4,
                    stopper=5 if wedge else 11, contacts=len(pairs))
    if second is not None:
        expected.update(followerB=second, followerBDelta=second-7)
    else:
        assert page.locator("#followerB").count() == 0
    for key, target in expected.items():
        value = float(page.locator("#"+key).get_attribute("data-value"))
        assert math.isclose(value, target, abs_tol=1e-7), (key, value, target)
    for selector in ("#markers", "#pairs"):
        nodes = page.locator(selector+" [data-pair]")
        assert {n.get_attribute("data-pair") for n in nodes.all()} == pairs
        assert all(n.is_visible() for n in nodes.all())
    centers = {2: driver, 3: follower, 4: 11, 5: second}
    for dot in page.locator("#markers circle").all():
        a, b = map(int, dot.get_attribute("data-pair").split("-"))
        x, y, z = map(float, dot.get_attribute("data-point").split(","))
        assert abs(y) <= 1
        if wedge:
            if a == 2:
                assert math.isclose(x, 5, abs_tol=1e-7)
                assert math.isclose(z, follower-1, abs_tol=1e-7)
                assert math.isclose(x+z, driver+2, abs_tol=1e-7)
            else:
                assert abs(x-6) <= 1 and math.isclose(z, 4, abs_tol=1e-7)
        else:
            assert math.isclose(x, (centers[a]+centers[b])/2, abs_tol=1e-7)
            assert abs(z) <= 1


def scene(page, key, screenshots):
    page.locator("#"+key).click()
    page.wait_for_selector("#"+key+"[aria-pressed=true]")
    chain = key == "chain"
    start = 7 if chain else None
    finish = 9 if chain else None
    stop = 7 if key == "push" else 5
    origin = 0 if key == "wedge" else 4
    parked = origin+stop-2
    rest = {"3-5", "4-5"} if chain else {"3-4"}
    check(page, 0, origin, start, set())
    if screenshots:
        page.screenshot(path=screenshots / f"contact-{key}.png")
    slider = page.locator("#target")
    slider.fill("1")
    check(page, 1, origin, start, set())
    slider.fill("2")
    check(page, 2, origin, start, {"2-3"})
    slider.fill("4")
    check(page, 4, origin+2, 8 if chain else None, {"2-3", "3-5"} if chain else {"2-3"})
    page.locator("#reset").click()
    check(page, 0, origin, start, set())

    # A single large request and incremental playback must find the same stop.
    for action in ("probe", "play"):
        page.locator("#"+action).click()
        page.wait_for_selector('#state[data-running="false"]')
        check(page, stop, parked, finish, rest | {"2-3"}, blocked=True)
        changes = page.locator('#events [data-kind="engage"]')
        assert sorted(round(float(row.get_attribute("data-at")), 6) for row in changes.all()) == (
            [2, 3, 5] if chain else [2, stop])
        blocking = page.locator('#pairs [data-blocking="true"]')
        assert blocking.get_attribute("data-pair") == ("4-5" if chain else "3-4")
        if action == "probe":
            assert float(page.locator("#requested").get_attribute("data-value")) == 10
            if screenshots:
                page.screenshot(path=screenshots / f"contact-{key}-blocked.png")
            page.locator("#reverse").click()
            page.wait_for_selector('#state[data-running="false"]')
            check(page, 0, parked, finish, rest)
            release = page.locator('#events [data-kind="release"]')
            assert math.isclose(float(release.get_attribute("data-at")), stop, abs_tol=1e-7)
            if screenshots:
                page.screenshot(path=screenshots / f"contact-{key}-released.png")
            slider.fill("4")
            check(page, 4, parked, finish, rest)
            page.locator("#reset").click()
            check(page, 0, origin, start, set())
    print(key, "passed", flush=True)


def run(path, screenshots):
    from playwright.sync_api import sync_playwright

    if screenshots:
        screenshots.mkdir(parents=True, exist_ok=True)
    errors = []
    with sync_playwright() as pw:
        browser = pw.chromium.launch(channel="chrome", headless=True,
                                     args=["--enable-unsafe-swiftshader"])
        page = browser.new_page(viewport={"width": 1320, "height": 820}, offline=True)
        page.on("pageerror", lambda error: errors.append(str(error)))
        page.on("console", lambda msg: errors.append(msg.text) if msg.type == "error" else None)
        page.goto(path.resolve().as_uri())
        assert not errors, errors
        canvas = page.locator("#viewport canvas")
        initial = canvas.screenshot()
        page.locator("#front").click()
        page.mouse.move(0, 0)
        assert canvas.screenshot() != initial
        page.locator("#home").click()
        page.mouse.move(0, 0)
        assert canvas.screenshot() == initial
        page.locator("#annotations").click()
        assert page.locator("#labels").is_hidden()
        page.locator("#annotations").click()
        for key in ("push", "chain", "wedge"):
            scene(page, key, screenshots)
        for width, height in ((390, 844), (320, 664)):
            page.set_viewport_size({"width": width, "height": height})
            for key in ("push", "chain", "wedge"):
                page.locator("#"+key).click()
                page.wait_for_selector("#"+key+"[aria-pressed=true]")
                page.locator("#probe").click()
                assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
                tools = page.locator(".tools").bounding_box()
                for label in page.locator("#labels div").all():
                    box = label.bounding_box()
                    assert box["y"] >= tools["y"]+tools["height"], (key, width, box)
                    assert box["x"] >= 0 and box["x"]+box["width"] <= width
            if screenshots and width == 390:
                page.screenshot(path=screenshots / "contact-mobile.png", full_page=True)
        browser.close()
    assert not errors, errors


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--page", type=Path, default=PAGE)
    parser.add_argument("--screenshots", type=Path)
    args = parser.parse_args()
    run(args.page, args.screenshots)
