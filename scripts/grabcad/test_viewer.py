"""Check the offline GrabCAD replay after run.py and capture a desktop preview."""

import argparse
from pathlib import Path


LAB = Path(__file__).resolve().parents[2] / "local-data/grabcad/lab"


def scrub(page, ms):
    page.locator("#timeline").evaluate(
        "(slider, ms) => {slider.value = ms; slider.dispatchEvent(new Event('input'))}", ms
    )
    assert page.locator("#play").get_attribute("aria-pressed") == "false"


def check_layout(page):
    assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
    for selector in ("#cases", "#play", "#reset", "#speed", "#timeline"):
        assert page.locator(selector).evaluate(
            """element => {
                const r = element.getBoundingClientRect();
                return r.width > 0 && r.left >= 0 && r.right <= innerWidth && r.bottom <= innerHeight;
            }"""
        ), selector


def desktop(page, lab):
    check_layout(page)
    assert page.locator("#cases").input_value() == "right"
    steps = page.locator("#steps button")
    assert steps.count() == 6
    canvas = page.locator("#viewport canvas:not(#axes)")
    assembled = canvas.screenshot()

    # Several complete turns must survive interpolation across the ±π cut.
    scrub(page, 1720)
    turns = float(page.locator("#turns").inner_text())
    mm = float(page.locator("#travel").inner_text())
    assert turns > 3 and abs(mm - .7 * turns) < .01, (mm, turns)
    assert "约束驱动" in page.inner_text("#phase")
    partial = canvas.screenshot()
    assert partial != assembled
    for button in ("ghost", "focus"):
        page.click("#" + button)
        assert canvas.screenshot() != partial
        page.click("#" + button)
        assert canvas.screenshot() == partial
    page.click("#flip")
    assert canvas.screenshot() != partial
    page.click("#fit")
    assert canvas.screenshot() == partial
    scrub(page, 3900)
    assert "自由平移" in page.inner_text("#phase")
    assert float(page.inner_text("#travel")) > 5.11

    # Stop 60% through the cover extraction and orbit to expose the bearing.
    steps.nth(4).click()
    start = int(page.locator("#timeline").input_value())
    page.click("#next")
    end = int(page.locator("#timeline").input_value())
    page.click("#previous")
    assert int(page.locator("#timeline").input_value()) == start
    scrub(page, round(start + .6 * (end - start)))
    assert page.inner_text("#operation") == "拆下右端盖"
    assert "沉头螺钉 4" in page.inner_text("#evidence")
    assert page.inner_text("#travel") == "24.00"
    assert page.inner_text("#turns") == "0.00"
    rect = canvas.bounding_box()
    x, y = rect["x"] + rect["width"] / 2, rect["y"] + rect["height"] / 2
    page.mouse.move(x, y)
    page.mouse.down()
    page.mouse.move(x - 33, y + 4, steps=3)
    page.mouse.up()
    page.screenshot(path=lab / "preview.png")

    # Terminal playback, restart, and reverse at the assembled end.
    total = int(page.get_attribute("#timeline", "max"))
    scrub(page, total - 200)
    page.click("#play")
    page.wait_for_selector("#play[aria-pressed=false]")
    assert page.locator("#next").is_disabled()
    page.click("#play")
    page.wait_for_function("0 < timeline.valueAsNumber && timeline.valueAsNumber < 4000")
    page.click("#play")
    assert page.inner_text("#status") == "已暂停"
    page.click("#reset")
    assert canvas.screenshot() == assembled
    page.click("#reverse")
    page.wait_for_function("timeline.valueAsNumber < +timeline.max - 200")
    page.click("#play")
    assert page.inner_text("#operation") == "装入径向轴承"
    scrub(page, 200)
    page.click("#play")
    page.wait_for_selector("#play[aria-pressed=false]")
    assert page.locator("#timeline").input_value() == "0"
    assert canvas.screenshot() == assembled


def mobile(page):
    page.set_viewport_size({"width": 390, "height": 844})
    page.select_option("#cases", "left")
    check_layout(page)
    steps = page.locator("#steps button")
    assert steps.count() == 8
    assert page.inner_text("#operation") == "拆下内六角螺钉 1"
    page.select_option("#speed", "2")
    # Cross the boundary from front bearing to rear foot screws.
    steps.nth(5).click()
    boundary = int(page.locator("#timeline").input_value())
    scrub(page, boundary - 200)
    page.click("#play")
    page.wait_for_function("t => timeline.valueAsNumber > t", arg=boundary + 1200)
    page.click("#play")
    assert page.inner_text("#operation") == "拆下底脚螺钉 1"
    assert float(page.inner_text("#turns")) > 0
    page.click("#reset")
    page.click("#reverse")
    assert page.inner_text("#operation") == "装入底脚"
    page.select_option("#cases", "right")
    assert page.locator("#timeline").input_value() == "0"
    assert page.get_attribute("#reverse", "aria-pressed") == "false"
    assert steps.count() == 6


def run(lab, channel):
    from playwright.sync_api import sync_playwright

    errors = []
    with sync_playwright() as pw:
        browser = pw.chromium.launch(channel=channel, args=["--enable-unsafe-swiftshader"])
        page = browser.new_page(viewport={"width": 1280, "height": 800}, offline=True)
        page.set_default_timeout(12000)
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
        page.goto((lab / "index.html").resolve().as_uri())
        page.wait_for_selector("#viewport canvas:not(#axes)")
        desktop(page, lab)
        mobile(page)
        browser.close()
    assert not errors, errors
    print("GrabCAD replay passed:", lab / "preview.png")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--lab", type=Path, default=LAB)
    parser.add_argument("--channel", default="chrome")
    args = parser.parse_args()
    run(args.lab, args.channel)
