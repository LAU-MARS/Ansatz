"""Exercise the offline WASM clamp, both drives, welded bodies and stops.

Run manually after helical_lab.py. Gallery data are not needed by CI.
"""
import argparse
import math
from pathlib import Path

from helical_lab import OUT


# Frozen distance between the two Gallery jaw planes at zero slide, in mm.
ZERO_GAP = .20254394548831822


def check(page, mm, *, stopped=False, contact=False):
    assert page.locator("#proof").inner_text() == "几何通过"
    assert page.locator("#dof").inner_text() == "1 / 0"
    state = "接触截停" if contact else "已触及限位" if stopped else "已收敛"
    assert page.locator("#state").inner_text() == state, page.locator("#request").inner_text()
    measured = float(page.locator("#distance").inner_text())
    turns = float(page.locator("#turns").input_value())
    position = float(page.locator("#angle").inner_text())
    assert abs(measured-mm) < .00051, measured
    assert abs(turns*1.5-mm) < 1e-6, turns
    assert abs(position-240*mm) < .0051, position
    gap = float(page.locator("#gap").inner_text().split()[0])
    assert abs(gap-mm-ZERO_GAP) < .00051, gap
    thickness = int(page.locator("#thickness").input_value())
    if thickness:
        clearance = float(page.locator("#clearance").inner_text().split()[0])
        assert clearance >= 0 and abs(gap - thickness - clearance) < .00051
        assert page.locator("#contactState").inner_text() == ("压头接触工件" if contact else "压头间隙")
    else:
        assert page.locator("#contactState").inner_text() == "无工件"
        assert page.locator("#clearance").inner_text() == "—"
    if contact:
        assert thickness and gap == thickness and clearance == 0
        assert page.locator("#play").get_attribute("aria-pressed") == "false"
        assert page.locator("#opening").text_content() == "接触截停"
        assert "压头接触工件" in page.locator("#request").inner_text()


def check_clamping(page, folder):
    # The first contact is inside both joint limits. The two drive channels
    # must share the same accepted pose on repeated attempts and reversal.
    assert page.locator("#thickness").input_value() == "12"
    page.locator("#clamp").click()
    page.wait_for_selector("#play[aria-pressed=false]")
    check(page, 12-ZERO_GAP, contact=True)
    assert page.locator("#contactPoint").is_visible()
    page.screenshot(path=folder / "helical-contact.png")
    page.locator("#closeup").click()
    assert page.locator("#closeup").get_attribute("aria-pressed") == "true"
    page.screenshot(path=folder / "helical-closeup.png")
    page.locator("#home").click()
    page.locator("#reset").click()
    check(page, 12-ZERO_GAP, contact=True)
    assert "请求 0 mm，停在 11.797 mm" in page.locator("#request").inner_text()
    page.locator("#rotation").fill("1")
    check(page, 12-ZERO_GAP, contact=True)
    assert "请求 1 圈" in page.locator("#request").inner_text()
    page.locator("#plus").click()
    page.wait_for_selector("#play[aria-pressed=false]")
    check(page, 12-ZERO_GAP+1.5)
    page.locator("#release").click()
    check(page, 12-ZERO_GAP+7.5)
    # From the far limit jump directly to zero, then swap a thicker part
    # into a closed clamp. Insertion must make room before enabling it.
    page.locator("#thickness").select_option("6")
    page.locator("#probe").click()
    check(page, 51.8, stopped=True)
    page.locator("#slide").fill("0")
    check(page, 6-ZERO_GAP, contact=True)
    page.locator("#thickness").select_option("16")
    check(page, 18.375)
    page.locator("#turns").fill("-1")
    page.locator("#turns").press("Enter")
    check(page, 16-ZERO_GAP, contact=True)
    assert "请求 -1 圈" in page.locator("#request").inner_text()
    page.locator("#release").click()
    check(page, 16-ZERO_GAP+6)
    page.locator("#thickness").select_option("0")


def run(folder):
    from playwright.sync_api import sync_playwright

    errors = []
    with sync_playwright() as pw:
        browser = pw.chromium.launch(channel="chrome", headless=True, args=["--enable-unsafe-swiftshader"])
        page = browser.new_page(viewport={"width": 1320, "height": 820}, offline=True)
        page.set_default_timeout(12000)
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
        page.goto((folder / "helical.html").resolve().as_uri())
        page.wait_for_selector("canvas")
        check(page, 18.375)
        assert page.locator("#thickness").input_value() == "12"
        page.screenshot(path=folder / "helical.png")
        canvas = page.locator("canvas")
        original = canvas.screenshot()
        page.locator("#side").click()
        end_view = canvas.screenshot()
        assert end_view != original
        page.locator("#quarter").click()
        page.wait_for_selector("#play[aria-pressed=false]")
        check(page, 18.75)
        assert canvas.screenshot() != end_view
        # Pick the exposed pin and perform a full counterclockwise turn
        # from the handle end, crossing the angular cut along the way.
        rect = canvas.bounding_box()
        x, y = rect["x"] + rect["width"]/2, rect["y"] + rect["height"]/2
        radius = min(rect["width"], rect["height"]) * 2/9
        for step in range(25):
            a = math.radians(-12 + 15*step)
            page.mouse.move(x + math.cos(a)*radius, y - math.sin(a)*radius)
            if step == 0:
                page.mouse.down()
        page.mouse.up()
        check(page, 20.25)
        page.screenshot(path=folder / "helical-handle.png")
        page.mouse.move(x - 125, y - 105)
        page.mouse.down()
        page.mouse.move(x - 95, y - 45, steps=3)
        page.mouse.up()
        check(page, 20.25)
        # Returning the pin towards zero must hit the same face as a numeric
        # drive. At 8 turns the pin has its original phase and 0.203 mm play.
        page.locator("#home").click()
        page.locator("#side").click()
        page.locator("#turns").fill("8")
        page.locator("#turns").press("Enter")
        check(page, 12)
        for step in range(8):
            a = math.radians(-12 - 15*step)
            page.mouse.move(x + math.cos(a)*radius, y - math.sin(a)*radius)
            if step == 0:
                page.mouse.down()
        page.mouse.up()
        check(page, 12-ZERO_GAP, contact=True)
        page.locator("#release").click()
        check(page, 18.375)
        page.locator("#home").click()
        check_clamping(page, folder)
        page.locator("#reset").click()
        check(page, 0)
        page.locator("#rotation").fill("1")
        check(page, 1.5)
        assert page.locator("#driver").inner_text() == "旋转"
        page.locator("#slide").fill("37")
        check(page, 37)
        assert page.locator("#driver").inner_text() == "进给"
        page.screenshot(path=folder / "helical-37mm.png")
        page.locator("#turns").fill("0.125")
        page.locator("#turns").press("Enter")
        check(page, .1875)
        page.locator("#mm").fill("33.25")
        page.locator("#mm").press("Enter")
        check(page, 33.25)
        page.locator("#probe").click()
        check(page, 51.8, stopped=True)
        assert "60 mm" in page.locator("#request").inner_text()
        page.screenshot(path=folder / "helical-limit.png")
        page.locator("#turns").fill("-1")
        page.locator("#turns").press("Enter")
        check(page, 0, stopped=True)
        page.locator("#speed").select_option("3")
        page.locator("#plus").click()
        page.wait_for_selector("#play[aria-pressed=false]")
        check(page, 1.5)
        page.locator("#minus").click()
        page.wait_for_selector("#play[aria-pressed=false]")
        check(page, 0)
        page.locator("#half").click()
        check(page, 25.9)
        page.locator("#play").click()
        page.wait_for_function("Number(document.querySelector('#mm').value) < 25.8")
        page.locator("#reverse").click()
        page.wait_for_function("Number(document.querySelector('#mm').value) > 26")
        page.locator("#play").click()
        assert page.locator("#play").get_attribute("aria-pressed") == "false"
        assert page.locator("#proof").inner_text() == "几何通过"
        page.set_viewport_size({"width": 390, "height": 844})
        page.reload()
        page.wait_for_selector("canvas")
        check(page, 18.375)
        assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
        page.screenshot(path=folder / "helical-mobile.png", full_page=True)
        page.locator("#reset").click()
        check(page, 12-ZERO_GAP, contact=True)
        assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
        page.locator("#release").click()
        check(page, 18.375)
        browser.close()
    assert not errors, errors


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=OUT)
    run(parser.parse_args().output)
