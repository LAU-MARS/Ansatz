"""Browser checks for the generated offline lab. No Gallery data required."""

import argparse
import math
from pathlib import Path

from playwright.sync_api import sync_playwright

from spatial_lab import OUT


def angle(text):
    return float(text.removesuffix("°"))


def check(page, *, blocked=False):
    state = page.locator("#state")
    expect = "status stop" if blocked else "status"
    assert state.get_attribute("class") == expect, state.inner_text()
    rows = page.locator("#diagnostics strong").all_inner_texts()
    assert len(rows) == 4 and float(rows[1]) < 1e-7, rows
    assert angle(rows[-1]) <= 10.
    assert page.locator("#branches [aria-pressed=true]").count() == 1
    return page.locator("#angles strong").all_inner_texts()


def check_rig(page, folder, key, arity):
    page.locator(f'#pick [data-key="{key}"]').click()
    page.wait_for_selector(f'#pick [data-key="{key}"][aria-pressed=true]')
    readings = check(page)
    assert angle(readings[0]) == 0.
    assert len(readings) == arity + 1
    dof = int(page.locator("#diagnostics strong").first.inner_text())
    assert dof == (0 if key in ("cardan", "rocker") else arity)
    page.screenshot(path=folder / f"spatial-{key}.png")

    control = page.locator("#drive")
    target = .75 if key == "narrow-rssr" else 25
    control.fill(str(target))
    assert angle(check(page)[0]) == target
    buttons = page.locator("#branches button")
    assert buttons.count() == 2 ** arity
    outputs = set()
    gap = page.locator("#challenge").is_visible()
    for i in range(buttons.count()):
        buttons.nth(i).click()
        values = check(page)
        assert angle(values[0]) == target
        assert buttons.nth(i).get_attribute("aria-pressed") == "true"
        outputs.add(tuple(values[1:]))
        page.locator("#upper").click()
        high = check(page)
        if gap:
            page.locator("#challenge").click()
            assert check(page, blocked=True) == high, "the blocked input moved the assembly"
            assert "奇异" in page.locator("#state").inner_text()
            if key == "narrow-rssr" and i == 0:
                page.screenshot(path=folder / "spatial-gap.png")
        else:
            assert angle(high[0]) == 360.
        page.locator("#lower").click()
        assert angle(check(page)[0]) < 0.
        control.fill(str(target))
        actual = check(page)
        for initial, returned in zip(values, actual):
            assert abs(math.remainder(angle(initial) - angle(returned), 360.)) <= .01
    assert len(outputs) == 2 ** arity
    page.locator("#compare").click()
    assert len(check(page)) == arity + 2
    if key in ("rssr", "dual"):
        page.screenshot(path=folder / f"spatial-{key}-compare.png")
    page.locator("#axes").click()
    page.locator("#trail").click()
    page.locator("#home").click()
    page.locator("#zero").click()
    assert angle(check(page)[0]) == 0.
    page.locator("#reverse").click()
    page.locator("#play").click()
    page.wait_for_function("Number(document.querySelector('#drive').value) < 0")
    page.locator("#play").click()
    check(page)
    assert page.locator("#play").get_attribute("aria-pressed") == "false"
    page.locator("#compare").click()
    page.locator("#axes").click()
    page.locator("#trail").click()
    page.locator("#zero").click()
    assert angle(check(page)[0]) == 0.
    print(key, len(outputs), "branches passed", flush=True)


def run(folder):
    errors = []
    with sync_playwright() as pw:
        browser = pw.chromium.launch(channel="chrome", headless=True,
                                     args=["--enable-unsafe-swiftshader"])
        page = browser.new_page(viewport={"width": 1320, "height": 820})
        page.set_default_timeout(15000)
        page.on("pageerror", lambda exc: errors.append(str(exc)))
        page.on("console", lambda item: errors.append(item.text) if item.type == "error" else None)
        path = (folder / "stage-5.html").resolve().as_uri()
        page.goto(path)
        page.wait_for_selector("#pick [aria-pressed=true]")
        assert page.locator("canvas").count() == 1
        assert page.locator("nav a").count() == (4 if (folder / "index.html").exists() else 0)
        for key in ("cardan", "rocker", "rssr", "dual", "narrow-rssr"):
            check_rig(page, folder, key, 2 if key == "dual" else 1)
        page.set_viewport_size({"width": 390, "height": 844})
        page.goto(path + "#rocker")
        page.wait_for_selector('#pick [data-key="rocker"][aria-pressed=true]')
        check(page)
        assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
        page.screenshot(path=folder / "spatial-mobile.png", full_page=True)
        browser.close()
    assert not errors, errors


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=OUT)
    run(parser.parse_args().output)
