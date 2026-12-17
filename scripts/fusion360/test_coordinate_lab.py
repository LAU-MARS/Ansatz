"""Exercise the five real Gallery assemblies in the generated offline stage 6 page."""

import argparse
from pathlib import Path

from playwright.sync_api import sync_playwright

from coordinate_lab import OUT, examples


def magnitude(text):
    return float(text.removesuffix("°").removesuffix(" mm"))


def check(page, dof, blocked=False):
    state = page.locator("#state")
    assert state.get_attribute("class") == ("status stop" if blocked else "status"), state.inner_text()
    actual = int(page.locator("#dof").inner_text().split()[-1])
    assert actual == dof, (actual, dof)
    residual = float(page.locator("#diagnostics strong").first.inner_text())
    assert residual < 1e-7, residual
    return magnitude(page.locator("#actual").inner_text())


def check_loop(page, folder):
    for index, target in enumerate((90, 22)):
        page.locator("#joint").select_option(str(index))
        assert check(page, 0) == 0
        outputs = set()
        for side in (-1, 1):
            button = page.locator(f'#branches [data-side="{side}"]')
            button.click()
            assert button.get_attribute("aria-pressed") == "true"
            page.locator("#drive").fill(str(target))
            assert check(page, 0) == target
            output = page.locator("#values strong").first.inner_text()
            outputs.add(output)
            if index == 1:
                page.locator("#actions .probe").click()
                assert check(page, 0, blocked=True) == target
                assert magnitude(page.locator("#value").inner_text()) == 35
                assert page.locator("#values strong").first.inner_text() == output
                page.screenshot(path=folder / "coordinate-boundary.png")
            page.locator("#zero").click()
            assert check(page, 0) == 0
        assert len(outputs) == 2, outputs
    for index, target in [(2, 90), (3, 12)]:
        page.locator("#joint").select_option(str(index))
        assert check(page, 0) == 0
        assert page.locator("#branches").is_hidden()
        page.locator("#drive").fill(str(target))
        assert check(page, 0) == target
        if index == 3:
            page.locator("#actions .probe").click()
            assert check(page, 0, blocked=True) == target
        page.locator("#axes button").last.click()
        assert check(page, 1) == 0
        page.locator("#actions button").last.click()
        assert check(page, 1, blocked=True) == 0
        assert "锁定" in page.locator("#state").inner_text()
        page.screenshot(path=folder / "coordinate-locked.png")
    page.locator("#joint").select_option("0")


def check_named(page, scene):
    total = sum(len(c["axes"]) for c in scene["controls"])
    remaining = total
    assert check(page, remaining) == 0
    for j, control in enumerate(scene["controls"]):
        if j:
            page.locator("#joint").select_option(str(j))
        for i, (name, lo, hi) in enumerate(control["axes"]):
            page.locator("#axes button").nth(i).click()
            assert check(page, remaining) is not None
            target = hi or lo
            page.locator("#drive").fill(str(target))
            remaining -= 1
            assert check(page, remaining) == target, (name, target)
            assert page.locator("#values .row").filter(has_text="已驱动").count() == i + 1
    assert remaining == 0
    page.locator("#zero").click()
    assert check(page, 0) == 0
    page.locator("#clear").click()
    assert check(page, total) == 0
    assert page.locator("#values .row").filter(has_text="已驱动").count() == 0


def run(folder):
    errors = []
    with sync_playwright() as pw:
        browser = pw.chromium.launch(channel="chrome", headless=True,
                                     args=["--enable-unsafe-swiftshader"])
        page = browser.new_page(viewport={"width": 1320, "height": 820}, offline=True)
        page.set_default_timeout(15000)
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.on("console", lambda msg: errors.append(msg.text) if msg.type == "error" else None)
        path = (folder / "stage-6.html").resolve().as_uri()
        page.goto(path)
        page.wait_for_selector("#pick [aria-pressed=true]")
        assert page.locator("canvas").count() == 1
        for scene in examples():
            key = scene["key"]
            page.locator(f'#pick [data-key="{key}"]').click()
            page.wait_for_selector(f'#pick [data-key="{key}"][aria-pressed=true]')
            assert page.locator("#joint option").count() == len(scene["controls"])
            page.screenshot(path=folder / f"coordinate-{key}.png")
            if key == "rccr":
                check_loop(page, folder)
            else:
                check_named(page, scene)
            page.locator("#focus").click()
            page.locator("#play").click()
            page.wait_for_function("Math.abs(Number(document.querySelector('#drive').value)) > 0")
            page.locator("#play").click()
            assert page.locator("#state").get_attribute("class") == "status"
            page.locator("#shell").click()
            page.locator("#guide").click()
            page.locator("#home").click()
            assert page.locator("#focus").get_attribute("aria-pressed") == "false"
            page.locator("#guide").click()
            print(key, "passed", flush=True)
        page.set_viewport_size({"width": 390, "height": 844})
        page.goto(path + "#rccr")
        page.wait_for_selector('#pick [data-key="rccr"][aria-pressed=true]')
        assert check(page, 0) == 0
        assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
        page.screenshot(path=folder / "coordinate-mobile.png", full_page=True)
        browser.close()
    assert not errors, errors


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=OUT)
    run(parser.parse_args().output)
