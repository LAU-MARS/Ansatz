"""Browser regression for the offline Fusion assembly laboratory."""

from pathlib import Path

from playwright.sync_api import sync_playwright

LAB = Path(__file__).resolve().parents[2] / "local-data/fusion360/lab"


def check(page):
    state = page.locator("#state")
    assert state.get_attribute("class") != "error", state.inner_text()
    assert page.locator("#diagnostics .row").count() > 0
    assert page.locator("canvas").count() == 1


def run():
    errors = []
    with sync_playwright() as pw:
        browser = pw.chromium.launch(channel="chrome", headless=True,
                                     args=["--enable-unsafe-swiftshader"])
        page = browser.new_page(viewport={"width": 1320, "height": 820})
        page.set_default_timeout(12000)
        page.on("pageerror", lambda error: errors.append(str(error)))
        page.on("console", lambda item: errors.append(item.text) if item.type == "error" else None)
        for stage, keys in enumerate((["lock", "drawer"], ["bar", "door", "gears"],
                                      ["engine", "grip", "rollers"]), 1):
            page.goto((LAB / f"stage-{stage}.html").as_uri())
            page.wait_for_url("**/index.html#" + keys[0])
            page.wait_for_selector("#pick button")
            for i, key in enumerate(keys):
                page.locator("#pick button").nth(i).click()
                page.wait_for_url("**/index.html#" + key)
                page.wait_for_function("document.querySelector('#pick [aria-pressed=true]').textContent === document.querySelector('#title').textContent")
                check(page)
                page.screenshot(path=LAB / (key + ".png"))
                print(key, page.locator("#duration").inner_text(), flush=True)
                def drive(value):
                    page.locator("#drive").fill(str(value))
                    check(page)

                if key == "lock":
                    page.locator("#inspect").click()
                    assert page.locator("#caseRows tr").count() == 100
                    page.locator("#filter").select_option("subset")
                    assert page.locator("#caseRows tr").count() == 82
                    page.locator("#close").click()
                if key == "bar":
                    assert "-97.45" in page.locator("#readings").inner_text()
                    page.locator("#actions button").nth(1).click()
                    assert "90.04" in page.locator("#readings").inner_text()
                    page.locator("#actions button").nth(0).click()
                if key == "door":
                    drive(110)
                    assert "90°" == page.locator("#readings .row span").nth(1).inner_text()
                    drive(-15)
                    assert "0°" == page.locator("#readings .row span").nth(1).inner_text()
                if key == "gears":
                    page.locator("#actions button").nth(1).click()
                    drive(179)
                    drive(181)
                    assert "-90.5°" in page.locator("#readings").inner_text()
                    drive(720)
                    assert "-360°" in page.locator("#readings").inner_text()
                if key == "engine":
                    assert "1 / 16" in page.locator("#diagnostics").inner_text()
                    assert "152 → 66" in page.locator("#stats").inner_text()
                for n in range(page.locator("#joint option").count()):
                    page.locator("#joint").select_option(str(n))
                    control = page.locator("#drive")
                    for target in ("min", "max", "min"):
                        drive(control.get_attribute(target))
                    page.locator("#zero").click()
                    check(page)
                page.locator("#play").click()
                page.wait_for_function("Number(document.querySelector('#drive').value) !== 0")
                page.locator("#play").click()
                check(page)
                page.locator("#home").click()
                page.locator("#edges").click()
                page.locator("#edges").click()
        page.set_viewport_size({"width": 390, "height": 844})
        page.locator("nav button").nth(1).click()
        page.wait_for_url("**/index.html#bar")
        check(page)
        assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
        page.screenshot(path=LAB / "mobile.png", full_page=True)
        browser.close()
    assert not errors, errors


if __name__ == "__main__":
    run()
