"""Browser regression for the offline Fusion assembly laboratory."""

from pathlib import Path

from playwright.sync_api import sync_playwright

LAB = Path(__file__).resolve().parents[2] / "local-data/fusion360/lab"
PROBES = {
    "loop-pedal": [1, 3, 4, 6, 8, 10],
    "loop-lever": [9, 10],
    "loop-engine": [19, 21],
    "loop-grip": [18, 21, 25],
    "loop-bar": [2],
}


def check(page):
    state = page.locator("#state")
    assert state.get_attribute("class") != "error", state.inner_text()
    assert page.locator("#diagnostics .row").count() > 0
    assert page.locator("canvas").count() == 1


def check_probe(page, key, cid):
    state = page.locator("#state")
    actual = page.locator("#readings .row span").nth(1)
    assert page.locator("#joint option:checked").inner_text().startswith(f"Rev{cid}　")
    assert page.locator("#tracked").get_attribute("aria-pressed") == "true"
    assert "接受子步" in page.locator("#diagnostics").inner_text()
    assert actual.inner_text() == "0°"
    page.locator("#actions button").nth(2).click()
    check(page)
    if key == "loop-pedal" and cid != 8:
        assert "Rev24 触及限位" in state.inner_text()
        assert actual.inner_text() == "0°"
    elif key in ("loop-lever", "loop-bar"):
        assert "奇异位形" in state.inner_text()
        assert "独立几何检查" in page.locator("#stats").inner_text()
        assert actual.inner_text() == "0°"
    else:
        assert actual.inner_text() == "5°"
        if key == "loop-pedal":
            numbers = page.locator("#diagnostics .row span:last-child").all_inner_texts()
            assert int(numbers[-2].split(" / ")[0]) > 1
            assert float(numbers[-1].removesuffix("°")) <= 10
            page.screenshot(path=LAB / "loop-pedal-open.png")
    page.locator("#drive").fill("0")
    page.locator("#drive").fill("-5")
    check(page)
    if key == "loop-pedal" and cid == 8:
        assert "Rev24 触及限位" in state.inner_text()
    else:
        assert actual.inner_text() == "-5°"
        if key == "loop-lever" and cid == 9:
            page.screenshot(path=LAB / "loop-lever-open.png")
    page.locator("#raw").click()
    assert actual.inner_text() == "0°"
    page.locator("#drive").fill("5")
    check(page)
    assert "接受子步" not in page.locator("#diagnostics").inner_text()
    if key == "loop-lever":
        assert "未收敛" in state.inner_text()
        assert actual.inner_text() == "0°"
    else:
        assert actual.inner_text() == "5°"
    page.locator("#tracked").click()
    check(page)
    assert actual.inner_text() == "0°"
    page.locator("#actions button").nth(3).click()
    if key == "loop-pedal" and cid == 8:
        page.wait_for_function("document.querySelector('#state').textContent.includes('子步')")
        page.wait_for_function("Number(document.querySelector('#drive').value) > 0")
    page.wait_for_function("document.querySelector('#play').ariaLabel === '播放'")
    if key in ("loop-lever", "loop-bar") or key == "loop-pedal" and cid != 8:
        assert state.get_attribute("class") == "stop"
        if key == "loop-bar":
            assert actual.inner_text() == "2.5°"
        page.locator("#actions button").last.click()
        page.wait_for_function("document.querySelector('#play').ariaLabel === '播放'")
        assert "反向往返" in state.inner_text()
    assert "5 / 5" in state.inner_text()
    assert actual.inner_text() == "0°"
    values = page.locator("#readings .row span:last-child").all_inner_texts()
    assert float(values[-2].removesuffix(" mm")) < 1e-4
    assert float(values[-1].removesuffix("°")) < 5.73e-4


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
                                      ["engine", "grip", "rollers"], list(PROBES)), 1):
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
                    assert page.locator("#caseRows tr").filter(has_text="仅会话驱动").count() == 4
                    assert page.locator("#caseRows tr").filter(has_text="仅会话驱动").locator("button").count() == 4
                    page.locator("#filter").select_option("incFail")
                    assert page.locator("#caseRows tr").count() == 1
                    assert "56433_67c97ec6" in page.locator("#caseRows").inner_text()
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
                if stage == 4:
                    assert page.locator("#joint option").count() == len(PROBES[key])
                for n in range(page.locator("#joint option").count()):
                    page.locator("#joint").select_option(str(n))
                    if stage == 4:
                        check_probe(page, key, PROBES[key][n])
                        continue
                    control = page.locator("#drive")
                    for target in ("min", "max", "min"):
                        drive(control.get_attribute(target))
                    page.locator("#zero").click()
                    check(page)
                if stage == 4:
                    page.locator("#zero").click()
                    check(page)
                page.locator("#play").click()
                page.wait_for_function("Number(document.querySelector('#drive').value) !== 0")
                page.locator("#play").click()
                check(page)
                page.locator("#home").click()
                page.locator("#edges").click()
                page.locator("#edges").click()
        page.locator("#inspect").click()
        assert page.locator("#caseRows tr").count() == 35
        assert page.locator("#caseRows button").count() == 14
        details = page.locator("#details").inner_text()
        assert "几何拦截 3 项" in details and "限位拦截 5 项" in details
        assert "符合预期 35/35" in details
        page.screenshot(path=LAB / "loop-results.png")
        page.locator("#caseRows button").nth(1).click()
        page.wait_for_url("**/index.html#loop-engine/21")
        page.wait_for_selector("#joint option:checked:has-text('Rev21')", state="attached")
        check(page)
        page.set_viewport_size({"width": 390, "height": 844})
        page.locator("nav button").nth(3).click()
        page.wait_for_url("**/index.html#loop-pedal")
        check(page)
        assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
        page.screenshot(path=LAB / "loop-mobile.png", full_page=True)
        page.locator("nav button").nth(1).click()
        page.wait_for_url("**/index.html#bar")
        check(page)
        assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
        page.screenshot(path=LAB / "mobile.png", full_page=True)
        browser.close()
    assert not errors, errors


if __name__ == "__main__":
    run()
