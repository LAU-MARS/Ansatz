"""Offline browser checks for the three release CLI replays.

Run after reliability_lab.py. This script never modifies an existing Gallery page.
"""

import argparse
import json
from pathlib import Path

from playwright.sync_api import sync_playwright

from reliability_lab import OUT


# Only the original audited executable is expected to reproduce its old defects.
OLD_CLI = "b4d729b39583c08c8042860053e356ae800377c3a87e64753b0a15607b0f1a9a"


def visit(page, sample):
    key = sample["key"]
    page.locator(f'#nav [data-key="{key}"]').click()
    page.wait_for_selector(f'#nav [data-key="{key}"][aria-pressed=true]')
    assert page.locator("#id").inner_text() == sample["id"]
    assert page.locator("#frame").input_value() == "0"
    assert page.locator("#current").get_attribute("aria-pressed") == "true"
    assert page.locator("#frame").get_attribute("max") == str(len(sample["runs"]["current"]["frames"]) - 1)
    canvas = page.locator("canvas")
    assert canvas.count() == 1
    box = canvas.bounding_box()
    assert box["width"] > 300 and box["height"] > 240
    origin = canvas.screenshot()
    x, y = box["x"] + box["width"] * .5, box["y"] + box["height"] * .5
    page.mouse.move(x, y)
    page.mouse.down()
    page.mouse.move(x + 110, y + 30, steps=4)
    page.mouse.up()
    assert canvas.screenshot() != origin
    page.locator("#home").click()
    assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
    if key == "repair":
        assert page.locator("#play").is_hidden()
        page.locator("#ghost").click()
        assert page.locator("#ghostLegend").is_visible()
        assert page.locator("#shift").inner_text() == "1 mm"
        page.locator("#jumps button").nth(1).click()
        assert page.locator("#input").inner_text() == "0.4 mm"
        assert "越限" in page.locator("#status").inner_text()
        page.locator('#chart [data-index="2"]').click()
        assert page.locator("#locked").inner_text() == "0"
        assert page.locator("#dof").inner_text() == "1"
        assert float(page.locator("#input").inner_text().split()[0]) < 1e-4
        return
    page.locator("#next").click()
    assert page.locator("#frame").input_value() == "1"
    page.locator("#prev").click()
    assert page.locator("#frame").input_value() == "0"
    page.locator("#ghost").click()
    assert page.locator("#ghostLegend").is_visible()
    page.locator("#home").click()
    page.locator("#play").click()
    page.wait_for_function("Number(document.querySelector('#frame').value)>0")
    page.locator("#play").click()
    assert page.locator("#play").get_attribute("aria-pressed") == "false"
    page.locator("#frame").fill("0")
    assert page.locator("#frame").input_value() == "0"
    page.locator("#jumps button:not(#compare)").last.click()
    assert page.locator("#frame").input_value() == page.locator("#frame").get_attribute("max")
    assert page.locator("#next").is_disabled()
    assert page.locator("#hash").get_attribute("title") == sample["runs"]["current"]["sha"]


def check_drift(page, sample):
    current = sample["runs"]["current"]
    assert len(current["ends"]) == 81
    assert all(current["frames"][i]["returned"] for i in current["ends"][::4])
    assert page.locator("#input").inner_text() == "0°"
    assert page.locator("#status").inner_text() == "回零达标"
    assert float(page.locator("#shift").inner_text().split()[0]) < 1e-4
    if "baseline" in sample["runs"]:
        page.locator("#baseline").click()
        old = sample["runs"]["baseline"]
        assert page.locator("#hash").get_attribute("title") == old["sha"]
        if old["sha"] == OLD_CLI:
            assert page.locator("#status").inner_text() == "回程超差"
            assert 30.28 < float(page.locator("#shift").inner_text().split()[0]) < 30.29
        page.locator("#current").click()
    page.locator('#chart [data-run="current"][data-index]').last.click()
    assert page.locator("#input").inner_text() == "0°"


def check_limits(page):
    assert page.locator("#input").inner_text() == "51.8 mm"
    assert page.locator("#status").inner_text() == "触及滑移上限"
    page.locator("#baseline").click()
    assert page.locator("#input").inner_text() == "60 mm"
    assert page.locator("#status").inner_text() == "超出原始限位"
    page.locator("#current").click()
    page.locator("#jumps button").nth(1).click()
    assert page.locator("#input").inner_text() == "25 mm"


def check_branch(page, sample):
    current = sample["runs"]["current"]
    frames = current["frames"]
    assert not current["stopped"] and len(current["ends"]) == 5
    assert all(f["independent"] == f["dof"] for f in frames)
    assert int(page.locator("#check").inner_text()) == frames[-1]["independent"]
    assert page.locator("#input").inner_text() == "0°"
    assert page.locator("#status").inner_text() == "回零达标"
    assert current["gap"] < 1e-4 and frames[-1]["mm"] < 1e-4
    assert current["seeds"] > 0
    assert page.locator("#seeds").inner_text() == f'{current["seeds"]} 次'
    assert [(frames[i - 1]["dof"], frames[i]["dof"]) for i in current["changes"]] == [(0, 3), (3, 0)]
    for i in current["changes"]:
        page.locator(f'#chart [data-run="current"][data-index="{i}"]').click()
        assert "自由度" in page.locator("#status").inner_text()
        assert page.locator("#frame").input_value() == str(i)
    page.locator("#compare").click()
    assert page.locator("#input").inner_text() == "45°"
    assert page.locator("#phase").inner_text() == "回程"
    assert float(page.locator("#gap").inner_text().split()[0]) < 1e-4
    if "baseline" in sample["runs"]:
        page.locator("#baseline").click()
        old = sample["runs"]["baseline"]
        assert page.locator("#hash").get_attribute("title") == old["sha"]
        if old["sha"] != OLD_CLI:
            return
        page.locator("#jumps button").nth(1).click()
        assert page.locator("#input").inner_text() == "45°"
        before = page.locator("#shift").inner_text()
        page.locator("#jumps button").nth(3).click()
        assert page.locator("#input").inner_text() == "45°"
        assert page.locator("#shift").inner_text() != before
        assert 56.08 < float(page.locator("#gap").inner_text().split()[0]) < 56.09
        page.locator("#compare").click()
        assert page.locator("#ghostLabel").inner_text() == "去程 45°"
        assert page.locator("#compare").get_attribute("aria-pressed") == "true"
        assert page.locator("#phase").inner_text() == "回程"
        page.locator("#jumps button:not(#compare)").last.click()
        assert page.locator("#ghostLegend").is_hidden()
        assert 245.4 < float(page.locator("#shift").inner_text().split()[0]) < 245.41
        assert page.locator("#status").inner_text() == "回程超差"


def run(folder):
    errors = []
    with sync_playwright() as pw:
        browser = pw.chromium.launch(channel="chrome", headless=True, args=["--enable-unsafe-swiftshader"])
        page = browser.new_page(viewport={"width": 1320, "height": 820}, offline=True)
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
        page.set_default_timeout(15000)
        path = (folder / "reliability.html").resolve().as_uri()
        page.goto(path)
        page.wait_for_selector("#nav button")
        scenes = json.loads(page.locator("#scenes").text_content())["examples"]
        assert page.locator("#nav button").count() == len(scenes)
        for sample in scenes:
            visit(page, sample)
            key = sample["key"]
            page.screenshot(path=folder / f"reliability-{key}.png")
            if key == "drift":
                check_drift(page, sample)
            elif key == "limits":
                assert page.locator("#screwLab").is_visible() == (folder / "helical.html").is_file()
                check_limits(page)
            elif key == "branch":
                check_branch(page, sample)
            print(key, "passed", flush=True)
        page.set_viewport_size({"width": 390, "height": 844})
        for sample in scenes:
            page.goto(path + "#" + sample["key"])
            page.wait_for_selector(f'#nav [data-key="{sample["key"]}"][aria-pressed=true]')
            assert page.locator("#id").inner_text() == sample["id"]
            assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
        page.screenshot(path=folder / "reliability-mobile.png", full_page=True)
        browser.close()
    assert not errors, errors


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=OUT)
    run(parser.parse_args().output)
