"""Exercise the generated mesh collision lab offline in Chrome.

Run after mesh_lab.py. The Gallery meshes and screenshots stay in local-data.
"""

import argparse
import math
from pathlib import Path


OUT = Path(__file__).resolve().parents[2] / "local-data/fusion360/lab"


def check_camera(page):
    canvas = page.locator("#viewport canvas")
    assert canvas.count() == 1
    box = canvas.bounding_box()
    assert box["width"] > 300 and box["height"] > 240
    before = canvas.screenshot()
    x, y = box["x"] + box["width"] / 2, box["y"] + box["height"] / 2
    page.mouse.move(x, y)
    page.mouse.down()
    page.mouse.move(x + 110, y + 45, steps=5)
    page.mouse.up()
    rotated = canvas.screenshot()
    assert rotated != before, "Orbit did not change the 3D view"
    page.locator("#home").click()
    assert canvas.screenshot() != rotated, "Home did not restore the camera"


def value(page, name):
    number = float(page.locator("#" + name).get_attribute("data-value"))
    assert math.isfinite(number), (name, number)
    return number


def progress(page, scene, name="applied"):
    # Some drivers advance towards a negative joint angle.
    return (value(page, name) - scene["start"]) / (scene["target"] - scene["start"])


def check_free(page, scene, *, initial=False):
    assert page.locator("#error").is_hidden(), page.locator("#error").text_content()
    assert page.locator("#state").get_attribute("data-stop") == ""
    assert page.locator("#play").get_attribute("aria-pressed") == "false"
    assert page.locator("#contactPoint").is_hidden()
    assert page.locator("#focus").is_disabled()
    assert page.locator("#focus").get_attribute("aria-pressed") == "false"
    assert not page.locator("#pair [data-id]").count()
    if initial:
        assert abs(progress(page, scene)) < 1e-6
        assert float(page.locator("#target").input_value()) == 0


def check_collision(page, scene, *, full_request=True):
    page.wait_for_selector('#state[data-stop]:not([data-stop=""]), #error:visible')
    assert page.locator("#error").is_hidden(), page.locator("#error").text_content()
    assert page.locator("#state").get_attribute("data-stop") == "collision", page.locator("#state").inner_text()
    assert page.locator("#play").get_attribute("aria-pressed") == "false"
    applied, requested = progress(page, scene), progress(page, scene, "requested")
    assert 0 < applied < requested <= 1 + 1e-6, (applied, requested)
    if full_request:
        assert abs(requested - 1) < 1e-6
    assert abs(float(page.locator("#target").input_value()) - applied * 100) <= .0051
    pair = sorted(int(row.get_attribute("data-id")) for row in page.locator("#pair [data-id]").all())
    assert len(pair) == 2 and pair[0] != pair[1] and set(pair) <= set(scene["entities"]), pair
    assert pair not in [sorted(ids) for ids in scene["exclude"]], pair
    if scene.get("expectedPair"):
        assert pair == sorted(scene["expectedPair"]), (scene["key"], pair)
    assert value(page, "pairs") > 0
    assert value(page, "candidates") > 0
    assert value(page, "triangle_tests") > 0
    assert value(page, "gap") >= 0
    if scene["crank"]:
        assert abs(value(page, "stroke") - 39.99) < .001
    assert page.locator("#contactPoint").is_visible()
    assert page.locator("#witness").is_visible()
    return applied, pair


def check_crank(page, folder, scene):
    # The crank throws 35 mm. The piston should travel twice that distance
    # at half a revolution, then return while the joint angle stays unwrapped.
    stopper = page.locator("#stopper")
    assert stopper.is_visible() and stopper.get_attribute("aria-pressed") == "false"
    assert abs(abs(scene["target"] - scene["start"]) - math.tau) < 1e-7
    target = page.locator("#target")

    def check_stroke(percent, mm):
        check_free(page, scene, initial=percent == 0)
        assert float(target.input_value()) == percent
        assert abs(progress(page, scene) - percent / 100) < 1e-6
        actual = value(page, "stroke")
        assert abs(actual - mm) < .001, (percent, actual, mm)

    check_stroke(0, 0)
    target.fill("25")
    check_stroke(25, 41.4986)
    page.screenshot(path=folder / "mesh-engine-quarter.png")
    target.fill("50")
    check_stroke(50, 70)
    page.screenshot(path=folder / "mesh-engine-half.png")
    target.fill("100")
    check_stroke(100, 0)
    page.locator("#reset").click()
    check_stroke(0, 0)
    page.locator("#play").click()
    page.wait_for_selector('#play[aria-pressed="false"]', timeout=60000)
    check_stroke(100, 0)

    # Installing the optional obstacle starts a separate guarded session.
    stopper.click()
    assert stopper.get_attribute("aria-pressed") == "true"
    check_stroke(0, 0)
    extra = scene["stopper"]
    assert extra not in scene["entities"] and scene["expectedPair"] == [1, extra]
    scene["entities"].append(extra)


def check_scene(page, folder, scene):
    key = scene["key"]
    print("Checking", key, flush=True)
    page.locator(f'#samples button[data-key="{key}"]').click()
    page.wait_for_selector(f'#samples button[data-key="{key}"][aria-pressed=true]')
    check_free(page, scene, initial=True)
    check_camera(page)
    page.screenshot(path=folder / f"mesh-{key}.png")
    if scene["crank"]:
        check_crank(page, folder, scene)
    page.locator("#probe").click()
    stopped, pair = check_collision(page, scene)
    page.screenshot(path=folder / f"mesh-{key}-contact.png")
    page.locator("#focus").click()
    assert page.locator("#focus").get_attribute("aria-pressed") == "true"
    page.screenshot(path=folder / f"mesh-{key}-focus.png")
    page.locator("#home").click()
    page.locator("#reverse").click()
    page.wait_for_selector('#play[aria-pressed="false"]')
    check_free(page, scene)
    assert -1e-6 <= progress(page, scene) < stopped

    # A large slider jump and a sequence of small playback steps must stop
    # at the same contact as the single full-travel request.
    for action in ("target", "play"):
        page.locator("#reset").click()
        check_free(page, scene, initial=True)
        if scene["crank"]:
            assert page.locator("#stopper").get_attribute("aria-pressed") == "true"
        if action == "target":
            page.locator("#target").fill("100")
        else:
            page.locator("#play").click()
        position, hit = check_collision(page, scene, full_request=action == "target")
        assert hit == pair and abs(position - stopped) < .001, (key, action, position, hit, stopped, pair)
    if scene["crank"]:
        page.locator("#stopper").click()
        assert page.locator("#stopper").get_attribute("aria-pressed") == "false"
        check_free(page, scene, initial=True)
        page.locator("#probe").click()
        check_free(page, scene)
        assert abs(progress(page, scene) - 1) < 1e-6 and abs(value(page, "stroke")) < .001
    print(key, "passed", pair, f"{stopped:.3%}", flush=True)


def check_scenes(page, folder):
    # Leave the vertex/index buffers in the browser.
    scenes = page.locator("#scenes").evaluate("""node => JSON.parse(node.textContent).examples
        .map(({key, start, target, parts, exclude, expectedPair, crank, withStop}) => ({
            key, start, target, entities: parts.map(p => p.entity), exclude, expectedPair,
            crank: Boolean(crank), stopper: withStop?.part.entity
        }))""")
    assert len({scene["key"] for scene in scenes}) == len(scenes) >= 2
    assert any(scene["key"] == "engine" and scene["crank"] for scene in scenes)
    assert page.locator("#samples button[data-key]").count() == len(scenes)
    for scene in scenes:
        check_scene(page, folder, scene)
    page.set_viewport_size({"width": 390, "height": 844})
    assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
    page.screenshot(path=folder / "mesh-mobile.png", full_page=True)


def run(folder):
    from playwright.sync_api import sync_playwright

    errors = []
    with sync_playwright() as pw:
        browser = pw.chromium.launch(channel="chrome", headless=True,
                                     args=["--enable-unsafe-swiftshader"])
        page = browser.new_page(viewport={"width": 1320, "height": 820}, offline=True)
        page.set_default_timeout(30000)
        page.on("pageerror", lambda exc: errors.append(str(exc)))
        page.on("console", lambda msg: errors.append(msg.text) if msg.type == "error" else None)
        page.goto((folder / "mesh.html").resolve().as_uri())
        page.wait_for_selector("canvas")
        check_scenes(page, folder)
        browser.close()
    assert not errors, errors


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=OUT)
    run(parser.parse_args().output)
