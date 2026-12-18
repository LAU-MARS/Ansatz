"""Exercise the local batch viewer in Chromium after building the sample lab."""
import argparse
from pathlib import Path
from urllib.parse import urljoin

from test_viewer import check_layout, scrub


def select(page, code):
    page.select_option("#cases", code)
    page.wait_for_selector('#viewport[aria-busy="false"]')
    assert page.inner_text("#title").startswith(code + " · ")
    assert page.locator("#error").is_hidden()


def stations(page, url, output):
    for code, move, count, lead in [("16", 16, 36, 1.25), ("14", 8, 8, 1.)]:
        page.goto(urljoin(url, f"?case={code}&relief=1&move={move}"))
        page.wait_for_selector('#viewport[aria-busy="false"]')
        assert "让位试算副本" in page.inner_text("#stage")
        assert "螺旋段" in page.inner_text("#phase")
        assert page.locator("#steps button").count() == count
        assert abs(float(page.inner_text("#travel")) - lead * float(page.inner_text("#turns"))) < .012
        assert "假设" in page.inner_text("#evidence")
        page.screenshot(path=output / f"station{code}.png")
        start = 13000 if code == "16" else 2000
        canvas = page.locator("#viewport canvas:not(#axes)")
        scrub(page, start + 450)
        forward = canvas.screenshot()
        scrub(page, start + 5100)
        assert "自由平移" in page.inner_text("#phase")
        assert page.inner_text("#turns") == "10.80"
        # The clock direction changes but the physical pose must stay continuous.
        total = int(page.get_attribute("#timeline", "max"))
        page.click("#reverse")
        scrub(page, total - start - 5100)
        assert page.inner_text("#operation").startswith("旋入")
        assert page.inner_text("#turns") == "0.00"
        scrub(page, total - start - 450)
        assert page.inner_text("#turns") == "9.80"
        assert "螺旋段" in page.inner_text("#phase")
        assert canvas.screenshot() == forward
        page.click("#planned")
        page.wait_for_selector('#viewport[aria-busy="false"]')
        assert page.locator("#stage").is_hidden()
        assert page.locator("#steps button").count() == (17 if code == "16" else 2)
        assert "relief" not in page.url
    for code, move, start in [("18", 8, 8000), ("20", 37, 1000)]:
        page.goto(urljoin(url, f"?case={code}&relief=1&move={move}"))
        page.wait_for_selector('#viewport[aria-busy="false"]')
        scrub(page, start + 600)
        assert "侧向段" in page.inner_text("#phase")
        side = float(page.inner_text("#travel"))
        scrub(page, start + 1800)
        assert "轴向段" in page.inner_text("#phase")
        assert abs(float(page.inner_text("#travel")) - side*2 - (5.5 if code == "18" else 3.325)) < .02
        page.screenshot(path=output / f"station{code}.png")


def exercise(page, url, output):
    page.goto(url)
    page.wait_for_selector('#viewport[aria-busy="false"]')
    check_layout(page)
    assert page.input_value("#cases") == "11"
    assert page.locator("#cases option").count() == 20
    assert page.locator("#steps button").count() == 13
    assert page.locator("#scale i").count() == 12
    assert page.locator("#timeline").get_attribute("max") == "13000"
    page.screenshot(path=output / "initial.png")
    scrub(page, 500)
    assert float(page.inner_text("#travel")) == 93.0
    page.click("#next")
    assert page.input_value("#timeline") == "1000"
    page.click("#previous")
    assert page.input_value("#timeline") == "0"
    page.click("#ghost")
    page.click("#focus")
    assert page.get_attribute("#focus", "aria-pressed") == "true"
    page.click("#flip")
    assert page.get_attribute("#focus", "aria-pressed") == "false"
    page.click("#fit")
    page.click("#ghost")
    page.select_option("#speed", ".25")
    page.click("#reverse")
    page.wait_for_function("document.querySelector('#timeline').valueAsNumber > 100")
    page.click("#play")
    assert page.inner_text("#sequence") == "装配顺序"
    assert page.inner_text("#status") == "已暂停"
    first = page.locator("#steps button").first
    first.click()
    assert page.input_value("#timeline") == "0"
    assert page.locator("#focus").is_enabled()
    assert "反向平移" in page.inner_text("#evidence")
    page.click("#next")
    assert page.input_value("#timeline") == "1000"
    page.click("#previous")
    assert page.input_value("#timeline") == "0"
    scrub(page, 10650)
    assert page.inner_text("#count") == "第 11 / 13 步"
    assert page.inner_text("#operation").startswith("装入")
    assert page.inner_text("#travel") == "120.90"
    page.screenshot(path=output / "assembly.png")
    scrub(page, 12990)
    page.click("#play")
    page.wait_for_selector('#play[aria-pressed="false"]')
    assert page.input_value("#timeline") == "13000"
    assert page.locator("#next").is_disabled()
    page.click("#reset")
    page.click("#flip")
    page.screenshot(path=output / "flipped.png")
    page.click("#fit")

    modes = [0, 0, 0]
    for code in [f"{i:02}" for i in range(1, 21)]:
        select(page, code)
        check_layout(page)
        plan = page.request.get(urljoin(url, f"plans/{code}.json")).json()
        count = len(plan["steps"])
        if plan["stats"]["grouped"]:
            report = page.request.get(urljoin(url, f"subassembly/{code}.json")).json()
            count += report["original"]["operations"]
        assert page.input_value("#timeline") == "0"
        assert page.locator("#scale i").count() == max(0, count - 1)
        if count:
            assert page.locator("#steps button").count() == count
            assert page.locator("#play").is_enabled()
            scrub(page, 500)
            assert abs(float(page.inner_text("#travel")) - plan["steps"][0]["distance"] / 2) < .006
            if code == "07":
                assert "子装配" in page.inner_text("#operation")
                assert "组内" in page.inner_text("#evidence")
                page.click("#focus")
                page.screenshot(path=output / "group.png")
                scrub(page, 1450)
                assert "独立工位" in page.inner_text("#stage")
                assert page.inner_text("#turns") == "1.00" and page.inner_text("#travel") == "0.40"
            if code == "10":
                scrub(page, 8800)
                assert page.inner_text("#turns") == "1.00" and "不计拆出" in page.inner_text("#evidence")
                scrub(page, 9600)
                assert page.inner_text("#travel") == page.inner_text("#turns") == "0.00"
        if page.locator("#mode").is_hidden():
            modes[0] += 1
            assert plan["single_complete"]
        else:
            modes[1 if count else 2] += 1
            if count:
                page.click("#inspect")
            assert page.locator("#steps button").count() == len(plan["blocked"]) + plan["stats"]["grouped"]
            assert page.locator("#play").is_disabled()
            assert page.locator("#reverse").is_disabled()
            assert page.locator("#timeline").is_disabled()
            page.locator("#steps button").last.click()
            assert page.inner_text("#scope") in ("阻挡记录", "分离依据")
            assert page.inner_text("#travel") == "0.00"
            assert page.inner_text("#status") == "原位检查"
            if code == "02":
                assert "内部找到同一点" in page.inner_text("#evidence")
            if count:
                page.click("#planned")
                assert page.locator("#steps button").count() == count
                assert page.locator("#play").is_enabled()
        if code in ("02", "03", "16", "19"):
            page.screenshot(path=output / f"{code}.png")
    assert modes == [3, 11, 6], modes
    stations(page, url, output)
    page.goto(urljoin(url, "?case=02&part=12"))
    page.wait_for_selector('#viewport[aria-busy="false"]')
    assert "#12" in page.inner_text("#operation") and "0.375" in page.inner_text("#evidence")
    page.goto(urljoin(url, "?case=19&assembly=5.5"))
    page.wait_for_selector('#viewport[aria-busy="false"]')
    assert "斜轴" in page.inner_text("#detail") and page.inner_text("#sequence") == "装配顺序"
    page.screenshot(path=output / "arm.png")
    page.goto(urljoin(url, "?case=11&assembly=10.65"))
    page.wait_for_selector('#viewport[aria-busy="false"]')
    assert page.inner_text("#sequence") == "装配顺序" and page.input_value("#timeline") == "10650"
    page.screenshot(path=output / "assembly-link.png")
    page.route("**/meshes/04.bin", lambda route: route.abort())
    page.select_option("#cases", "04")
    page.wait_for_selector("#error")
    assert page.input_value("#cases") == "11"
    assert page.locator("#viewport").get_attribute("aria-busy") == "false"
    select(page, "10")
    page.unroute("**/meshes/04.bin")
    page.goto(urljoin(url, "gallery.html"))
    assert page.locator('a[href="./?case=11"]').count()
    for state, count in [("逐件完成", 3), ("含组移出全部", 6), ("部分移出", 5), ("起步受阻", 6)]:
        page.locator(f'button[data-s="{state}"]').click()
        assert page.locator("article:visible").count() == count
    page.locator('button[data-s="全部"]').click()
    assert page.locator("article:visible").count() == 20
    page.locator('a[href="./?case=11"]').first.click()
    page.wait_for_selector('#viewport[aria-busy="false"]')
    assert page.input_value("#cases") == "11"
    for width in (1024, 821, 760, 390, 320):
        page.set_viewport_size(dict(width=width, height=800))
        select(page, "16" if width == 320 else "11")
        check_layout(page)
        page.screenshot(path=output / f"layout-{width}.png", full_page=True)


if __name__ == "__main__":
    from playwright.sync_api import sync_playwright

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="http://localhost:8083/")
    parser.add_argument("--output", type=Path, default=Path("target/grabcad-checks"))
    args = parser.parse_args()
    args.output.mkdir(exist_ok=True, parents=True)
    errors = []
    with sync_playwright() as pw:
        browser = pw.chromium.launch(args=["--enable-unsafe-swiftshader"])
        page = browser.new_page(viewport=dict(width=1184, height=908))
        page.on("pageerror", lambda error: errors.append(str(error)))
        page.set_default_timeout(12000)
        exercise(page, args.url, args.output)
        browser.close()
    assert not errors, errors
    print("20 GrabCAD samples, playback modes and responsive controls passed")
