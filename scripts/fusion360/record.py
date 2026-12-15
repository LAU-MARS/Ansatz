"""Record deterministic 30 fps shots from the local WebAssembly viewer."""

import argparse
from pathlib import Path
import subprocess

from playwright.sync_api import sync_playwright


def record(folder, channel):
    html = (folder / "index.html").resolve()
    with sync_playwright() as pl:
        browser = pl.chromium.launch(channel=channel, headless=True, args=["--enable-unsafe-swiftshader"])
        page = browser.new_page(viewport={"width": 1440, "height": 860})
        page.goto(html.as_uri() + "?manual=1")
        page.wait_for_function("typeof window.driveFrame === 'function'")
        page.add_style_tag(content="*{transition:none!important} #play{visibility:hidden}")
        with subprocess.Popen([
            "ffmpeg", "-loglevel", "error", "-y", "-f", "image2pipe", "-framerate", "30",
            "-vcodec", "png", "-i", "-", "-an", "-c:v", "libx264", "-pix_fmt", "yuv420p",
            "-crf", "16", "-movflags", "+faststart", str(folder / "motion.mp4"),
        ], stdin=subprocess.PIPE) as encoder:
            for name, count in [("gears", 180), ("isolate", 180), ("door", 120)]:
                print(name, flush=True)
                page.locator("#" + name).click()
                page.mouse.move(0, 0)
                for n in range(count):
                    if not page.evaluate("n => window.driveFrame(n)", n):
                        raise ValueError(f"Solve failed at {name} frame {n}")
                    encoder.stdin.write(page.screenshot())
            encoder.stdin.close()
            if encoder.wait():
                raise RuntimeError("Cannot encode motion.mp4")
        browser.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--channel", default="chrome")
    args = parser.parse_args()
    record(args.folder, args.channel)
