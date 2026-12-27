"""Render the installed demo and capture a GIF of the actual browser replay.

Extra tools for maintainers are Playwright, Chromium and FFmpeg. This script
also exercises the report offline before creating the README preview.
"""

from __future__ import annotations

import argparse
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory

from playwright.sync_api import sync_playwright

from qddstop.cli import main

DOCS = Path(__file__).resolve().parents[1] / "docs"


def preview(chrome: str | None) -> None:
    with TemporaryDirectory() as output, sync_playwright() as p:
        work = Path(output)
        if main(["demo", "--out", output]) != 0:
            raise SystemExit("demo failed")
        report = work / "report.html"
        browser = p.chromium.launch(executable_path=chrome)
        page = browser.new_page(viewport={"width": 1100, "height": 780}, offline=True)
        errors = []
        page.on("pageerror", lambda e: errors.append(e))
        page.goto(report.as_uri())
        page.wait_for_function("typeof window.qddstopSeek === 'function'")
        assert page.locator(".lane").count() == 3
        assert page.locator("#heat tr").count() == 7
        page.locator("#probe").select_option("1")
        assert "16.0" in page.locator(".numeric").first.inner_text()
        page.locator("#probe").select_option("0")
        page.locator("#play").click()
        page.wait_for_timeout(120)
        assert page.locator("#play").get_attribute("aria-label") == "Pause replay"
        page.evaluate("window.qddstopSeek(0.7)")
        assert "53.3" in page.locator(".numeric").first.inner_text()
        page.set_viewport_size({"width": 390, "height": 900})
        assert page.evaluate("document.body.scrollWidth<=innerWidth")
        page.set_viewport_size({"width": 1100, "height": 780})
        page.wait_for_timeout(100)
        view = page.locator(".viewer").bounding_box()
        clip = {"x": 0, "y": 0, "width": 1100, "height": round(view["y"] + view["height"] + 8)}
        # Show the final comparison first, then replay at a tenth of real speed.
        frames = [0.7] * 12 + [i / 150 for i in range(106)]
        for i, t in enumerate(frames):
            page.evaluate("t=>window.qddstopSeek(t)", t)
            page.screenshot(path=str(work / f"{i:03}.png"), clip=clip)
        browser.close()
        assert not errors, errors
        subprocess.run(
            [
                "ffmpeg",
                "-hide_banner",
                "-loglevel",
                "error",
                "-y",
                "-framerate",
                "15",
                "-i",
                str(work / "%03d.png"),
                "-filter_complex",
                "split[a][b];[a]palettegen=max_colors=192[p];[b][p]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle",
                "-loop",
                "0",
                str(DOCS / "replay.gif"),
            ],
            check=True,
        )
        (DOCS / "openarm.html").write_bytes(report.read_bytes())


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--chrome", help="optional local Chromium executable")
    preview(parser.parse_args().chrome)
