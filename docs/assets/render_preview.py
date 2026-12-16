"""Render the README preview image from a real `ftm diff --html-out` report.

Not part of the package. Needs Playwright and Pillow (`pip install playwright pillow`) and
Microsoft Edge or Chromium. Run from the repository root:

    ftm diff tests/fixtures/sitl_hover.bin examples/logs/sitl_hover_gps_dropout.bin \
        --battery-profile lipo-4s --report-only --html-out runs/diff.html
    python docs/assets/render_preview.py runs/diff.html docs/assets/scorecard-diff-preview.png

The image is the top of the report (verdict, gate tiles and gate table), cropped at the end of
the gate table, captured at 2x device scale and reduced to a 256-colour palette.
"""
from __future__ import annotations

import argparse
import io
from pathlib import Path

from PIL import Image
from playwright.sync_api import sync_playwright


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("html", type=Path, help="diff report written by ftm diff --html-out")
    parser.add_argument("png", type=Path, help="where the preview image is written")
    parser.add_argument("--width", type=int, default=1200, help="viewport width in CSS pixels")
    parser.add_argument("--scale", type=float, default=2.0, help="device scale factor")
    parser.add_argument("--channel", default="msedge", help="Playwright browser channel ('' for bundled Chromium)")
    args = parser.parse_args()

    with sync_playwright() as p:
        browser = p.chromium.launch(channel=args.channel or None)
        page = browser.new_page(viewport={"width": args.width, "height": 900}, device_scale_factor=args.scale)
        page.goto(args.html.resolve().as_uri())
        page.wait_for_load_state("load")
        # From the top of the page to the bottom of the first card (the gate table), plus a margin.
        bottom = page.evaluate("Math.ceil(document.querySelector('section.card').getBoundingClientRect().bottom)")
        page.set_viewport_size({"width": args.width, "height": bottom + 24})
        raw = page.screenshot(clip={"x": 0, "y": 0, "width": args.width, "height": bottom + 24})
        browser.close()

    image = Image.open(io.BytesIO(raw)).convert("RGB")
    image = image.quantize(colors=256, method=Image.Quantize.MEDIANCUT, dither=Image.Dither.NONE)
    args.png.parent.mkdir(parents=True, exist_ok=True)
    image.save(args.png, optimize=True)
    print(f"{args.png}: {image.width}x{image.height}, {args.png.stat().st_size:,} bytes")


if __name__ == "__main__":
    main()
