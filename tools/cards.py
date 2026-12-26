"""Draws what is shared: the chart of the README, the pictures for X (`assets/bbox3d-*.png`), `site/card.png`, which is
what others show of a link to the page, and `assets/social-preview.png`, the same for the repository.

`tools/report.py` runs it. The times come from `site/results.tsv`, like those of the page: without them there is no
chart. Headless Chrome turns the SVG images into PNG.
"""
import os
import pathlib
import shutil
import subprocess
import tempfile

import ink
import pile
from results import ROOT, SITE, difference, method_text, time_text

LEFT, RIGHT = 96, 1504
ASSETS = ROOT / "assets"


def start(title, height):
    image = ink.Image(1600, height, title, with_smoke=True)
    image.picture(LEFT - 4, 62, 112, SITE / "lockup.svg")
    return image


def end(image, left, right="joseluk.github.io/bbox3d"):
    for x, text in ((LEFT, left), (RIGHT, right)):
        image.text(x, image.height - 54, text, 24, ink.GREY, end=x == RIGHT)
    return image


def cover(height):
    image = start("bbox3d: 3D physics for games, in Blood", height)
    pile.draw(image, 1170, 318 + (height - 840) // 2, 36)
    for i, line in enumerate([["3D physics for games."], [["the fastest"], " in Blood."], [["pure Blood"], ", no FFI."]]):
        image.line(LEFT, 352 + (height - 840) // 2 + i * 84, line, 44)
    image.line(LEFT, height - 170, ["the ", ["same bits"], " as Box3D, after every step."], 44)
    return end(image, "github.com/Joseluk/bbox3d · MIT · pure Blood")


def bits(height):
    image = start("How bbox3d is proven the same as Box3D", height)
    lines = [
        ["a program in ", ["C"], " calls Box3D."],
        ["a program in ", ["Blood"], " calls bbox3d."],
        ["both make the same inputs, and write the bits."],
        ["one bit that differs is a ", ["bug"], "."],
        [["no tolerance"], ", no rounding."],
    ]
    for i, line in enumerate(lines):
        image.line(LEFT, 310 + i * 90, line, 44)
    return end(image, "how it is proven")


def chart(rows, about, with_lockup):
    """A card, or without the lockup a picture for the README."""
    title = "bbox3d against Box3D"
    head, step = (296 if with_lockup else 150), 60
    height = max(900 if with_lockup else 0, head + 150 + step * len(rows))
    image = start(title, height) if with_lockup else ink.Image(1600, height, title, with_smoke=True)
    image.line(LEFT, head - 70, ["the same scenes, ", ["one thread"], ", beside Box3D."], 36)
    bar, width = 508, 480
    image.text(LEFT, head, "scene", 24, ink.DIM)
    image.text(bar, head, "bbox3d", 24, ink.RED_TEXT)
    image.text(bar + width, head, "Box3D (100%)", 24, ink.DIM, end=True)
    image.text(1354, head, "bbox3d", 24, ink.DIM, end=True)
    image.text(RIGHT, head, "Box3D", 24, ink.DIM, end=True)
    for i, (label, theirs, ours) in enumerate(rows):
        y, longest = head + 52 + i * step, max(theirs, ours)
        image.text(LEFT, y, label, min(32, round(390 / (0.6 * len(label)))), ink.WHITE, "bold")
        # The longer of the two fills the track, and a mark is where Box3D ends.
        image.bar(bar, y - 28, width, 36, ours / longest, i + 1, 3)
        image.body.append(f'<rect x="{bar + width * theirs / longest - 2:.1f}" y="{y - 34}" width="3" height="48" fill="{ink.WHITE}"/>')
        image.text(1216, y, difference(theirs, ours), 32, ink.RED_TEXT, end=True)
        image.text(1354, y, time_text(ours), 26, ink.WHITE, "bold", end=True)
        image.text(RIGHT, y, time_text(theirs), 26, ink.DIM, end=True)
    return end(image, method_text(about))


def find_chrome():
    """The environment's CHROME, or the first one there is."""
    names = ["chrome", "google-chrome", "chromium", "chromium-browser"]
    places = [r"C:\Program Files\Google\Chrome\Application\chrome.exe", "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"]
    return os.environ.get("CHROME") or next(filter(None, map(shutil.which, names + places)), None)


def draw_png(image, png, chrome, scratch):
    svg, page = scratch / "card.svg", scratch / "page.html"
    svg.write_text(image.svg(), encoding="utf-8", newline="\n")
    page.write_text(f'<body style="margin:0;background:#0c0c0c"><img src="{svg.as_uri()}" style="display:block">', encoding="utf-8")
    options = ["--headless=new", "--hide-scrollbars", "--no-first-run", "--disable-sync", "--allow-file-access-from-files",
               f"--user-data-dir={scratch / 'chrome'}", "--virtual-time-budget=4000"]
    subprocess.run([chrome, *options, f"--window-size={image.width},{image.height}", f"--screenshot={png}", page.as_uri()],
                   check=True, capture_output=True, timeout=110)
    print(png.relative_to(ROOT))


def write_svg(path, image):
    path.write_text(image.svg(), encoding="utf-8", newline="\n")


def main(about, rows):
    ASSETS.mkdir(exist_ok=True)
    write_svg(ASSETS / "cover.svg", pile.cover())
    write_svg(SITE / "pile.svg", pile.alone())
    speed, speed_png = ASSETS / "speed.svg", ASSETS / "bbox3d-3-speed.png"
    if rows:
        write_svg(speed, chart(rows, about, False))
    else:
        speed.unlink(missing_ok=True)
        speed_png.unlink(missing_ok=True)

    chrome = find_chrome()
    if not chrome:
        print("No Chrome: the PNG images are left as they were. Set CHROME to one.")
        return
    cards = {ASSETS / "bbox3d-1-cover.png": cover(900), ASSETS / "bbox3d-2-same-bits.png": bits(900),
             SITE / "card.png": cover(840), ASSETS / "social-preview.png": cover(800)}
    if rows:
        cards[speed_png] = chart(rows, about, True)
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as scratch:
        for png, image in cards.items():
            draw_png(image, png, chrome, pathlib.Path(scratch))
