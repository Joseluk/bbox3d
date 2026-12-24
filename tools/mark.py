"""Draws the mark of bbox3d, three boxes with blood, and puts it in `site/lockup.svg` and `site/icon.svg`."""
import math
import re

import ink

# Across, a face of a box is this part of its side: the boxes are seen from one corner.
WIDE = math.sqrt(3) / 2
SIDE = 28.6
TOP, LEFT, RIGHT = ink.RED, "#8f1226", "#5c0e1c"
# Where the ink of one face ends and that of the next begins.
GAP = 2.2


def path(points):
    return "M" + "L".join(f"{x:.1f} {y:.1f}" for x, y in points) + "Z"


def box(x, y, angle=0.0):
    """A box whose far corner is at `x` and `y`, turned around its middle by `angle` degrees."""
    s, w = SIDE, SIDE * WIDE
    faces = [
        (LEFT, [(x - w, y + s / 2), (x, y + s), (x, y + 2 * s), (x - w, y + 1.5 * s)]),
        (RIGHT, [(x, y + s), (x + w, y + s / 2), (x + w, y + 1.5 * s), (x, y + 2 * s)]),
        (TOP, [(x, y), (x + w, y + s / 2), (x, y + s), (x - w, y + s / 2)]),
    ]
    turn = f' transform="rotate({angle} {x:.1f} {y + s:.1f})"' if angle else ""
    drawn = "".join(f'<path fill="{fill}" d="{path(points)}"/>' for fill, points in faces)
    return f'<g stroke="{ink.BLACK}" stroke-width="{GAP}" stroke-linejoin="round"{turn}>{drawn}</g>'


def drip(corner, along, slope, length, width):
    """Blood that runs down a face, from the edge that begins at `corner` and goes up or down to the right. `along` is where on it."""
    w = width
    x, y = corner[0] + along * SIDE * WIDE, corner[1] + slope * along * SIDE / 2
    return (
        f'<path fill="{TOP}" transform="translate({x:.1f} {y:.1f}) skewY({slope * 30})" d="M{-1.5 * w:.1f} -1.8H{1.5 * w:.1f}V{GAP / 2}C{w:.1f} {GAP / 2} {w / 2:.1f} {w:.1f} {w / 2:.1f} {1.8 * w:.1f}V{length - w:.1f}'
        f'C{w:.1f} {length:.1f} {w:.1f} {length + 1.2 * w:.1f} 0 {length + 1.2 * w:.1f}C{-w:.1f} {length + 1.2 * w:.1f} {-w:.1f} {length:.1f} {-w / 2:.1f} {length - w:.1f}'
        f'V{1.8 * w:.1f}C{-w / 2:.1f} {w:.1f} {-w:.1f} {GAP / 2} {-1.5 * w:.1f} {GAP / 2}Z"/>'
    )


def mark():
    """It is about 100 wide and 100 high, from 0 on."""
    s, w = SIDE, SIDE * WIDE
    low, middle = 100 - 2 * s, 2 * w

    def lower(x, left, right):
        """One of the two below, with a drip on each face that shows: where, how long and how wide."""
        return box(x, low) + drip((x - w, low + s / 2), left[0], 1, *left[1:]) + drip((x, low + s), right[0], -1, *right[1:])

    return (
        lower(middle - w, (0.46, 14, 5.4), (0.5, 7, 4.2))
        + lower(middle + w, (0.5, 8, 4.4), (0.52, 18, 5.8))
        + box(middle + 1.5, low - 1.42 * s, -14)
    )


def main():
    lockup = ink.ROOT / "site/lockup.svg"
    text, found = re.subn(r'(?s)<g id="mark">.*?</g><!-- mark -->', lambda _: f'<g id="mark">{mark()}</g><!-- mark -->', lockup.read_text(encoding="utf-8"))
    assert found == 1
    lockup.write_text(text, encoding="utf-8", newline="\n")
    icon = f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="-3 -3 106 106" role="img"><title>bbox3d</title>{mark()}</svg>\n'
    (ink.ROOT / "site/icon.svg").write_text(icon, encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
