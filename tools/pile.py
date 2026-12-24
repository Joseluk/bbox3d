"""Draws the picture of bbox3d: boxes in a pile, with blood. The boxes are placed by hand: nothing here is physics."""
import math

import ink

# What the camera turns around the pile and looks down on it, in radians, and how far it is.
YAW, PITCH, FAR = math.radians(31), math.radians(19), 26.0
# The faces of a cube of side 2: the way each looks, and its corners, going around.
FACES = [
    ((0, 1, 0), [(-1, 1, -1), (-1, 1, 1), (1, 1, 1), (1, 1, -1)]),
    ((0, -1, 0), [(-1, -1, 1), (-1, -1, -1), (1, -1, -1), (1, -1, 1)]),
    ((0, 0, 1), [(-1, 1, 1), (-1, -1, 1), (1, -1, 1), (1, 1, 1)]),
    ((0, 0, -1), [(1, 1, -1), (1, -1, -1), (-1, -1, -1), (-1, 1, -1)]),
    ((1, 0, 0), [(1, 1, 1), (1, -1, 1), (1, -1, -1), (1, 1, -1)]),
    ((-1, 0, 0), [(-1, 1, -1), (-1, -1, -1), (-1, -1, 1), (-1, 1, 1)]),
]
# Each box: where its middle is, and how it is turned around x, y and z, in degrees. A side is 2.
BOXES = [
    # A pyramid that was hit at the top.
    (-3.2, 1.0, 0.0, 0, 3, 0), (-1.1, 1.0, 0.1, 0, -4, 0), (1.0, 1.0, -0.1, 0, 2, 0), (3.1, 1.0, 0.0, 0, -2, 0),
    (-2.1, 3.0, 0.1, 0, -3, 0), (0.0, 3.0, -0.1, 0, 5, 0), (2.1, 3.0, 0.0, 0, -2, 0),
    (-1.1, 5.0, 0.0, 0, 4, 0), (1.1, 5.05, 0.1, 0, -9, -5),
    # The one that was at the top, in the air.
    (1.7, 8.0, 0.2, 24, 28, -33),
    # Those that fell before.
    (-6.1, 1.0, 1.4, 0, 38, 0), (5.9, 1.22, 1.6, 0, -18, 14),
]


def turned(p, rx, ry, rz):
    x, y, z = p
    c, s = math.cos(rx), math.sin(rx)
    y, z = c * y - s * z, s * y + c * z
    c, s = math.cos(ry), math.sin(ry)
    x, z = c * x + s * z, c * z - s * x
    c, s = math.cos(rz), math.sin(rz)
    return c * x - s * y, s * x + c * y, z


def seen(p):
    """Where a point is as the camera sees it: right, up and towards the camera."""
    x, y, z = turned((p[0], p[1] - 4, p[2]), 0, -YAW, 0)
    return turned((x, y, z), PITCH, 0, 0)


def draw(image, x, y, scale):
    """`x` and `y` are where the middle of the pile lands, and `scale` how many pixels a unit is there."""

    def point(p):
        a, b, c = seen(p)
        k = scale * FAR / (FAR - c)
        return x + a * k, y - b * k

    def path(points):
        return "M" + "L".join(f"{a:.1f} {b:.1f}" for a, b in points) + "Z"

    u = scale / 40
    cell = max(2, round(3 * u))
    image.body.append(
        f'<pattern id="wet" width="{96 * cell}" height="{96 * cell}" patternUnits="userSpaceOnUse">'
        f'<image width="{96 * cell}" height="{96 * cell}" style="image-rendering:pixelated" href="{ink.blood(96, 96, 3)}"/></pattern>'
        f'<filter id="run" x="-4%" y="-4%" width="108%" height="108%" color-interpolation-filters="sRGB"><feTurbulence type="fractalNoise" baseFrequency="{0.045 / u:.4f} {0.06 / u:.4f}" numOctaves="2" seed="3"/>'
        f'<feDisplacementMap in="SourceGraphic" scale="{4 * u:.2f}" xChannelSelector="R" yChannelSelector="G"/></filter>'
    )
    out = ['<g filter="url(#run)">']

    # The pool under the pile, and the drops around it.
    pool = [(math.cos(a) * (8.0 + 0.8 * math.sin(5 * a) + 0.25 * math.sin(11 * a)), 0.0, 0.8 + math.sin(a) * (3.0 + 0.5 * math.sin(7 * a)))
            for a in (i * math.tau / 72 for i in range(72))]
    out.append(f'<path d="{path(map(point, pool))}" fill="#3a0a13"/>')
    for a, b, r in [(-9.4, 2.2, 0.34), (-8.6, 4.0, 0.16), (8.9, 3.4, 0.4), (9.7, 1.2, 0.18), (-2.0, 5.4, 0.22), (3.4, 5.0, 0.13), (-4.6, 4.9, 0.3)]:
        px, py = point((a, 0, b))
        out.append(f'<ellipse cx="{px:.1f}" cy="{py:.1f}" rx="{r * scale:.1f}" ry="{r * scale * 0.42:.1f}" fill="#8a1023"/>')

    def cube(box):
        cx, cy, cz, *angles = box
        angles = [math.radians(v) for v in angles]
        for normal, corners in FACES:
            n = turned(normal, *angles)
            world = [tuple(o + d for o, d in zip((cx, cy, cz), turned(c, *angles))) for c in corners]
            middle = seen(tuple(sum(v) / 4 for v in zip(*world)))
            a, b, c = seen((n[0], n[1] + 4, n[2]))
            # A face that looks away from the camera is not seen.
            if -a * middle[0] - b * middle[1] + c * (FAR - middle[2]) <= 0:
                continue
            # The light comes from above, a little from the left and the front.
            light = -0.25 * n[0] + 0.85 * n[1] + 0.46 * n[2]
            base, wet = ("#b5162e", "1") if light > 0.65 else ("#7c1022", "0.75") if light > 0.3 else ("#450b16", "0.45")
            d = path(map(point, world))
            out.append(f'<path d="{d}" fill="{base}"/><path d="{d}" fill="url(#wet)" opacity="{wet}" stroke="{ink.BLACK}" stroke-width="{3.2 * u:.1f}" stroke-linejoin="round"/>')

    def drip(box, along, length, width):
        """Blood that runs down from the lower front edge of a box."""
        cx, cy, cz, _, ry, _ = box
        a, b, c = turned((along, -1, 1), 0, math.radians(ry), 0)
        px, py = point((cx + a, cy + b, cz + c))
        w, h = width * u, length * u
        out.append(
            f'<path fill="{ink.RED}" d="M{px - 2.4 * w:.1f} {py - 2 * u:.1f}C{px - w:.1f} {py:.1f} {px - w / 2:.1f} {py + w:.1f} {px - w / 2:.1f} {py + 2 * w:.1f}'
            f'L{px - w / 2:.1f} {py + h - w:.1f}C{px - w:.1f} {py + h:.1f} {px - w:.1f} {py + h + 1.3 * w:.1f} {px:.1f} {py + h + 1.3 * w:.1f}'
            f'C{px + w:.1f} {py + h + 1.3 * w:.1f} {px + w:.1f} {py + h:.1f} {px + w / 2:.1f} {py + h - w:.1f}L{px + w / 2:.1f} {py + 2 * w:.1f}'
            f'C{px + w / 2:.1f} {py + w:.1f} {px + w:.1f} {py:.1f} {px + 2.4 * w:.1f} {py - 2 * u:.1f}Z"/>'
        )

    # Far boxes first, so that near ones cover them. Each drips as soon as it is drawn: what is below covers the rest.
    drips = {4: [(-0.45, 42, 7)], 5: [(0.5, 64, 8), (-0.6, 24, 6)], 6: [(0.15, 36, 6)], 7: [(-0.3, 56, 8)], 8: [(0.55, 30, 6)],
             9: [(-0.5, 70, 8), (0.4, 30, 6)], 0: [(0.3, 14, 6)], 3: [(-0.2, 18, 7)]}
    order = sorted(range(len(BOXES)), key=lambda i: (BOXES[i][1] > 7, BOXES[i][1] // 2, seen(BOXES[i][:3])[2]))
    for i in order:
        cube(BOXES[i])
        for d in drips.get(i, []):
            drip(BOXES[i], *d)
    out.append("</g>")
    image.body.append("".join(out))


def cover():
    """The picture at the head of the README."""
    image = ink.Image(1280, 520, "bbox3d: boxes in a pile, with blood", with_smoke=True)
    image.picture(70, 182, 156, ink.ROOT / "site/lockup.svg")
    draw(image, 938, 262, 37)
    return image


def alone():
    """The pile without a ground of its own, for the page."""
    image = ink.Image(760, 500, "Boxes in a pile, with blood", ground=False)
    draw(image, 372, 234, 36)
    return image
