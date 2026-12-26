"""What `tools/bench.sh` measured, as the page, the README and the cards tell it.

`site/results.tsv` has the shape of bgpu's: first what was measured and where, a name and a value on each line (`bbox3d`
and `box3d` are commits, then `machine` and `runs`), and then a line for each thing timed: what it is, Box3D's
nanoseconds and ours. Without the file, or without any time in it, nothing is said about speed.
"""
import math
import pathlib
import re

ROOT = pathlib.Path(__file__).resolve().parent.parent
SITE = ROOT / "site"
# What a line of the results is called, where its own name is not the one to show.
LABELS = {}


def read_results():
    """What was measured and where, and then the rows: a label, Box3D's nanoseconds and ours."""
    path = SITE / "results.tsv"
    lines = [line.split("\t") for line in path.read_text(encoding="utf-8").splitlines()] if path.exists() else []
    about = dict(line for line in lines if len(line) == 2)
    rows = [(LABELS.get(line[0], line[0]), int(line[1]), int(line[2])) for line in lines if len(line) == 3 and line[0] != "what"]
    return about, rows


def revision():
    """The revision of Box3D that the package says it is a port of."""
    text = (ROOT / "pkg/bbox3d/lib.blood").read_text(encoding="utf-8")
    return re.search(r'BOX3D_REVISION: str = "([0-9a-f]{40})"', text)[1]


def time_text(ns):
    """Three digits, whatever the size."""
    unit = "ns"
    for larger in ("µs", "ms", "s"):
        if ns >= 999.5:
            ns, unit = ns / 1000, larger
    return f"{ns:.{0 if ns >= 99.95 or unit == 'ns' else 1 if ns >= 9.995 else 2}f} {unit}"


def ratio_text(r):
    # Never rounded up: 1.99 is not 2.0.
    return f"{int(r * 10) / 10:.1f}×"


def difference(theirs, ours):
    r = theirs / ours
    # What is closer than this is noise.
    if 0.95 < r < 1.05:
        return "the same"
    # Never rounded in favor of bbox3d.
    if 1 < r < 1.1:
        return f"{int(100 * (r - 1))}% faster"
    return f"{ratio_text(r)} faster" if r > 1 else f"{math.ceil(100 * (1 / r - 1))}% slower"


def machine_text(about):
    return about.get("machine", "").split(" 8-Core")[0].replace("AMD ", "")


def method_text(about):
    """Where and how it was timed, from what the file says of it."""
    runs = f"fastest of {about['runs']} runs" if "runs" in about else ""
    return " · ".join(t for t in (machine_text(about), "one thread", runs) if t)
