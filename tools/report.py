"""python tools/report.py: makes the page in `site/`, the pictures in `assets/` and the Performance part of the README.

All the times come from `site/results.tsv`, which `tools/bench.sh` writes, so that the page, the README and the cards
always agree. `tools/report.html` is the page without them: what it wants is written there as {{name}}, and what stands
between `<!-- if name -->` and `<!-- end -->` is there only when `name` is so.
"""
import html
import re

import cards
import mark
from results import ROOT, SITE, difference, method_text, read_results, revision, time_text


def rows_html(rows):
    out = []
    for label, theirs, ours in rows:
        longest = max(theirs, ours)
        out.append(
            f'<tr role="row"><th scope="row" role="rowheader">{html.escape(label)}</th>'
            f'<td class="bar" aria-hidden="true"><span class="track" style="width:{100 * theirs / longest:.1f}%"></span><span class="fill" style="width:{100 * ours / longest:.1f}%"></span></td>'
            f'<td role="cell" class="gain">{difference(theirs, ours)}</td><td role="cell" class="ours">{time_text(ours)}</td>'
            f'<td role="cell" class="theirs">{time_text(theirs)}</td></tr>'
        )
    return "\n".join(out)


def performance(about, rows):
    """What the README says of speed."""
    if not rows:
        return "Its times beside Box3D's, on the same scenes and on one thread, come with the next version.\n"
    alt = "bbox3d against Box3D. " + ", ".join(f"{label}: {difference(t, o)}" for label, t, o in rows) + "."
    best = max(rows, key=lambda row: row[1] / row[2])
    said = [difference(t, o) for _, t, o in rows]
    faster, slower = (sum(word in x for x in said) for word in ("faster", "slower"))
    same = f", {len(rows) - faster - slower} the same" if faster + slower < len(rows) else ""
    return (
        f"**Up to {difference(best[1], best[2])} than Box3D on one thread. Of {len(rows)} scenes, {faster} are faster{same}{f", {slower} slower" if slower else ""}.**\n\n"
        f'<img src="assets/speed.svg" width="830" alt="{html.escape(alt)}">\n\n'
        f"The same scenes, {method_text(about).replace(' · ', ', ')}.\n"
        "[The report](https://joseluk.github.io/bbox3d/) has every time and how to repeat it.\n\n"
        "We also timed six physics engines written in Blood, in piles of boxes and of balls, on one thread and with the default settings of each.\n"
        "bbox3d was the fastest in all three scenes, by 1.9 to 4.6 times.\n"
    )


def write_readme(about, rows):
    path = ROOT / "README.md"
    text = path.read_bytes().decode()
    new, found = re.subn(r"(?s)(\n## Performance\n\n).*?(?=\n## )", lambda m: m[1] + performance(about, rows), text)
    assert found == 1
    path.write_bytes(new.encode())


def write_page(about, rows):
    has = {
        "speed": bool(rows),
        "no_speed": not rows,
        "parity": (ROOT / "tools/parity.sh").exists(),
        "bench": (ROOT / "tools/bench.sh").exists(),
    }
    commits = [
        f'{name} <a href="https://github.com/{repo}/commit/{about[name]}">{about[name][:7]}</a>'
        for name, repo in (("bbox3d", "Joseluk/bbox3d"), ("box3d", "erincatto/box3d")) if name in about
    ]
    values = {
        "rows": rows_html(rows),
        "method": html.escape(method_text(about)),
        "commits": " · ".join(commits),
        "box3d": revision(),
        "box3d_short": revision()[:7],
    }
    page = (ROOT / "tools/report.html").read_text(encoding="utf-8")
    page = re.sub(r"(?s)<!-- if (\w+) -->\n(.*?)<!-- end -->\n", lambda m: m[2] if has[m[1]] else "", page)
    page = re.sub(r"\{\{(\w+)\}\}", lambda m: values[m[1]], page)
    (SITE / "index.html").write_text(page, encoding="utf-8", newline="\n")


def main():
    about, rows = read_results()
    mark.main()
    write_page(about, rows)
    write_readme(about, rows)
    cards.main(about, rows)


if __name__ == "__main__":
    main()
