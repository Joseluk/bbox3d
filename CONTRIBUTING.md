# Contributing to bbox3d

Issues and pull requests are welcome. For a large change, please open an issue first. Everyone here follows the
[code of conduct](CODE_OF_CONDUCT.md), and security problems go in [a private report](SECURITY.md).

## Build and test

You need [Blood 0.0.22](https://github.com/anomalyco/blood#get-started) or later.

```sh
blood test --release      # while you work
blood check && blood lint # before you commit
```

On Linux, Blood links with Clang 16 or later: `sudo apt install clang lld` on Debian and Ubuntu. On Windows it needs
Clang and the Visual Studio Build Tools, as [its guide](https://github.com/anomalyco/blood/blob/HEAD/docs/windows-bootstrap.md#install-it) says.

## Follow Box3D

bbox3d must give the same bits as Box3D. So the arithmetic is Box3D's, operation by operation and in the same order:
no algebra, no fused multiply and add where C has two operations, the same constants, the same order of loops. A
change that makes a result differ is a bug, even if the new result looks better.

With Clang and a checkout of Box3D, this compares both in every case and scene:

```sh
git clone https://github.com/erincatto/box3d ../box3d
git -C ../box3d checkout 804557eb957ae77454c33f09b34a23bd4ffb0708
sh tools/parity.sh ../box3d
```

To add a case, see `tools/oracle/cases.h`, and for scenes `tools/oracle/scenes/main.c`.

## The page and the pictures

The page in `site/`, the pictures in `assets/` and the Performance part of the README are made by one command. It
needs Python 3, and Chrome for the PNG images:

```sh
python tools/report.py
```

Do not edit what it makes: edit `tools/`. All times come from `site/results.tsv`, and only measured ones go there.

## Guidelines

- Write code, comments, commits and documentation in English.
- Follow the [Blood style guide](https://github.com/anomalyco/blood/blob/HEAD/docs/blood-style.md).
- Add a test for each behavior you add or fix.
- When you port code or tests, say where they come from.

By contributing, you agree to license your work under the [MIT License](LICENSE).
