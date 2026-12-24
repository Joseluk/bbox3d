#!/bin/sh
# sh tools/parity.sh BOX3D [CASE...]
#
# Compares bbox3d with Box3D, bit for bit: builds both, gives them the same inputs, and compares all that comes out.
# A case is a function that is called with random inputs (tools/oracle/cases.h), or a scene that is played step by step
# (tools/oracle/scenes/main.c). Each scene is also recorded by both sides, and both play both recordings (tools/oracle/recording.sh).
# BOX3D is a checkout of the revision that pkg/bbox3d/lib.blood names. With no CASE it runs every one. Needs Clang, and
# blood on PATH. With THREADS=8 our worlds step the scenes with 8 threads. What is written goes to target/parity: of a case
# that differs, it is left there.
set -eu
[ $# -ge 1 ] || { echo "usage: sh tools/parity.sh BOX3D [CASE...]" >&2; exit 2; }
box3d=$(cd "$1" && pwd -P)
shift
cd "$(dirname "$0")/.."
mkdir -p target/parity
out=$PWD/target/parity
exe=
case $(uname -s) in MINGW* | MSYS*) out=$(cygpath -m "$out") exe=.exe ;; esac
# As many threads as were asked for, however many processors there are.
export BLOOD_THREADS="${THREADS:-${BLOOD_THREADS:-0}}"
blood=$(command -v blood || command -v blood.exe)

# The builds of Box3D for each kind of processor, and ours, at the same time.
pids=
for which in avx2 sse2 scalar scenes; do
    JOBS=2 sh tools/oracle/build.sh "$box3d" "$out" $which &
    pids="$pids $!"
done
"$blood" build bbox3d_parity.main --release -o "$out/bbox3d-parity$exe" > "$out/build.txt" 2>&1 || { cat "$out/build.txt" >&2; wait; exit 1; }
for pid in $pids; do wait "$pid"; done
for which in avx2 sse2 scalar; do "$out/oracle-$which" about; done

"$out/oracle-avx2" cases | tr -d '\r' > "$out/theirs.txt"
"$out/bbox3d-parity" cases | tr -d '\r' > "$out/ours.txt"
cut -d ' ' -f 1 "$out/theirs.txt" | diff - "$out/ours.txt" > "$out/diff.txt" || {
    echo "parity.sh: the two sides do not have the same cases, in the same order (< Box3D's, > ours):" >&2
    cat "$out/diff.txt" >&2
    exit 1
}
# Each line: the name, how many seeds, how many inputs, and which of Box3D's builds to compare. A scene has only its steps.
{
    awk '{ print $1, $3, $2, $4 }' "$out/theirs.txt"
    "$out/scenes" list | tr -d '\r' | awk '{ print $1, $2, "scene", "sse2,scalar" }'
} > "$out/cases.txt"
for name in "$@"; do
    grep -q "^$name " "$out/cases.txt" || { echo "parity.sh: no case is called $name" >&2; exit 2; }
done

# Each seed by itself, and ${JOBS:-4} at a time.
rm -f "$out"/*.said "$out"/*.same
awk -v wanted=" $* " '
    wanted == "  " || index(wanted, " " $1 " ") { for (seed = 1; seed <= $2; seed++) print $1, seed, $3, $4 }
' "$out/cases.txt" > "$out/jobs.txt"
failed=
xargs -P "${JOBS:-4}" -L 1 sh tools/oracle/case.sh "$out" < "$out/jobs.txt" || failed=1
while read -r name seed rest; do
    [ -s "$out/$name.$seed.same" ] || { echo "It differs, or was not compared: $name, seed $seed" >&2; failed=1; }
done < "$out/jobs.txt"
[ -z "$failed" ] || exit 1
cat "$out"/*.same | awk '{ inputs += $1; values += $5 }
    END {
        if (values == 0) { print "parity.sh: nothing was compared"; exit 1 }
        printf "bbox3d is the same as Box3D in %.0f values, of %.0f inputs.\n", values, inputs
    }'
