#!/bin/sh
# sh tools/bench.sh BOX3D [RUNS] [SCENE...]
#
# Times bbox3d against Box3D, and writes `site/results.tsv`: the commits, the machine, and then each scene, Box3D's time and ours.
#
# The scenes are those of Box3D's own benchmarks that bbox3d can play, in their full size, and a shower of single bodies in place
# of the rain of ragdolls. Both sides play the same file with the same calls (tools/oracle/scene.h), on one thread, and have to end
# with the same bits. The first step is left out, as Box3D's benchmark does. Both are built as fast as their compilers can make
# them, for x86-64-v3: Box3D with full LTO, which its own build leaves out, and ours as `blood build --release` does, without LTO, which
# makes it faster than either kind of it. They run by turns, RUNS times (5), and of each scene the fastest counts. Needs Clang, LLD, and
# blood on PATH.
#
# With THREADS=8 both make each step with 8 threads, on all processors, and nothing is written to `site`. How often memory was asked for is of the
# calling thread alone then, and says nothing.
#
# With a SCENE or more, only those are played, in the small size that tools/parity.sh uses, and nothing is written to `site`:
# to see that it all works.
set -eu
[ $# -ge 1 ] || { echo "usage: sh tools/bench.sh BOX3D [RUNS] [SCENE...]" >&2; exit 2; }
box3d=$(cd "$1" && pwd -P)
runs=${2:-5}
case $runs in '' | 0 | *[!0-9]*) echo "bench.sh: RUNS is a number from 1 on, not $runs" >&2; exit 2 ;; esac
[ $# -lt 2 ] || shift
shift
cd "$(dirname "$0")/.."
# What is published has to be of a commit.
[ $# -gt 0 ] || git diff --quiet HEAD -- pkg tools || { echo "bench.sh: pkg or tools have changes that are not committed" >&2; exit 1; }
threads=${THREADS:-1}
case $threads in '' | 0 | *[!0-9]*) echo "bench.sh: THREADS is a number from 1 on, not $threads" >&2; exit 2 ;; esac
export THREADS=$threads BLOOD_THREADS=$threads
mkdir -p target/bench
out=$PWD/target/bench
exe=
windows=
case $(uname -s) in MINGW* | MSYS*) windows=1 out=$(cygpath -m "$out") box3d=$(cygpath -m "$box3d") exe=.exe ;; esac
blood=$(command -v blood || command -v blood.exe)

for which in scenes fast; do sh tools/oracle/build.sh "$box3d" "$out" $which; done
"$blood" build bbox3d_bench.main --opt 3 --lto off -o "$out/bbox3d-bench$exe" > "$out/build.txt" 2>&1 || { cat "$out/build.txt" >&2; exit 1; }

rm -f "$out"/*.scene "$out"/theirs.*.tsv "$out"/ours.*.tsv
write=$out/scenes
if [ $# = 0 ]; then
    write=$out/scenes-large
    set -- $("$write" list | tr -d '\r' | cut -d ' ' -f 1)
fi
for name in "$@"; do "$write" write "$name" 1 "$out/$name.scene"; done
for name in "$@"; do set -- "$@" "$out/$name.scene"; shift; done

# All on one processor, unless there are threads, and before all else that wants it: to be moved from one to another costs more than some differences.
if [ "$windows" ]; then
    powershell.exe -NoProfile -Command "\$p = Get-Process -Id $(cat /proc/$$/winpid); if ($threads -eq 1) { \$p.ProcessorAffinity = 0x400 }; \$p.PriorityClass = 'High'"
else
    [ "$threads" != 1 ] || taskset -pc 2 $$ > /dev/null
    # Only who may do so can go first.
    renice -n -10 -p $$ > /dev/null 2>&1 || echo "bench.sh: without high priority" >&2
fi
n=0
while [ $n -lt "$runs" ]; do
    n=$((n + 1))
    echo "run $n of $runs" >&2
    # Who goes first changes, so that what the first one leaves behind does not always help the same side.
    if [ $((n % 2)) = 0 ]; then sides="theirs ours"; else sides="ours theirs"; fi
    for side in $sides; do
        if [ $side = theirs ]; then "$out/oracle-fast" bench "$@"; else "$out/bbox3d-bench" --threads "$threads" "$@"; fi > "$out/$side.$n.tsv"
    done
done

# Both print the same lines in the same order: a scene, a time, how often memory was asked for, and what was done, which must
# be the same.
awk -F '\t' '
    function fail(why) { print "bench.sh: " why > "/dev/stderr"; bad = 1; exit 1 }
    FNR == 1 { files++ }
    {
        sub(/\r$/, "")
        side = FILENAME ~ /ours\.[0-9]+\.tsv$/
        if (NF != 4) fail("cannot read: " $0)
        if ((FNR in names) && names[FNR] != $1) fail("not the same: " names[FNR] " and " $1)
        if ((FNR in works) && works[FNR] != $4) fail("not the same in " $1 ": " works[FNR] " and " $4)
        names[FNR] = $1; works[FNR] = $4; allocations[FNR, side] = $3; lines[side]++
        if (!((FNR, side) in best) || $2 < best[FNR, side]) best[FNR, side] = $2
        if (FNR > count) count = FNR
    }
    END {
        if (bad) exit 1
        if (count == 0 || lines[0] != lines[1] || lines[0] * 2 != files * count) fail("not every scene was timed on both sides")
        print "what\tbox3d ns\tbbox3d ns"
        for (i = 1; i <= count; i++) { label = names[i]; gsub(/-/, " ", label); printf "%s\t%.0f\t%.0f\n", label, best[i, 0], best[i, 1] }
        # How often the steps that were timed asked for memory. In four columns, so that nobody takes it for a time.
        for (i = 1; i <= count; i++) { label = names[i]; gsub(/-/, " ", label); printf "allocations\t%s\t%d\t%d\n", label, allocations[i, 0], allocations[i, 1] }
    }
' "$out"/theirs.*.tsv "$out"/ours.*.tsv > "$out/table.tsv"
ours=$(git rev-parse HEAD)
theirs=$(git -C "$box3d" rev-parse HEAD)
{
    printf 'bbox3d\t%s\n' "$ours"
    printf 'box3d\t%s\n' "$theirs"
    printf 'machine\t%s, %s\n' "$(sed -n 's/^model name.*: *//p' /proc/cpuinfo | head -1 | sed 's/ *$//')" "$(uname -s | sed 's/^\(MINGW\|MSYS\).*/Windows/')"
    printf 'runs\t%s\n' "$runs"
    [ "$threads" = 1 ] || printf 'threads\t%s\n' "$threads"
    cat "$out/table.tsv"
} > "$out/results.tsv"
if [ "$write" = "$out/scenes-large" ] && [ "$threads" = 1 ]; then
    mkdir -p site
    cp "$out/results.tsv" site/results.tsv
fi
awk -F '\t' 'NF == 3 && $1 != "what" { printf "%-24s %10.2f ms %10.2f ms  %5.2fx\n", $1, $2 / 1e6, $3 / 1e6, $2 / ($3 ? $3 : 1) }
    $1 == "allocations" { printf "%-24s %10d    %10d     allocations\n", $2, $3, $4 }' "$out/results.tsv"
