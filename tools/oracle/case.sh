#!/bin/sh
# sh tools/oracle/case.sh OUT NAME SEED COUNT BUILDS
#
# One case with one seed, for tools/parity.sh: what is built is in OUT. COUNT is `scene` for a scene. Box3D's other BUILDS
# are compared with its avx2 when SEED is 1. What it found goes to OUT/NAME.SEED.said, and it fails if anything differs.
# The files of what differs are left there.
set -eu
out=$1 name=$2 seed=$3 count=$4 builds=$5
file=$out/$name.$seed
failed=0

# run PROGRAM FILE [OPTION...]: what one side makes of it. The options are for scenes.
run() {
    program=$1 to=$2
    shift 2
    if [ "$count" = scene ]; then "$program" "$@" play "$file.scene" "$to"; else "$program" run "$name" "$seed" "$count" "$to"; fi
}
# same TITLE THEIRS OURS
same() {
    if "$out/oracle-avx2" compare "$2" "$3" > "$file.now"; then
        echo "$1: $(tr -d '\r' < "$file.now")"
    else
        echo "$1: DIFFERENT"
        cat "$file.now"
        failed=1
        return 1
    fi
}
{
    [ "$count" != scene ] || "$out/scenes" write "$name" "$seed" "$file.scene"
    run "$out/oracle-avx2" "$file.box3d"
    if [ "$seed" = 1 ]; then
        # Once: what Box3D says does not depend on the processor.
        for which in $(echo "$builds" | tr , ' '); do
            run "$out/oracle-$which" "$file.$which"
            same "$name, Box3D's own builds, avx2 and $which" "$file.box3d" "$file.$which" && rm "$file.$which"
        done
    fi
    # Where ours stops halfway, what it wrote until then tells more than that it did.
    run "$out/bbox3d-parity" "$file.bbox3d" --threads "${THREADS:-1}" || { echo "$name, seed $seed: bbox3d-parity failed"; failed=1; }
    if same "$name, seed $seed" "$file.box3d" "$file.bbox3d"; then
        cp "$file.now" "$file.same"
        # And one bit changed is seen, or none of this means anything.
        if [ "$seed" = 1 ]; then
            "$out/oracle-avx2" spoil "$file.bbox3d" "$file.spoiled"
            if "$out/oracle-avx2" compare "$file.box3d" "$file.spoiled" > /dev/null; then
                echo "$name: a bit was changed, and it was not seen"
                failed=1
            fi
            rm "$file.spoiled"
        fi
        # Its recordings, once it is known that the scene itself is the same.
        [ "$count" != scene ] || sh tools/oracle/recording.sh "$out" "$name" "$seed" || { failed=1; rm -f "$file.same"; }
    fi
    [ $failed = 1 ] || rm -f "$file.box3d" "$file.bbox3d" "$file.scene"
    rm -f "$file.now"
} > "$file.said" 2>&1 || failed=1
cat "$file.said"
exit $failed
