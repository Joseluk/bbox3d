#!/bin/sh
# sh tools/oracle/recording.sh OUT NAME SEED
#
# The recordings of one scene, for tools/parity.sh: what is built is in OUT, and the scene in OUT/NAME.SEED.scene. Each side records it, from its beginning and
# from two steps in its middle. The two recordings have to be the same, and each side has to play both to the same bits. Before that ours plays the scene in
# two worlds, and saves one and goes back to it at random steps. Prints what was compared, and fails if anything differs. What was the same is added to
# OUT/NAME.SEED.same too. With THREADS in the environment ours makes its steps with so many threads.
set -eu
out=$1 name=$2 seed=$3
file=$out/$name.$seed
threads=${THREADS:-1}
"$out/bbox3d-parity" --threads "$threads" saved "$file.scene" "$seed" 2>&1
steps=$(grep -c '^step ' "$file.scene")
for from in 0 $((steps / 3)) $((steps * 3 / 4)); do
    "$out/oracle-avx2" record "$file.scene" "$file.theirs" $from
    "$out/bbox3d-parity" --threads "$threads" record "$file.scene" "$file.ours" $from
    "$out/bbox3d-parity" same "$file.theirs" "$file.ours"
    for made in theirs ours; do
        "$out/oracle-avx2" replay "$file.$made" "$file.$made.box3d"
        "$out/bbox3d-parity" --threads "$threads" replay "$file.$made" "$file.$made.bbox3d"
        "$out/oracle-avx2" compare "$file.$made.box3d" "$file.$made.bbox3d" > "$file.now" || {
            echo "$name, seed $seed, recorded from step $from, $made: DIFFERENT"
            cat "$file.now"
            exit 1
        }
        echo "$name, seed $seed, recorded from step $from, $made: $(tr -d '\r' < "$file.now")"
        cat "$file.now" >> "$file.same"
        rm "$file.$made.box3d" "$file.$made.bbox3d"
    done
    rm "$file.theirs" "$file.ours"
done
rm -f "$file.now"
