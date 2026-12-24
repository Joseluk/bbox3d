#!/bin/sh
# sh tools/oracle/build.sh BOX3D OUT [avx2|sse2|scalar|fast|scenes]
#
# Builds Box3D from its checkout, and the oracle with it, as OUT/oracle-WHICH. Needs only a shell and Clang ($CC if set).
# All are what Box3D's own CMake makes in Release, but for the processor that they are for.
# `fast` is avx2 with full LTO, which its CMake leaves out, for tools/bench.sh. It needs LLD too.
# With `scenes` it is OUT/scenes and OUT/scenes-large instead, which write scenes in both sizes, and where Box3D has its asserts.
set -eu
[ $# = 2 ] || [ $# = 3 ] || { echo "usage: sh tools/oracle/build.sh BOX3D OUT [avx2|sse2|scalar|fast|scenes]" >&2; exit 2; }
which=${3:-avx2}
here=$(cd "$(dirname "$0")" && pwd -P)
box3d=$(cd "$1" && pwd -P)
mkdir -p "$2"
out=$(cd "$2" && pwd -P)
exe=
libs=-lm
case $(uname -s) in
    MINGW* | MSYS*)
        here=$(cygpath -m "$here") box3d=$(cygpath -m "$box3d") out=$(cygpath -m "$out") exe=.exe libs=-lsynchronization
        # The second leaves out a header of Clang for transactions, which its own `intrin.h` does not go with.
        warn="-D_CRT_SECURE_NO_WARNINGS -D__RTMINTRIN_H"
        ;;
    *) warn=-pthread ;;
esac
case $which in
    avx2) flags=-march=x86-64-v3 ;;
    fast) flags="-march=x86-64-v3 -flto=full" libs="$libs -fuse-ld=lld" ;;
    sse2) flags=-DBOX3D_DISABLE_AVX2 ;;
    scalar) flags=-DBOX3D_DISABLE_SIMD ;;
    scenes) flags="-march=x86-64-v3 -DB3_ENABLE_ASSERT" ;;
    *) echo "build.sh: avx2, sse2, scalar, fast or scenes, not $which" >&2; exit 2 ;;
esac
wanted=$(sed -n 's/.*BOX3D_REVISION: str = "\(.*\)"/\1/p' "$here/../../pkg/bbox3d/lib.blood")
revision=$(git -C "$box3d" rev-parse HEAD)
[ "$revision" = "$wanted" ] || { echo "build.sh: $box3d is at $revision, and bbox3d is a port of $wanted" >&2; exit 1; }
git -C "$box3d" diff --quiet HEAD -- src include shared || { echo "build.sh: $box3d has changes" >&2; exit 1; }

cc=${CC:-clang}
objects=$out/box3d-$which
flags="-std=gnu17 -O3 -DNDEBUG -ffp-contract=off $flags $warn"
export cc flags box3d objects
# compile FOLDER FILE...: each file to an object of the same name, ${JOBS:-4} at a time.
compile() {
    printf '%s\n' "$@" | xargs -P ${JOBS:-4} -I {} sh -c '
        name=$(basename "$1" .c)
        "$cc" $flags -I"$box3d/include" -I"$box3d/src" -I"$box3d/shared" -c "$1" -o "$into/$name.o"' sh {}
}
# Box3D is built again only when it, the compiler or the flags are others.
is="$revision $flags $("$cc" --version | head -1)"
if [ "$(cat "$objects/.is" 2> /dev/null)" != "$is" ]; then
    rm -rf "$objects"
    mkdir -p "$objects"
    into=$objects compile "$box3d"/src/*.c
    echo "$is" > "$objects/.is"
fi
own=$out/own-$which
rm -rf "$own"
mkdir -p "$own/cases" "$own/small" "$own/large"
into=$own compile "$here"/*.c
if [ $which != scenes ]; then
    into=$own/cases compile "$here"/cases/*.c
    "$cc" $flags "$objects"/*.o "$own"/*.o "$own"/cases/*.o $libs -o "$out/oracle-$which$exe"
    exit
fi
# What draws no line between Box3D and the code of a scene goes in as it is; the rest calls what `names.h` says.
rm "$own/main.o" "$own/meshes.o" "$own/shapes.o" "$own/terrain.o"
into=$own compile "$here/scenes/record.c"
plain=$flags
for size in small large; do
    flags="$plain -include $here/scenes/names.h"
    # Box3D's own scenes are smaller without NDEBUG.
    if [ $size = small ]; then flags="$flags -UNDEBUG"; else flags="$flags -DSCENES_LARGE"; fi
    into=$own/$size compile "$here"/scenes/main.c "$here"/scenes/own.c "$here"/scenes/joints.c "$here"/scenes/random_world.c "$here"/scenes/drives.c \
        "$here"/scenes/on_meshes.c "$here"/scenes/on_terrain.c "$here"/meshes.c "$here"/shapes.c "$here"/terrain.c "$box3d"/shared/benchmarks.c "$box3d"/shared/determinism.c \
        "$box3d"/shared/ghost_collisions.c "$box3d"/shared/human.c "$box3d"/shared/mesh_drop.c "$box3d"/shared/overflow_color.c \
        "$box3d"/shared/stability.c "$box3d"/shared/utils.c "$box3d"/shared/wagon.c
done
"$cc" $plain "$objects"/*.o "$own"/*.o "$own"/small/*.o $libs -o "$out/scenes$exe"
"$cc" $plain "$objects"/*.o "$own"/*.o "$own"/large/*.o $libs -o "$out/scenes-large$exe"
