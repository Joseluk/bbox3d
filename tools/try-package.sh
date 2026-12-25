#!/bin/sh
# sh tools/try-package.sh REV
#
# Uses bbox3d as other programs do: installs a commit that is on GitHub in a new project, as the README says, and drops its box there with one
# thread and with several. The tests of this repository cannot see what only goes wrong from outside. Needs blood on PATH.
set -eu
[ $# = 1 ] || { echo "usage: sh tools/try-package.sh REV" >&2; exit 2; }
here=$(cd "$(dirname "$0")/.." && pwd)
scratch=$(mktemp -d)
trap 'rm -rf "$scratch"' EXIT
cd "$scratch"
blood new trybox > /dev/null
cd trybox
flags=$(sed -n 's/^blood pkg add github:Joseluk\/bbox3d@[^ ]* //p' "$here/README.md")
blood pkg add github:Joseluk/bbox3d "--rev=$1" $flags
{
    echo 'namespace trybox'
    # The box of the README, which also steps with threads.
    sed -n '/^pub fn drop_a_box/,/^}/p' "$here/README.md" | sed 's/^pub fn drop_a_box() -> f32 fails/fn drop_a_box(threads: u64) -> f32 needs { std.tasks.Tasks } fails/
        s/world.step(1.0 \/ 60.0, 4)?/if threads == 1 { world.step(1.0 \/ 60.0, 4)? } else { world.step_threads(threads, 1.0 \/ 60.0, 4)? }/'
    cat << 'END'
pub fn main() -> u8 needs { std.sys.Host } {
    provide { std.sys.Host, std.tasks.PoolTasks } {
        for threads in [1u64, 4] {
            let y = try { drop_a_box(threads)? } catch { _ => return 1 }
            std.sys.Stdio.eprintln("the box is at $y with $threads threads")
            if std.f32.abs(y - 1.0) > 0.01 { return 1 }
        }
    }
    0
}
END
} > main.blood
blood check
blood run
