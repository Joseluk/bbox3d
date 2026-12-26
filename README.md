<p align="center">
  <img src="assets/cover.svg" width="830" alt="bbox3d: boxes in a pile, with blood">
</p>

<p align="center">
  <b>Box3D, reworked in Blood: a 3D physics engine for games.</b>
</p>

<p align="center">
  <a href="https://github.com/Joseluk/bbox3d/actions/workflows/ci.yml"><img alt="CI" src="https://img.shields.io/github/actions/workflow/status/Joseluk/bbox3d/ci.yml?branch=main&style=flat-square&label=ci"></a>
  <a href="https://github.com/Joseluk/bbox3d/tags"><img alt="Latest version" src="https://img.shields.io/github/v/tag/Joseluk/bbox3d?filter=v*&style=flat-square&color=dc1f3a&label=version"></a>
  <a href="https://github.com/anomalyco/blood"><img alt="Blood 0.0.22 or later" src="https://img.shields.io/badge/blood-0.0.22%2B-dc1f3a?style=flat-square"></a>
  <a href="LICENSE"><img alt="MIT license" src="https://img.shields.io/badge/license-MIT-dc1f3a?style=flat-square"></a>
  <br>
  <a href="#the-same-as-box3d"><img alt="The same bits as Box3D" src="https://img.shields.io/badge/same%20bits%20as-Box3D-dc1f3a?style=flat-square"></a>
  <a href="#getting-started"><img alt="No FFI, no dependencies" src="https://img.shields.io/badge/needs-no%20FFI%20%7C%20no%20dependencies-dc1f3a?style=flat-square"></a>
  <a href="https://joseluk.github.io/bbox3d/"><img alt="The report" src="https://img.shields.io/badge/report-joseluk.github.io%2Fbbox3d-dc1f3a?style=flat-square"></a>
</p>

## What it is

[Box3D](https://github.com/erincatto/box3d) is Erin Catto's 3D physics engine for games. bbox3d is a rework of it in
[Blood](https://github.com/anomalyco/blood). It gives the same result as Box3D, bit for bit, after every step, and in most scenes in less time:
it solves joints, contacts and triangles eight at a time, and keeps what it already knows from one step to the next.

It is pure Blood, with no FFI and no dependencies, so any project can add it. The only capability that it asks for is `.Scheduler`, to step with
several threads.

## Status

What is here gives Box3D's bits, and its API may still change:

- **Shapes:** spheres, capsules, convex hulls, triangle meshes, height fields for terrain, and compounds of many shapes baked into one, with materials for each of their parts.
- **Worlds:** falling, stacking, sliding, rolling, bouncing and sleep, with continuous collision for what is fast. On one thread or on several, to the same bits.
- **Joints:** all thirteen kinds of Box3D: hinges, balls, sliders, welds, springs, motors, wheels, tires and the rest, with limits, motors and events.
- **Forces:** impulses, torques, wind, water and explosions.
- **Queries and events:** rays, overlaps and casts, of a world or of one body, and events for contacts, hits and bodies that move.
- **Sensors and characters:** shapes that only tell what is in them, and movers that slide along what they meet.
- **Drawing:** a trait that a program implements to see its world.
- **Saving and replaying:** snapshots to go back to any step, for saved games and for games over a network, and recordings of all that happens, in Box3D's own format: what one records, the other plays.

Three things of Box3D are not here yet: a step in phases for a scheduler of your own, queries of static bodies while a step runs, and double precision for very large worlds.

## The same as Box3D

`tools/parity.sh` gives both engines the same inputs and scenes and compares every bit that comes out: positions, rotations,
velocities, contacts, islands, sleep and the order of events, after each step. More than 2.5 billion values are the same,
on Windows and on Linux. CI runs it for every change.

## Performance

<img src="assets/speed.svg" width="830" alt="bbox3d against Box3D. large pyramid: 1.2× faster, many pyramids: 1.3× faster, convex pile: 1.2× faster, sleep: 1.2× faster, junkyard: 1.2× faster, washer: 1.1× faster, shower: 1.2× faster, joint grid: 2.9× faster, ragdoll rain: 2.1× faster, box spinner: the same, trees: 1.1× faster, mesh drop: 1.2× faster, rain: 1.8× faster, spinner: the same, trees on field: 1.1× faster, village: 9% faster.">

The same scenes, Ryzen 7 9800X3D, one thread, fastest of 5 runs.
[The report](https://joseluk.github.io/bbox3d/) has every time and how to repeat it.

## Getting started

You need [Blood 0.0.22](https://github.com/anomalyco/blood#get-started) or later.

```sh
blood pkg add github:Joseluk/bbox3d@v0.2.2 --name=bbox3d --path=pkg/bbox3d --caps=Scheduler
```

This drops a box on the ground, and says how high its center is after a second and a half:

```blood
pub fn drop_a_box() -> f32 fails { bbox3d.WorldError } {
    let world = bbox3d.World.new(bbox3d.WorldDef {})?

    let ground = world.create_body(bbox3d.BodyDef { position: bbox3d.Pos.new(0.0, -10.0, 0.0) })?
    let _ = world.create_hull(ground, bbox3d.ShapeDef {}, bbox3d.Hull.from_box(50.0, 10.0, 50.0))?

    let box = world.create_body(bbox3d.BodyDef { body_type: .Dynamic, position: bbox3d.Pos.new(0.0, 4.0, 0.0) })?
    let _ = world.create_hull(box, bbox3d.ShapeDef { density: 1.0 }, bbox3d.Hull.from_cube(1.0))?

    for _ in 0..90 { world.step(1.0 / 60.0, 4)? }
    world.body_position(box)?.y
}
```

With `World.step_threads` a step uses several threads, and the result is the same whatever their number. Only the root of a program can
give threads: `provide { std.tasks.PoolTasks } { .. }` in `main`. That is what `--caps=Scheduler` is for, the only thing that the package asks for.

```blood
fn step_with_threads(mut world: bbox3d.World) needs { std.tasks.Tasks } fails { bbox3d.WorldError } {
    world.step_threads(8, 1.0 / 60.0, 4)?
}
```

Names, units and what each setting means are Box3D's, so [its documentation](https://github.com/erincatto/box3d/tree/main/docs) serves too.
A world is a value that you keep, and ids that are out of date are errors, not crashes.

## Packages

- [`bbox3d`](pkg/bbox3d/) is the engine.
- [`bbox3d-parity`](pkg/bbox3d-parity/) writes what it makes of each input, to compare it with Box3D, and
  [`bbox3d-scene`](pkg/bbox3d-scene/) reads and plays the scenes for that.
- [`bbox3d-bench`](pkg/bbox3d-bench/) times it, with `tools/bench.sh`.

## Contributing

Bug reports and pull requests are welcome. See [CONTRIBUTING.md](CONTRIBUTING.md), and please report security
problems [privately](SECURITY.md).

## License

[MIT](LICENSE). bbox3d builds on the work of Erin Catto; see the [third-party notices](THIRD-PARTY-NOTICES.md).
