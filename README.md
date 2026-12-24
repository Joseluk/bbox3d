<p align="center">
  <img src="assets/cover.svg" width="830" alt="bbox3d: boxes in a pile, with blood">
</p>

<p align="center">
  <b>Box3D, ported to Blood: a 3D physics engine for games.</b>
</p>

<p align="center">
  <a href="https://github.com/Joseluk/bbox3d/actions/workflows/ci.yml"><img alt="CI" src="https://img.shields.io/github/actions/workflow/status/Joseluk/bbox3d/ci.yml?branch=main&style=flat-square&label=ci"></a>
  <a href="LICENSE"><img alt="MIT license" src="https://img.shields.io/badge/license-MIT-dc1f3a?style=flat-square"></a>
  <img alt="Blood 0.0.21" src="https://img.shields.io/badge/Blood-0.0.21-dc1f3a?style=flat-square">
</p>

## What it is

[Box3D](https://github.com/erincatto/box3d) is Erin Catto's 3D physics engine for games. bbox3d is a port of it from
C to [Blood](https://github.com/anomalyco/blood). It gives the same result as Box3D, bit for bit, after every step.

It is pure Blood, with no FFI, no capabilities and no dependencies, so any project can add it.

## Status

The first stage is done, and its API may still change:

- **Shapes:** spheres, capsules and convex hulls.
- **Worlds:** falling, stacking, sliding, rolling, bouncing and sleep, on one thread, with continuous collision for what is fast.
- **Forces:** impulses, torques, wind, water and explosions.
- **Queries and events:** rays, overlaps and casts, and events for contacts, hits and bodies that move.

Meshes, height fields, compounds, joints, sensors, character movers, recording and threads are not here yet.

## The same as Box3D

`tools/parity.sh` gives both engines the same inputs and scenes and compares every bit that comes out: positions, rotations,
velocities, contacts, islands, sleep and the order of events, after each step. 905 million values are the same,
on Windows and on Linux. CI runs it for every change.

## Performance

Nothing is timed yet. The times will be set beside Box3D's, on the same scenes, on one thread.

## Getting started

You need [Blood 0.0.21](https://github.com/anomalyco/blood#get-started) or later.

```sh
blood pkg add github:Joseluk/bbox3d@v0.1.0 --name=bbox3d --path=pkg/bbox3d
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
