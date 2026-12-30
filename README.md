[![BloodPkg](https://bloodpkg.org/badge/joseluk/bbox3d.svg)](https://bloodpkg.org/pkg/joseluk/bbox3d/)

<p align="center">
  <img src="assets/cover.svg" width="830" alt="bbox3d: boxes in a pile, with blood">
</p>

<p align="center">
  <b>The fastest 3D physics engine written in Blood.</b><br>
  Stacks, joints, ragdolls, and cities to knock down.
</p>

<p align="center">
  <a href="https://github.com/Joseluk/bbox3d/actions/workflows/ci.yml"><img alt="CI" src="https://img.shields.io/github/actions/workflow/status/Joseluk/bbox3d/ci.yml?branch=main&style=flat-square&label=ci"></a>
  <a href="https://github.com/Joseluk/bbox3d/releases"><img alt="Latest version" src="https://img.shields.io/github/v/tag/Joseluk/bbox3d?filter=v*&style=flat-square&color=dc1f3a&label=version"></a>
  <a href="https://github.com/anomalyco/blood"><img alt="Blood 0.0.22 or later" src="https://img.shields.io/badge/blood-0.0.22%2B-dc1f3a?style=flat-square"></a>
  <a href="https://joseluk.github.io/bbox3d/"><img alt="The report" src="https://img.shields.io/badge/report-joseluk.github.io%2Fbbox3d-dc1f3a?style=flat-square"></a>
  <a href="LICENSE"><img alt="MIT license" src="https://img.shields.io/badge/license-MIT-dc1f3a?style=flat-square"></a>
</p>

https://github.com/user-attachments/assets/e08d4616-3e89-4f46-ad1a-4adfd099d48f

<p align="center">
  <sub>All of it is code: bbox3d moves it, <a href="https://github.com/Joseluk/bgpu">bgpu</a> draws the light and the blood, and <a href="https://github.com/anomalyco/bloodshot">Bloodshot</a> cuts the film.</sub>
</p>

bbox3d is a rework of [Box3D](https://github.com/erincatto/box3d), Erin Catto's 3D physics engine for games, in
[Blood](https://github.com/anomalyco/blood). It solves joints, contacts and triangles eight at a time, and keeps what it already knows
from one step to the next. It is pure Blood, with no FFI and no dependencies.

## Performance

**Up to 2.9× faster than Box3D on one thread. Of 16 scenes, 14 are faster, 2 the same.**

<img src="assets/speed.svg" width="830" alt="bbox3d against Box3D. large pyramid: 1.2× faster, many pyramids: 1.3× faster, convex pile: 1.2× faster, sleep: 1.2× faster, junkyard: 1.2× faster, washer: 1.1× faster, shower: 1.2× faster, joint grid: 2.9× faster, ragdoll rain: 2.1× faster, box spinner: the same, trees: 1.1× faster, mesh drop: 1.2× faster, rain: 1.8× faster, spinner: the same, trees on field: 1.1× faster, village: 9% faster.">

The same scenes, Ryzen 7 9800X3D, one thread, fastest of 5 runs.
[The report](https://joseluk.github.io/bbox3d/) has every time and how to repeat it.

We also timed six physics engines written in Blood, in piles of boxes and of balls, on one thread and with the default settings of each.
bbox3d was the fastest in all three scenes, by 1.9 to 4.6 times.

## The same bits

After every step, on one thread or on several, positions, rotations, velocities, contacts and the order of events are the original's, bit for bit.
CI gives both engines the same scenes for every change, and compares more than 2.5 billion values.

## What is in it

<p align="center">
  <img src="assets/film-cubes.jpg" width="49%" alt="A hill of 100,000 cubes, every one of them simulated">
  <img src="assets/film-joints.jpg" width="49%" alt="A ball on a chain goes through a wall of bricks. Joints, 13 kinds">
  <img src="assets/film-ragdolls.jpg" width="49%" alt="A pile of 1,000 ragdolls with 10,000 joints">
  <img src="assets/film-city.jpg" width="49%" alt="A city of 32,700 bodies, demolished">
</p>

- **Shapes:** spheres, capsules, convex hulls, triangle meshes, terrain, and compounds of many shapes.
- **Motion:** stacking, sliding, rolling, bouncing and sleep, with continuous collision for what is fast.
- **Joints:** thirteen kinds, with limits, motors and springs.
- **Forces:** impulses, wind, water and explosions.
- **For games:** character movers, sensors, rays, casts and events, and a trait to draw the world.
- **Going back:** snapshots of any step, for saved games and network play, and recordings to play again.

Not here yet: a step in phases for a scheduler of your own, queries of static bodies while a step runs, and double precision for very
large worlds. The API may still change.

## Getting started

With [Blood 0.0.22](https://github.com/anomalyco/blood#get-started) or later:

```sh
blood pkg add github:Joseluk/bbox3d@v0.2.4 --name=bbox3d --path=pkg/bbox3d --caps=Scheduler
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

If you make and remove boxes often, build the hull once and call `world.retain_hull(hull)?` before the loop. Then
`world.create_hull(body, def, hull)?` reuses the world's copy even after the last box goes. Call `world.release_hull(hull)?`
once for each retain when done. After loading a snapshot, retain again. Only shapes' uses are saved.

To use several threads, call `world.step_threads(8, 1.0 / 60.0, 4)?` under `provide { std.tasks.PoolTasks } { .. }` in `main`. They are what
`--caps=Scheduler` is for, the only thing that the package asks for.

Names, units and settings are the original's, so [its documentation](https://github.com/erincatto/box3d/tree/main/docs) serves too.

## Contributing

Bug reports and pull requests are welcome: see [CONTRIBUTING.md](CONTRIBUTING.md). Please report security problems [privately](SECURITY.md).

[MIT](LICENSE). bbox3d builds on the work of Erin Catto; see the [third-party notices](THIRD-PARTY-NOTICES.md).
