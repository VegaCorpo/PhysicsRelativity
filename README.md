# PhysicsRelativity

Relativistic gravity module of [OrbitalEngine](https://github.com/VegaCorpo/OrbitalEngine), built as
a plugin (`liborbital_physics_relativity.so`) that the Core loads at runtime.

It moves bodies under Newtonian gravity **plus the first relativistic corrections** of general
relativity, and keeps a clock for every body that runs slower the faster the body moves and the
deeper it sits in gravity. Like the [Physics](https://github.com/VegaCorpo/Physics) module, it talks
to the engine only through the `common::IPhysicsEngine` interface from
[Common](https://github.com/VegaCorpo/Common), so the two modules are interchangeable.

## Features

- **Relativistic gravity**: Newtonian gravity plus the first corrections of general relativity.
- **Body clocks**: every body carries its own clock, slowed down by its speed and by the gravity of
  the other bodies. Its delay is published to the rest of the engine.
- **Rotation** of each body around its own axis.

## Physics or PhysicsRelativity?

|                   | Physics                                              | PhysicsRelativity                                  |
| ----------------- | ---------------------------------------------------- | -------------------------------------------------- |
| Gravity           | Newton                                               | Newton + first relativistic corrections            |
| Best for          | Large scenes, from a few bodies to tens of thousands | Small scenes where relativistic effects matter     |
| Speed             | Multithreaded, vectorized, tree-based approximation  | Single thread, exact sum over every pair of bodies |
| Integrator        | Chosen by the scene                                  | Always the same one, whatever the scene asks       |
| Contact detection | Yes                                                  | No                                                 |
| Body clocks       | No                                                   | Yes                                                |

## Quick start

Requires Linux x86-64 with AVX2, CMake ≥ 3.14 and a C++23 compiler. Dependencies (Common, Eigen,
EnTT, Boost, oneTBB) are fetched by CPM.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
```

From the OrbitalEngine repository, `just release` builds every module and copies this plugin to
`plugins/Physics/`. The Core loads the physics plugin from `plugins/Physics/liborbital_physics.so`:
to run a scene with this module, put `liborbital_physics_relativity.so` in its place.

## Documentation

| Page                                      | What you will find                                                  |
| ----------------------------------------- | ------------------------------------------------------------------- |
| [Architecture](docs/architecture.md)      | The classes, who owns what, and how data flows to and from the Core |
| [Extending the module](docs/extending.md) | Adding a force or an integrator without touching the existing code  |
| [Performance](docs/performance.md)        | Measured speed, version after version                               |
| [Accuracy](docs/accuracy.md)              | Measured errors, and the checks expected to fail                    |
| [Changelog](CHANGELOG.md)                 | Changes of every version                                            |
