# Changelog

Notable changes of the PhysicsRelativity module, version by version. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and versions follow
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). The version is the one declared in
`project()` in `CMakeLists.txt`.

Every pull request that raises the version moves the `Unreleased` entries under a new version
heading.

## [Unreleased]

### Added

- An integrator that adapts the length of its steps to the motion, for close passages and very
  elongated orbits.

### Changed

- The engine uses this adaptive integrator instead of RK4. Orbits are more accurate, but scenes
  where bodies pass close to each other take longer to compute.
- Fewer unit tests, compared with published results: they now cover every term of the relativistic
  correction.

### Fixed

- Two massive bodies at the same place no longer turn the delay of their clocks into `NaN` for good:
  their clocks stop while they overlap.
- The precision of the adaptive integrator no longer depends on the speed of the whole scene.

### Removed

- The Lorentz transformation helpers of `utils/RelativityUtils`, which nothing used.

## [0.2.0] - 2026-12-15

### Added

- The delay of every body's clock is published in `common::WorldState::clockDelays`. Requires Common
  0.6.0.
- Unit tests for the clocks and for the whole engine.
- Bodies now move: relativistic gravity, made of Newtonian gravity plus the first corrections of
  general relativity, integrated with RK4 (#9).
- Lorentz transformations in any direction, spatial rotations, frame chaining and relativistic
  velocity composition, all with checked inputs (#8).
- Unit tests for the Lorentz transformations and the relativistic corrections (#8, #9).
- Documentation in `docs/`: usage, architecture, extension guide, testing, performance, accuracy and
  history.

### Changed

- The engine receives its acceleration field and integrator from `get_engine()` instead of creating
  them, through the interfaces shared with Physics in Common (#9).
- Pull requests must raise the module version (#10).
- Bodies are loaded when the Core sends them, no longer at the start of every update.

### Fixed

- Clocks are now slowed down by gravity, not only by speed. On a circular orbit, two thirds of the
  delay were missing.

### Removed

- `RelativityPhysics::properTimes()` and `lorentzFactors()`, replaced by the published delays.

## [0.1.0] - 2026-11-04

First numbered version. The plugin reports its name and version to the Core (#6).

At this version, the module:

- keeps a proper time for every body, slowed down by its speed;
- computes Minkowski intervals;
- splits updates into fixed steps announced to the Core;
- rotates the bodies, and supports pause and resume.

Bodies do not move under gravity yet.
