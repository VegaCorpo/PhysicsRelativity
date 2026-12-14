# Changelog

Notable changes of the PhysicsRelativity module, version by version. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and versions follow
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). The version is the one declared in `project()` in
`CMakeLists.txt`.

Every pull request that raises the version moves the `Unreleased` entries under a new version heading. Work done
before the first numbered version is told in the [history](docs/history.md).

## [Unreleased]

### Added

- Bodies now move: relativistic gravity, made of Newtonian gravity plus the first corrections of general
  relativity, integrated with RK4 (#9).
- Lorentz transformations in any direction, spatial rotations, frame chaining and relativistic velocity
  composition, all with checked inputs (#8).
- Unit tests for the Lorentz transformations and the relativistic corrections (#8, #9).
- Documentation in `docs/`: how the module works, architecture, extension guide, Lorentz transformations, testing,
  performance and history.

### Changed

- The engine receives its acceleration field and integrator from `get_engine()` instead of creating them, through
  the interfaces shared with Physics in Common (#9).
- Pull requests must raise the module version (#10).

## [0.1.0] - 2026-11-04

First numbered version. The plugin reports its name and version to the Core (#6).

At this version, the module:

- keeps a proper time for every body, slowed down by its speed;
- computes Minkowski intervals;
- splits updates into fixed steps announced to the Core;
- rotates the bodies, and supports pause and resume.

Bodies do not move under gravity yet.
