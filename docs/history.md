# History

How the module reached its current shape, from its creation in August 2026. Each step lists the pull requests that
made it. Version-by-version changes since the first numbered version are in the [changelog](../CHANGELOG.md), and
measured speed in [Performance](performance.md).

## August 2026: an empty module

The repository is created as a second implementation of the engine's physics interface, next to the Newtonian
Physics module. It builds a plugin with an empty engine.

## September and October 2026: a well-behaved plugin

Before simulating anything, the module learns to cooperate with the Core like the Newtonian one:

- it hands its results through `publish()`, for the Core's triple buffering (#1);
- it rotates the bodies around their own axis (#2);
- it can be paused and resumed (#3, #4);
- it splits each update into fixed steps announced to the Core, so simulated time stays exact when the machine falls
  behind (#7).

## November 2026: clocks and Lorentz transformations

- Each body gets its own clock, its proper time, which runs slower the faster the body moves. Minkowski intervals
  can be computed (#5).
- The plugin reports its name and version to the Core. This is version 0.1.0, the first numbered version (#6).
- Lorentz transformations arrive: changing frame in any direction, chaining frames, rotating space and composing
  velocities, with every input checked and unit tests (#8).

At this point, bodies still do not move under gravity.

## December 2026: relativistic motion

Bodies move (#9). The work is done in layers:

1. The engine is reorganised around the interfaces Common now shares with Physics: an acceleration field and an
   integrator, both received from `get_engine()` instead of being created inside the engine.
2. Newtonian gravity is integrated with RK4, which handles forces that depend on velocity.
3. The first relativistic corrections of general relativity wrap the Newtonian field. Orbits now precess, and unit
   tests compare the result with the textbook solution of general relativity.

Pull requests must now raise the version number (#10).
