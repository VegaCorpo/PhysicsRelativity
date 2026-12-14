# Using the module

## Loading it

From the OrbitalEngine repository, `just release` builds every module and copies
`liborbital_physics_relativity.so` to `plugins/Physics/`. The Core loads the physics plugin from
`plugins/Physics/liborbital_physics.so`: to run a scene with this module, put `liborbital_physics_relativity.so` in
its place.

## Scene settings

The module reads these settings from the `common::SpecificDataPhysics` the Core sends it:

| Setting | Effect |
|---|---|
| `epsilon` | Smallest distance the gravity computation allows between two bodies, so that bodies passing very close do not receive huge kicks. When it is `0`, a tiny default is used. |
| `integrator` | Ignored: the module always uses RK4, the only integrator that suits relativistic gravity. |
| `radius` of each body | Ignored: the module does not detect contacts. |

## What an update does

- The Core asks the module for its step length with `stepDuration()`, then calls `update(dt)` with a whole number of
  steps. `dt` can cover anything from an hour to years: the module runs as many steps as needed.
- Every body has its own clock, which starts at zero and follows the body by entity id, even when other bodies are
  added or removed.
- After moving the bodies, the module rotates each of them around its own axis.
- `physicsPause()` and `physicsResume()` stop and restart the simulation. While paused, or when `dt` is negative or
  not a number, an update leaves the bodies untouched.

## Reading the clocks

`RelativityPhysics::properTimes()` returns the clock of every body, in seconds, and `lorentzFactors()` how much
slower each clock currently runs. Both are in the order of the bodies of the last update. They are not part of
`common::IPhysicsEngine`, so the rest of the engine does not display them.

## Units

| Quantity | Unit |
|---|---|
| Distance | kilometre |
| Time | second |
| Mass | kilogram, decoded from the scene by `common::mass::toKilograms` |
| Speed of light | `common::constants::SPEED_OF_LIGHT`, in km/s |

## Limits

- **Weak gravity and slow bodies only.** Results are not reliable close to a black hole or near the speed of light.
- **No orbital decay.** Gravitational waves are not modelled: two stars orbiting each other never spiral in.
- **Clocks only feel speed.** Gravity does not slow them down.
- **Bodies must stay slower than light.** Otherwise their Lorentz factor and their clock become `NaN`.
- **Single thread, every pair of bodies.** The cost grows quickly with the number of bodies; see
  [Performance](performance.md).
- **No contact detection.** Bodies pass through each other.
