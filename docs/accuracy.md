# Accuracy

How close the module's results are to the expected motion, and which checks it is known to fail. How fast the
module runs is in [Performance](performance.md).

Unless stated otherwise, the numbers on this page come from commit `2e4f150` (2026-12-14), the first version where
bodies move, checked with [physics-qa](https://github.com/VegaCorpo/Physics/tree/main/tests), the validation tool of
the Physics module. **The engine used RK4 at that time.** It now uses an adaptive integrator:
[RK4 and the adaptive integrator](#rk4-and-the-adaptive-integrator) compares the two, and the other sections have not
been measured again yet.

## How to read the numbers

- Every error is **relative**: the gap with the reference, divided by the size of what is measured. For a position,
  it is the distance to the reference position divided by the radius of the orbit. `1e-6` means one part in a
  million. Lower is better.
- physics-qa was written for the Newtonian module: **its references are Newtonian orbits**. This module adds the
  corrections of general relativity on purpose, so each gap below mixes two things: the relativistic correction
  itself, which is expected, and the numerical error of the module.
- On the orbit of `convergence_order`, the gap stays the same when the steps get shorter: there, the relativistic
  correction is far larger than the numerical error, which would shrink with the steps.
- Unless stated otherwise, the checks send updates of 2 hours.

## RK4 and the adaptive integrator

The engine first used RK4, which cuts time into equal steps. It now uses an adaptive integrator, which shortens its
steps when bodies pass close to each other. Same engine, same relativistic gravity, same scenes: only the integrator
changes.

| Scene | Position error, RK4 | Position error, adaptive | Clock error, RK4 | Clock error, adaptive |
|---|---:|---:|---:|---:|
| Star around Sgr A*, 100 AU, eccentricity 0.9, 5 orbits | 2.9e-1 | 4.1e-7 | 1.8e-3 | 1.4e-7 |
| Star around Sgr A*, 200 AU, eccentricity 0.9, 3 orbits | 1.6e-4 | 2.4e-7 | 1.2e-6 | 1.8e-9 |
| S2 around Sgr A*, 2 orbits | 5.5e-10 | 6.5e-12 | 8.9e-12 | 1.4e-13 |
| Mercury around the Sun, 20 orbits | 2.5e-6 | 1.4e-7 | 1.2e-8 | 5.9e-10 |
| Sun, Earth and Moon, 1 year | 3.1e-7 | 1.7e-8 | 3.1e-8 | 3.0e-9 |
| Same scene with a satellite in low Earth orbit, 10 days | thrown out of orbit | 6.7e-8 | 2.6e-1 | 4.8e-3 |

Each figure is the largest error among the bodies of the scene. Position errors are divided by the size of the main
orbit, which is the distance from the Earth to the Sun in the last two scenes. Clock errors are divided by the delay
of the clock.

On `timestep_satellite`, the longest check of physics-qa, the Moon ends 1.5 % of its orbit radius away after 20 years,
instead of 17 % with RK4.

Clocks are still updated once per 12-hour step, which is longer than a whole low orbit: this explains the clock error
of the last scene.

**How it was measured**: on 2026-12-22, on the version that introduces the adaptive integrator, with updates of one
day. The reference is the adaptive integrator itself with a tolerance 10,000 times stricter and updates of 5 seconds
to 30 minutes. What this accuracy costs is in [Performance](performance.md).

## Unit tests

The unit tests compare the module with known results:

- two bodies of different masses receive the published relativistic correction, within 1e-12;
- the orbit of the star S2 around Sgr A* rotates by the angle predicted by general relativity, and its clock falls
  behind by the predicted delay, both within 0.2 %, which covers the smaller relativistic terms left out on purpose;
- the clock of a GPS satellite gains 38.5 microseconds per day on a clock on the ground, within 0.1 microsecond;
- a body on a very elongated Newtonian orbit (eccentricity 0.9) comes back to its starting point within 1e-5 of the
  size of the orbit.

## Orbits

How far the bodies end up from the Newtonian reference.

| Check | What is compared | Gap |
|---|---|---:|
| `kepler_circular` | a planet on a circular orbit, over one year | 3.7e-7 |
| `kepler_eccentric` | a planet on an elongated orbit, over one year | 9.1e-6 |
| `planetary_reference` | positions in a 12-body system (a star and 11 planets), over 5 months | 7.1e-8 |
| | velocities in the same system | 5.9e-6 |
| `timestep_ui_scales` | a planet over 10 years, with updates from 1 hour to 10 years | 4.1e-6 |
| `timestep_changes_mid_run` | a planet whose update length changes between updates | 9.6e-7 |
| `timestep_satellite` | the Moon after 20 updates of one year, compared with the radius of its orbit | 17 % |
| | the Earth in the same scene | 1.3e-5 |
| `massless_body_moves` | a body without mass orbiting a star | 3.1e-10 |

## Conserved quantities

physics-qa measures the Newtonian energy, momentum and angular momentum. Relativistic gravity conserves slightly
different quantities, so small drifts of the Newtonian ones are expected. The table gives their largest drift during
the check.

| Check | Quantity | Drift |
|---|---|---:|
| `kepler_circular` | energy | 8.3e-15 |
| | angular momentum | 4.2e-15 |
| `kepler_eccentric` | energy | 4.7e-7 |
| | angular momentum | 7.4e-8 |
| `energy_bounded` | energy, over 10 orbits | 1.0e-7 |
| `conservation` | energy of a 200-body cluster, over 5 months | 2.1e-7 |
| | momentum of the same cluster | 9.5e-10 |
| | angular momentum of the same cluster | 9.9e-10 |
| | drift of its centre of mass, compared with its size | 5.5e-11 |

## Robustness

Every robustness check passes:

- two runs of the same scene give bit-for-bit identical results (`determinism`);
- shuffling the bodies changes nothing (`permutation_invariance`), and moving the whole scene changes the result by
  less than 1e-16 (`translation_invariance`);
- scenes of 1 to 65 bodies stay within 1.1e-12 of the reference (`padding_sizes`);
- an empty scene, a single body, two bodies at the same place, 10,000 bodies, an update of zero, a negative or a
  non-numeric update never crash and never produce `NaN`.

## Checks expected to fail

Five checks fail and one warns. None of them points to a bug: they test behaviour this module does not have on
purpose, with limits set for the Newtonian module.

| Check | Measured | Expected by the check | Why it fails |
|---|---|---|---|
| `kepler_eccentric` | angular momentum drifts by 7.4e-8 | 1e-10 at most | Relativistic gravity does not conserve the Newtonian angular momentum. |
| `timestep_ui_scales` | energy drifts by 1.09e-11 over 10 years | 1e-11 at most | Unlike the integrators of the Newtonian module, RK4 lets the energy error slowly build up. |
| `reversibility` | returns within 2.9e-12 of the start | 1e-12 at most | RK4 is not time-reversible: running backward does not exactly undo running forward. |
| `convergence_order` | the gap stays the same when steps are halved | divided by 4 | The gap is the relativistic correction, which does not depend on the step length. |
| `timestep_split_invariance` | one long update and many short ones differ by 4.4e-12 | identical | RK4 takes steps longer than the 2-hour updates of the check, so a 4-hour update is one step instead of two. |
| `timestep_satellite` (warning) | the Moon is 17 % of its orbit radius off after 20 years | 1 % at most | The Moon makes hundreds of orbits in 20 years and the small error on each of them builds up. This check is not required. |

## Measuring again

From the OrbitalEngine repository, with both modules checked out:

```sh
cd Physics/tests
COMMIT=$(git -C ../../PhysicsRelativity rev-parse --short=12 HEAD)
./physics-qa --results ../../PhysicsRelativity/tests/results test --no-unit \
    --repo ../../PhysicsRelativity --ref "$COMMIT" --label "$COMMIT"
```

`--no-unit` skips the unit tests of the Physics module, which do not apply here. The results are stored in
`tests/results/<commit>/`; the numbers of this page are those of `tests/results/2e4f15068218`. These checks do not
measure time, so they can run while the machine is busy.

Update this page when a change moves any of these numbers, and commit the new results with it.
