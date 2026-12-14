# Architecture

## Overview

`RelativityPhysics` implements `common::IPhysicsEngine`. It does no physics itself: it orchestrates an
**acceleration field** (where accelerations come from) and an **integrator** (how time advances). Both are received
in its constructor, behind the generic interfaces of `Common/integration`:

- `common::integration::IAccelerationField<State>`
- `common::integration::IIntegrator<Bodies, State>`

`src/integration/Bodies.hpp` specialises them for this module as `physics::integration::IAccelerationField` and
`physics::integration::IIntegrator`.

The concrete classes are chosen in a single place, `get_engine()` in `src/PhysicsAPI.cpp`:

```mermaid
flowchart LR
    Api["get_engine()"] --> Engine["RelativityPhysics"]
    Engine -->|owns| PostNewtonian["PostNewtonianField"]
    Engine -->|owns| Rk4["Rk4"]
    PostNewtonian -->|wraps| Newtonian["NewtonianField"]

    classDef entry fill:#d4edda,stroke:#2e8b57,stroke-width:2px,color:#000
    classDef engine fill:#dbe9ff,stroke:#3b6fd8,stroke-width:1.5px,color:#000
    classDef field fill:#e8dcf5,stroke:#8250c8,stroke-width:1.5px,color:#000
    classDef integrator fill:#d5f5ee,stroke:#1a9a7c,stroke-width:1.5px,color:#000
    class Api entry
    class Engine engine
    class PostNewtonian,Newtonian field
    class Rk4 integrator
```

`PostNewtonianField` is a decorator: it receives another field, lets it compute the Newtonian accelerations, then
adds the relativistic corrections on top. Neither `RelativityPhysics` nor `Rk4` knows which field they work with.

## Source layout

| Path | Responsibility |
|---|---|
| `PhysicsAPI.cpp` | Plugin entry points: builds the engine and its collaborators, reports the module name and version |
| `RelativityPhysics` | Lifecycle, sub-stepping and orchestration of one frame |
| `components/RelativisticState` | The bodies being simulated: ids, masses, positions, velocities, accelerations, Lorentz factors, proper times |
| `components/StateSynchronizer` | Copies data between the Core's `common::SpecificDataPhysics` and the state, keeping clocks by entity id |
| `forces/NewtonianField` | Newtonian acceleration of every body |
| `forces/PostNewtonianField` | Adds the relativistic correction of every pair of bodies to an injected field |
| `forces/EihTerms` | The correction for one pair of bodies, as a pure function |
| `forces/GravitationalPotential` | Gravity felt by one body, needed by the corrections |
| `forces/Separation` | Softened offset and distance between two bodies, shared by every force |
| `integration/Bodies` | Module aliases of the Common interfaces, and the RK4 scratch memory |
| `integration/Rk4` | The fourth-order Runge–Kutta integrator |
| `kinematics/ProperTime` | Lorentz factors and clock updates |
| `utils/RelativityUtils` | Standalone Lorentz transformation helpers, see [Lorentz transformations](lorentz-transformations.md) |

## Data flow with the Core

The module works on its own copy of the world, so it runs on the Core's physics thread without locking anything
shared with other modules.

```mermaid
sequenceDiagram
    participant Core
    participant Engine as RelativityPhysics
    participant State as RelativisticState

    Core->>Engine: init(world)
    Engine->>State: load the bodies
    loop Every physics tick
        opt Bodies were added or removed
            Core->>Engine: publish()
            Core->>Engine: syncIn(world)
        end
        Core->>Engine: update(dt)
        Engine->>State: load the bodies, keep the clocks
        Engine->>State: advance every sub-step
        Engine->>Engine: save the bodies in its copy of the world
        Core->>Engine: publish()
        Engine-->>Core: positions, velocities, accelerations, orientations
    end
    Core->>Engine: shutdown()
```

`syncIn(world)` only replaces the module's copy of the world. The Core calls it when the scene is edited, after
reading the latest state with `publish()`. The `dt` given to `update` is always a whole number of
`stepDuration()`.

Inside the module, the state stores one `common::math::Vector3` per body and per quantity. Masses are decoded once
per frame to kilograms.
