# Architecture

## The module in the engine

The Core never links against the module. It loads the physics plugin at startup, asks it for an engine through the
`get_engine()` entry point, and from then on only talks to the `common::IPhysicsEngine` interface. This is what
makes PhysicsRelativity and Physics interchangeable. The renderer never talks to the module either: it reads the
states the Core publishes.

```mermaid
flowchart LR
    subgraph core["Core · orbital-engine"]
        direction TB
        loader["Module loader"]
        thread["Physics thread"]
        buffer["Triple buffer of world states"]
    end

    subgraph common["Common"]
        api["IPhysicsEngine"]
    end

    subgraph plugin["Plugin · liborbital_physics_relativity.so"]
        direction TB
        factory["get_engine()"]
        engine["RelativityPhysics"]
    end

    renderer["Renderer"]

    loader -- "loads the library" --> factory
    factory -- "creates" --> engine
    engine -. "implements" .-> api
    thread -- "init · update · publish" --> api
    thread -- "published state" --> buffer
    buffer -- "latest state" --> renderer

    style core fill:#eef4ff,stroke:#3b6fd8
    style common fill:#f3ecfb,stroke:#8250c8
    style plugin fill:#eafaf3,stroke:#1a9a7c
```

## Classes and interfaces

`RelativityPhysics` is the only class the Core sees. It does not create its collaborators: it receives an
**acceleration field** and an **integrator** in its constructor, through interfaces from `Common/integration`
specialised for this module in `src/integration/Bodies.hpp`. It does not know which concrete classes it works with.

```mermaid
classDiagram
    direction LR

    class IPhysicsEngine {
        <<interface>>
        init(world)
        update(dt)
        stepDuration()
        syncIn(world)
        publish() WorldState
    }
    class IAccelerationField {
        <<interface>>
        compute(state)
    }
    class IIntegrator {
        <<interface>>
        step(bodies, field, duration)
        forceEvaluationsPerStep()
    }

    class RelativityPhysics {
        lorentzFactors()
        properTimes()
    }
    class RelativisticState
    class PostNewtonianField
    class NewtonianField
    class Rk4

    IPhysicsEngine <|.. RelativityPhysics
    RelativityPhysics *-- RelativisticState
    RelativityPhysics o-- IAccelerationField : field
    RelativityPhysics o-- IIntegrator : integrator
    IAccelerationField <|.. PostNewtonianField
    IAccelerationField <|.. NewtonianField
    PostNewtonianField o-- IAccelerationField : wraps
    IIntegrator <|.. Rk4
```

The three interfaces come from Common. `TimeStep`, also from Common, cuts each update into steps.

`PostNewtonianField` wraps another field: it lets it compute first, then adds its own contribution. The concrete
classes are chosen and assembled in a single place, `get_engine()` in `src/PhysicsAPI.cpp`:

```cpp
auto newtonianField = std::make_unique<physics::forces::NewtonianField>();

return std::make_unique<physics::RelativityPhysics>(
    std::make_unique<physics::forces::PostNewtonianField>(std::move(newtonianField)),
    std::make_unique<physics::integration::Rk4>());
```

## One update, step by step

```mermaid
sequenceDiagram
    autonumber
    participant Core
    participant Engine as RelativityPhysics
    participant Sync as StateSynchronizer
    participant Clocks as ProperTime
    participant Integrator as Rk4
    participant Field as PostNewtonianField
    participant Inner as NewtonianField

    Core->>Engine: update(dt)
    Engine->>Engine: cut dt into steps
    Engine->>Sync: syncIn(world, state)
    loop every step
        Engine->>Clocks: advance every body's clock
        Engine->>Integrator: step(bodies, field, duration)
        loop every RK4 stage
            Integrator->>Field: compute(state)
            Field->>Inner: compute(state)
        end
    end
    Engine->>Field: compute(state) for the final accelerations
    Engine->>Engine: rotate the bodies
    Engine->>Sync: syncOut(state, world)
    Core->>Engine: publish()
    Engine-->>Core: WorldState
```

The update stops before step 3 when the module is paused or when `dt` is negative or not a number.

## Data exchanged with the Core

The module works on its own copy of the world, so it runs on the Core's physics thread without locking anything
shared with other modules.

| When | Type | What the module uses |
|---|---|---|
| `init(world)`, `syncIn(world)` | `common::SpecificDataPhysics` | Entity ids, masses, positions, velocities, orientations, angular velocities, `epsilon` |
| `publish()` | `common::WorldState` | Entity ids, positions, velocities, accelerations, orientations |
| `lorentzFactors()`, `properTimes()` | `std::vector<double>` | One value per body, available on `RelativityPhysics` only |

The Core calls `syncIn(world)` only when bodies are added or removed, after reading the latest state with
`publish()`. `StateSynchronizer` keeps each body's clock by entity id across these changes.

## Source layout

| Path | Responsibility |
|---|---|
| `PhysicsAPI.cpp` | Plugin entry points: assembles the engine, reports the module name and version |
| `RelativityPhysics` | Lifecycle, time steps and orchestration of one update |
| `components/RelativisticState` | The bodies being simulated, with their Lorentz factors and proper times |
| `components/StateSynchronizer` | Copies data between the Core's world and the state, keeping clocks by entity id |
| `forces/NewtonianField` | Newtonian accelerations |
| `forces/PostNewtonianField` | Adds the relativistic corrections to an injected field |
| `forces/EihTerms`, `forces/GravitationalPotential` | Helpers of `PostNewtonianField` |
| `forces/Separation` | Distance between two bodies, shared by every field |
| `integration/Bodies` | Module aliases of the Common interfaces, and the integrator's scratch memory |
| `integration/Rk4` | The RK4 integrator |
| `kinematics/ProperTime` | Lorentz factors and clocks |
| `utils/RelativityUtils` | Standalone Lorentz transformation helpers |
