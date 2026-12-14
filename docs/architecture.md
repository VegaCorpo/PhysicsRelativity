# Architecture

## Reading the diagrams

The flowcharts use the standard flowchart symbols (ISO 5807). They read from top to bottom, have a single start and a
single end, and every decision is a yes/no question with one labelled exit per answer.

| Symbol | Meaning |
|---|---|
| Rounded box | Start or end |
| Rectangle | An action |
| Rectangle with double sides | An action detailed in its own flowchart |
| Diamond | A yes/no question |
| Parallelogram | Data exchanged with the Core |
| Small black dot | Junction: paths joining before going back up a loop |

The class diagram follows UML: a dotted arrow with a hollow head means *implements*, a line starting with a filled
diamond means *owns*, and a dotted arrow means *uses*.

## The module in the engine

The Core never links against the module. It loads the physics plugin at startup, asks it for an engine through the
`get_engine()` entry point, and from then on only talks to the `common::IPhysicsEngine` interface. This is what
makes PhysicsRelativity and Physics interchangeable.

The flowchart shows what the Core's physics thread does with the module, from start to stop:

```mermaid
flowchart TD
    start(["Core starts"])
    load["Load the plugin<br/>get_engine() creates RelativityPhysics"]
    init[/"init(world)<br/>bodies of the scene"/]
    running{"Simulation<br/>still running?"}
    tick["Wait for the next physics tick"]
    edited{"Bodies added<br/>or removed?"}
    resync[/"syncIn(world)<br/>edited bodies"/]
    due{"Physics step<br/>due this tick?"}
    update[["update(dt)"]]
    publish[/"publish()<br/>WorldState for the renderer"/]
    next@{ shape: f-circ }
    shutdown["shutdown()"]
    stop(["Core stops"])

    start --> load --> init --> running
    running -- Yes --> tick --> edited
    edited -- Yes --> resync --> due
    edited -- No --> due
    due -- Yes --> update --> publish --> next
    due -- No --> next
    next --> running
    running -- No --> shutdown --> stop
```

The Core stores each published `WorldState` in a triple buffer. The renderer reads the latest one from its own
thread: it never talks to the module.

## Classes and interfaces

`RelativityPhysics` is the only class the Core sees. It does not create its collaborators: it receives an
**acceleration field** and an **integrator** in its constructor, through interfaces from `Common/integration`
specialised for this module in `src/integration/Bodies.hpp`. It does not know which concrete classes it works with.

```mermaid
classDiagram
    direction TB

    class IPhysicsEngine {
        <<interface>>
        init(world)
        update(dt)
        syncIn(world)
        publish() WorldState
    }
    class IIntegrator {
        <<interface>>
        step(bodies, field, duration)
    }
    class IAccelerationField {
        <<interface>>
        compute(state)
    }
    class RelativityPhysics {
        lorentzFactors()
        properTimes()
    }
    class RelativisticState
    class Rk4
    class PostNewtonianField
    class NewtonianField

    IPhysicsEngine <|.. RelativityPhysics : implements
    RelativityPhysics *-- RelativisticState : owns
    RelativityPhysics *-- IIntegrator : owns, injected
    RelativityPhysics *-- IAccelerationField : owns, injected
    IIntegrator <|.. Rk4 : implements
    IIntegrator ..> IAccelerationField : uses
    IAccelerationField <|.. PostNewtonianField : implements
    IAccelerationField <|.. NewtonianField : implements
    PostNewtonianField *-- IAccelerationField : wraps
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

`update(dt)` advances the simulation by `dt` seconds of simulated time. `TimeStep` cuts this duration into equal steps,
short enough for RK4 to stay accurate.

```mermaid
flowchart TD
    start(["update(dt)"])
    split["Cut dt into equal steps<br/>(TimeStep)"]
    valid{"Module running<br/>and dt valid?"}
    load["Load the bodies<br/>(StateSynchronizer)"]
    left{"Step left?"}
    clocks["Refresh Lorentz factors,<br/>advance clocks<br/>(ProperTime)"]
    rk4[["Advance one RK4 step"]]
    final["Final accelerations<br/>and Lorentz factors"]
    rotate["Rotate the bodies"]
    save["Write the bodies back<br/>(StateSynchronizer)"]
    stop(["End"])

    start --> split --> valid
    valid -- No --> stop
    valid -- Yes --> load --> left
    left -- Yes --> clocks --> rk4 --> left
    left -- No --> final --> rotate --> save --> stop
```

`dt` is valid when it is a finite, strictly positive number that needs at most ten million steps. The module is not
running between `physicsPause()` and `physicsResume()`.

### One RK4 step

RK4 evaluates the accelerations four times per step. `Rk4` only knows an `IAccelerationField`: each evaluation is a
single call to `PostNewtonianField::compute`, which first lets the `NewtonianField` it wraps compute, then adds the
1PN corrections.

```mermaid
flowchart TD
    start(["Rk4::step"])
    save["Save positions<br/>and velocities"]
    newton["Newtonian accelerations<br/>(NewtonianField)"]
    correction["Add 1PN corrections<br/>(PostNewtonianField)"]
    accumulate["Add the stage<br/>to the weighted sum"]
    last{"Fourth stage done?"}
    move["Move the bodies<br/>to the next stage"]
    combine["Combine the four stages<br/>into the new state"]
    stop(["Return"])

    start --> save --> newton --> correction --> accumulate --> last
    last -- No --> move --> newton
    last -- Yes --> combine --> stop
```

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
