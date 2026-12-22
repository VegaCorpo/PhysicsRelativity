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
    class RelativityPhysics
    class RelativisticState
    class AdaptiveIntegrator
    class PostNewtonianField
    class NewtonianField

    IPhysicsEngine <|.. RelativityPhysics : implements
    RelativityPhysics *-- RelativisticState : owns
    RelativityPhysics *-- IIntegrator : owns, injected
    RelativityPhysics *-- IAccelerationField : owns, injected
    IIntegrator <|.. AdaptiveIntegrator : implements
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
    std::make_unique<physics::integration::AdaptiveIntegrator>());
```

## One update, step by step

`update(dt)` advances the simulation by `dt` seconds of simulated time. `TimeStep` cuts this duration into equal steps,
which the integrator is free to divide further.

```mermaid
flowchart TD
    start(["update(dt)"])
    split["Cut dt into equal steps<br/>(TimeStep)"]
    valid{"Module running<br/>and dt valid?"}
    left{"Step left?"}
    firstHalf["Advance clock delays<br/>by half a step<br/>(ClockDelay)"]
    integrate[["Advance the bodies by one step<br/>(AdaptiveIntegrator)"]]
    secondHalf["Refresh clock rates,<br/>advance clock delays<br/>by half a step<br/>(ClockDelay)"]
    final["Final accelerations"]
    rotate["Rotate the bodies"]
    save["Write the bodies back<br/>(StateSynchronizer)"]
    stop(["End"])

    start --> split --> valid
    valid -- No --> stop
    valid -- Yes --> left
    left -- Yes --> firstHalf --> integrate --> secondHalf --> left
    left -- No --> final --> rotate --> save --> stop
```

`dt` is valid when it is a finite, strictly positive number that needs at most ten million steps. The module is not
running between `physicsPause()` and `physicsResume()`.

Clocks use the average of their rates before and after the step. The bodies themselves are loaded by `init(world)` and
`syncIn(world)`, not by each update.

### One adaptive step

`AdaptiveIntegrator` advances the bodies by the duration it is given, in as many shorter steps as the motion
requires: long ones when bodies move freely, short ones when they pass close to each other. All bodies share the same
steps, so they are always at the same instant.

```mermaid
flowchart TD
    start(["AdaptiveIntegrator::step"])
    remaining{"Time left?"}
    attempt["Try one step and estimate its error<br/>(DormandPrince)"]
    accepted{"Error small enough?<br/>(StepController)"}
    undo["Undo the step<br/>and choose a shorter one"]
    keep["Keep the step<br/>and choose the next length"]
    next@{ shape: f-circ }
    stop(["Return"])

    start --> remaining
    remaining -- Yes --> attempt --> accepted
    accepted -- Yes --> keep --> next
    accepted -- No --> undo --> next
    next --> remaining
    remaining -- No --> stop
```

The shortest allowed step is always kept, so an update always ends. The error comes from comparing two solutions of
different accuracy computed from the same force evaluations. The coefficients in `DormandPrinceTableau` are the ones
published by J. R. Dormand and P. J. Prince in *A family of embedded Runge-Kutta formulae* (1980): they are constants
of the method, not settings of the module.

## Data exchanged with the Core

The module works on its own copy of the world, so it runs on the Core's physics thread without locking anything
shared with other modules.

| When | Type | What the module uses |
|---|---|---|
| `init(world)`, `syncIn(world)` | `common::SpecificDataPhysics` | Entity ids, masses, positions, velocities, orientations, angular velocities, `epsilon` |
| `publish()` | `common::WorldState` | Entity ids, positions, velocities, accelerations, orientations, clock delays |

The Core calls `syncIn(world)` only when bodies are added or removed, after reading the latest state with
`publish()`. `StateSynchronizer` keeps each body's clock delay by entity id across these changes.

## Source layout

| Path | Responsibility |
|---|---|
| `PhysicsAPI.cpp` | Plugin entry points: assembles the engine, reports the module name and version |
| `RelativityPhysics` | Lifecycle, time steps and orchestration of one update |
| `components/RelativisticState` | The bodies being simulated, with the delay of their clocks |
| `components/StateSynchronizer` | Copies data between the Core's world and the state, keeping clocks by entity id |
| `forces/NewtonianField` | Newtonian accelerations |
| `forces/PostNewtonianField` | Adds the relativistic corrections to an injected field |
| `forces/EihTerms` | Helpers of `PostNewtonianField` |
| `forces/GravitationalPotential` | Potential felt by a body, shared by `PostNewtonianField` and the clocks |
| `forces/Separation` | Distance between two bodies, shared by every field |
| `integration/Bodies` | Module aliases of the Common interfaces, and the integrator's scratch memory |
| `integration/AdaptiveIntegrator` | The integrator used by the engine: chains steps of variable length |
| `integration/DormandPrince` | One step of the Dormand-Prince method and its estimated error |
| `integration/DormandPrinceTableau` | Published coefficients of the method |
| `integration/StepController` | Accepts or rejects a step and chooses the length of the next one |
| `integration/Rk4` | Fixed-step RK4 integrator, not used by the engine |
| `kinematics/ClockDelay` | How fast each clock falls behind, and its accumulated delay |
| `utils/RelativityUtils` | Standalone Lorentz transformation helpers |
