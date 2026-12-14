# How it works

## What relativity changes

Newton's gravity depends only on masses and distances. General relativity adds small corrections that also depend
on how fast the bodies move. This module uses the first and largest of these corrections, known as the
[Einstein–Infeld–Hoffmann equations](https://en.wikipedia.org/wiki/Einstein%E2%80%93Infeld%E2%80%93Hoffmann_equations).
They are accurate as long as bodies move much slower than light and stay far from black holes.

What you can see in a simulation:

- **Orbits precess.** In Newtonian gravity, a planet around a star draws the same ellipse forever. With the
  corrections, the ellipse slowly turns, and the closest point to the star moves a little further at every orbit.
  The effect is strongest for fast, tight and very elongated orbits.
- **Clocks drift apart.** Each body keeps its own clock, its *proper time*. A body at rest ages at the rate of the
  simulation clock; a moving body ages more slowly. The factor between the two rates is the *Lorentz factor* of the
  body.

When every body is slow and far from the others, the corrections vanish and the module behaves like the Newtonian
one.

## One frame

The Core calls `update(dt)` once per frame with the simulated time to advance. The module cuts `dt` into equal
sub-steps, short enough to keep orbits accurate, and advances the bodies one sub-step at a time.

```mermaid
flowchart TD
    Start(["update(dt)"]) --> Split["Cut dt into equal sub-steps"]
    Split --> Ready{"Running and dt valid?"}
    Ready -->|No| End(["Return"])
    Ready -->|Yes| Load["Load the bodies<br>from the module's copy of the world"]
    Load --> Loop{{"For each sub-step"}}
    Loop -->|next| Clocks["Advance every body's clock"]
    Clocks --> Move[["Move the bodies<br>under relativistic gravity"]]
    Move --> Loop
    Loop -->|done| Final["Compute the final accelerations"]
    Final --> Rotate["Rotate the bodies around their axis"]
    Rotate --> Save["Save positions, velocities<br>and accelerations"]
    Save --> End

    classDef startNode fill:#d4edda,stroke:#2e8b57,stroke-width:2px,color:#000
    classDef endNode fill:#f8d7da,stroke:#c0392b,stroke-width:2px,color:#000
    classDef process fill:#dbe9ff,stroke:#3b6fd8,stroke-width:1.5px,color:#000
    classDef decision fill:#fff2b3,stroke:#d9a400,stroke-width:1.5px,color:#000
    classDef loop fill:#ffe3c7,stroke:#e07b00,stroke-width:1.5px,color:#000
    classDef sub fill:#d5f5ee,stroke:#1a9a7c,stroke-width:1.5px,color:#000
    class Start startNode
    class End endNode
    class Split,Load,Clocks,Final,Rotate,Save process
    class Ready decision
    class Loop loop
    class Move sub
```

A paused module, or a `dt` that is negative or not a number, leaves the bodies untouched.

### Computing gravity

Gravity is computed in two layers:

1. The **Newtonian layer** adds up the pull of every other body.
2. The **relativistic layer** starts from that result and adds, for every pair of bodies, a correction that depends
   on their speeds, on their Newtonian accelerations and on the gravity felt by each of them.

Both layers look at every pair of bodies, so the cost grows with the square of the number of bodies.

When two bodies get very close, the distance between them is slightly softened so that forces stay finite. The
softening length comes from the scene (`epsilon`); when the scene leaves it at zero, a tiny default is used.

### Moving the bodies

The bodies are moved with the classical
[fourth-order Runge–Kutta method](https://en.wikipedia.org/wiki/Runge%E2%80%93Kutta_methods) (RK4). It samples
gravity at several points inside each sub-step and blends the results.

The Newtonian module uses integrators designed for forces that depend only on positions. Relativistic gravity also
depends on velocities, so those integrators do not apply here: this module always uses RK4 and ignores the
integrator chosen by the scene.

The maximum sub-step length comes from `common::integration::TimeStep` and grows with the number of gravity
computations the integrator needs per step, so every integrator costs the same per simulated second. The module
announces it to the Core through `stepDuration()`.

### Keeping the clocks

At every sub-step, each body's clock advances by the sub-step length divided by the body's Lorentz factor. Clocks
are tracked by entity id: a body keeps its clock from frame to frame, and a body added to the scene starts at zero.

## Units

| Quantity | Unit |
|---|---|
| Distance | kilometre |
| Time | second |
| Mass | kilogram, decoded from the scene by `common::mass::toKilograms` |
| Speed of light | `common::constants::SPEED_OF_LIGHT`, in km/s |

## Limits of the model

- **Weak gravity and slow bodies only.** The corrections are the first terms of an approximation. Close to a black
  hole, or at speeds approaching light, the results are no longer reliable.
- **No orbital decay.** Gravitational waves are not modelled: two stars orbiting each other never spiral in.
- **Clocks only feel speed.** A clock deep in a gravity well should also run slower; the module does not account
  for that.
- **Bodies must stay slower than light.** If a body reaches the speed of light, its Lorentz factor and its clock
  become `NaN`.
- **Clocks stay inside the module.** Lorentz factors and proper times are exposed by `RelativityPhysics` only; the
  rest of the engine does not display them.
- **No contact detection**: bodies pass through each other.
