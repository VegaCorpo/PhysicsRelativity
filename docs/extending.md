# Extending the module

New behaviour is added by writing a new class behind an existing interface, never by adding conditions to the
existing classes. The engine, the integrator and the fields only know each other through the interfaces of
`src/integration/Bodies.hpp`.

## Adding a force

Implement `physics::integration::IAccelerationField`. Its only method, `compute(RelativisticState&)`, must fill
`state.accelerations` from the current positions and velocities.

To **add** an effect on top of an existing field, follow `PostNewtonianField`: take the inner field in the
constructor, let it compute first, then add your contribution.

```cpp
class MyEffectField : public physics::integration::IAccelerationField {
    public:
        explicit MyEffectField(std::unique_ptr<physics::integration::IAccelerationField> innerField);

        void compute(physics::RelativisticState& state) override;
};
```

Then compose it in `get_engine()` (`src/PhysicsAPI.cpp`), which is the only place that names concrete classes:

```cpp
auto newtonianField = std::make_unique<physics::forces::NewtonianField>();
auto postNewtonianField = std::make_unique<physics::forces::PostNewtonianField>(std::move(newtonianField));

return std::make_unique<physics::RelativityPhysics>(
    std::make_unique<MyEffectField>(std::move(postNewtonianField)),
    std::make_unique<physics::integration::AdaptiveIntegrator>());
```

Use `forces::separationBetween` for distances between bodies, so that every force applies the same softening.

## Adding an integrator

Implement `physics::integration::IIntegrator`:

- `step(bodies, field, duration)` advances `bodies.state` by `duration`, calling `field.compute(...)` whenever it
  needs accelerations. Temporary buffers belong in `IntegrationWorkspace`, so they are allocated once and reused.
- `forceEvaluationsPerStep()` returns how many times `step` calls the field. `RelativityPhysics` uses it to size the
  sub-steps, so that integrators cost the same per simulated second.

The field depends on velocities: an integrator that assumes position-only forces gives wrong results here.

## Adding a source file

Add every new `.cpp` to `add_library` in `CMakeLists.txt`, and to `tests/unit/CMakeLists.txt` if a unit test uses
it.

## Code style

Contributions follow the
[OrbitalEngine contribution guide](https://github.com/VegaCorpo/OrbitalEngine/blob/main/HOWTOCONTRIBUTE.md) for
branches, commits and pull requests. In the code itself:

- one responsibility per class and per function, and short functions with flat logic;
- explicit names and named constants instead of literal values;
- no comments: names carry the meaning;
- errors returned with `std::expected` rather than ignored;
- formatting and static analysis with the `.clang-format` and `.clang-tidy` files at the root of OrbitalEngine.
