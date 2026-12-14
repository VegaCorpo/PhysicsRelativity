# Testing

## Unit tests

`tests/unit` holds white-box tests built with GoogleTest. They compile the tested sources directly, without loading
the plugin. They cover:

- the Lorentz transformation helpers: rejected inputs, round trips, preserved intervals, velocity composition;
- the relativistic field: a light body around a heavy one must match the textbook result of general relativity,
  and two equal masses must receive opposite corrections.

From the OrbitalEngine repository:

```sh
cmake -S PhysicsRelativity/tests/unit -B build/physics-relativity-unit
cmake --build build/physics-relativity-unit -j
ctest --test-dir build/physics-relativity-unit --output-on-failure
```

## Black-box validation

The Physics module ships a validation tool, [physics-qa](https://github.com/VegaCorpo/Physics/tree/main/tests),
that loads a physics plugin and drives it exactly like the Core does. It works with this module too:

```sh
cd Physics/tests
./physics-qa --results /tmp/relativity-qa test --no-unit \
    --lib ../../build/PhysicsRelativity/liborbital_physics_relativity.so
```

`--no-unit` skips the unit tests of the Physics module, which do not apply here, and `--results` keeps the results
out of the Physics repository.

Its checks were written for the Newtonian module, so some of them are expected to fail here. The measured errors,
and why each failing check fails, are in [Accuracy](accuracy.md).
