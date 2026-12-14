# Lorentz transformations

`src/utils/RelativityUtils.hpp` provides standalone helpers to work with events and velocities in special
relativity. They do not depend on the rest of the module. All values use kilometres, seconds and km/s.

## Changing reference frame

A `SpacetimeEvent` is a time and a position. `transformToMovingFrame(event, frameVelocity)` gives the same event
as seen from a frame moving at `frameVelocity`. Both frames share the same origin at time zero, and the velocity
can point in any direction.

```cpp
using namespace physics::utils;

const SpacetimeEvent event{10.0, 1000.0, 0.0, 0.0};
const RelativeVelocity frameVelocity{0.5 * common::constants::SPEED_OF_LIGHT, 0.0, 0.0};

const auto inMovingFrame = transformToMovingFrame(event, frameVelocity);
if (inMovingFrame) {
    const auto backInOriginalFrame = transformFromMovingFrame(*inMovingFrame, frameVelocity);
}
```

- `transformFromMovingFrame` undoes `transformToMovingFrame`.
- `transformBetweenFrames` applies two frame changes one after the other.
- `rotateSpatially` rotates the position of an event around an axis and leaves its time unchanged.

## Velocities

- `lorentzFactor(velocity)` returns how much slower a clock moving at `velocity` runs.
- `transformVelocityToMovingFrame(velocity, frameVelocity)` gives a velocity as seen from a moving frame. Unlike
  ordinary subtraction, the result always stays below the speed of light.
- `properTime(coordinateTime, speed)` returns the time measured by a clock moving at constant `speed`.
- `speedMagnitude(velocity)` returns the length of a velocity.

## Spacetime interval

`minkowskiIntervalSquared(deltaTime, deltaX, deltaY, deltaZ)` returns the squared interval between two events. Every
observer measures the same value. Time counts positively and space negatively:

```cpp
const double interval = minkowskiIntervalSquared(event.time, event.x, event.y, event.z);
```

## Errors

Every helper that can fail returns a `std::expected`. The error is a `LorentzTransformError`:

| Error | Cause |
|---|---|
| `NON_FINITE_INPUT` | An input is infinite or not a number, or a rotation axis has zero length |
| `SPEED_NOT_SUBLUMINAL` | A speed is equal to or above the speed of light |
| `NON_FINITE_RESULT` | The computation overflowed |
