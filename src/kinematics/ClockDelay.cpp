#include "kinematics/ClockDelay.hpp"

#include <algorithm>
#include <cmath>
#include <components/clockDelay.hpp>
#include <cstddef>
#include <utils/physicalConstants.hpp>
#include <utils/vector3.hpp>
#include "forces/GravitationalPotential.hpp"

namespace {
    using common::components::ClockDelay;

    constexpr double SQUARED_SPEED_OF_LIGHT = common::constants::SPEED_OF_LIGHT * common::constants::SPEED_OF_LIGHT;
    constexpr double POTENTIAL_COEFFICIENT = 2.0;
    constexpr double STOPPED_CLOCK_LOSS = 1.0;

    [[nodiscard]] double squaredClockRateLossOf(const physics::RelativisticState& state, std::size_t body)
    {
        const double potential = physics::forces::gravitationalPotentialAt(state, body);
        const double squaredSpeed = common::math::squaredNorm(state.velocities[body]);

        return std::min((squaredSpeed + POTENTIAL_COEFFICIENT * potential) / SQUARED_SPEED_OF_LIGHT,
                        STOPPED_CLOCK_LOSS);
    }

    [[nodiscard]] double clockDelayRateFrom(double squaredClockRateLoss)
    {
        return squaredClockRateLoss / (1.0 + std::sqrt(1.0 - squaredClockRateLoss));
    }
} // namespace

void physics::kinematics::refreshClockDelayRates(RelativisticState& state)
{
    for (std::size_t body = 0; body < state.size(); body += 1)
        state.clockDelayRates[body] = clockDelayRateFrom(squaredClockRateLossOf(state, body));
}

void physics::kinematics::advanceClockDelays(RelativisticState& state, double coordinateDuration)
{
    std::ranges::transform(state.clockDelays, state.clockDelayRates, state.clockDelays.begin(),
                           [coordinateDuration](const ClockDelay& delay, double delayRate)
                           { return ClockDelay{delay.seconds + delayRate * coordinateDuration}; });
}
