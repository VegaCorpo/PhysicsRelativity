#include "kinematics/ClockDelay.hpp"

#include <cmath>
#include <gtest/gtest.h>
#include <utils/physicalConstants.hpp>
#include <utils/vector3.hpp>
#include "components/RelativisticState.hpp"

namespace {
    using common::constants::GRAVITATIONAL_CONSTANT;
    using common::constants::SPEED_OF_LIGHT;
    using common::math::Vector3;

    void runClocks(physics::RelativisticState& state, double duration)
    {
        physics::kinematics::refreshClockDelayRates(state);
        physics::kinematics::advanceClockDelays(state, duration);
    }
} // namespace

TEST(ClockDelay, FollowsSpecialRelativityFarFromAnyMass)
{
    constexpr double DELAY_PER_SECOND_AT_SIXTY_PERCENT_OF_LIGHT_SPEED = 0.2;
    constexpr double ROUNDING_TOLERANCE = 1e-15;
    physics::RelativisticState state;
    state.resize(1);
    state.velocities = {Vector3{0.6 * SPEED_OF_LIGHT, 0.0, 0.0}};

    runClocks(state, 1.0);

    EXPECT_NEAR(state.clockDelays[0].seconds, DELAY_PER_SECOND_AT_SIXTY_PERCENT_OF_LIGHT_SPEED, ROUNDING_TOLERANCE);
}

TEST(ClockDelay, MakesGpsClocksGainOnGroundClocks)
{
    constexpr double SECONDS_PER_DAY = 86400.0;
    constexpr double PUBLISHED_DAILY_GAIN = 38.5e-6;
    constexpr double PUBLISHED_ROUNDING = 0.1e-6;
    constexpr double EARTH_MASS = 5.972168e24;
    constexpr double EARTH_RADIUS = 6378.137;
    constexpr double EQUATOR_SPEED = 0.4651;
    constexpr double GPS_RADIUS = 26559.7;
    const double gpsSpeed = std::sqrt(GRAVITATIONAL_CONSTANT * EARTH_MASS / GPS_RADIUS);
    physics::RelativisticState state;
    state.resize(3);
    state.masses = {EARTH_MASS, 0.0, 0.0};
    state.positions = {Vector3{}, {EARTH_RADIUS, 0.0, 0.0}, {GPS_RADIUS, 0.0, 0.0}};
    state.velocities = {Vector3{}, {0.0, EQUATOR_SPEED, 0.0}, {0.0, gpsSpeed, 0.0}};

    runClocks(state, SECONDS_PER_DAY);

    EXPECT_NEAR(state.clockDelays[1].seconds - state.clockDelays[2].seconds, PUBLISHED_DAILY_GAIN, PUBLISHED_ROUNDING);
}

TEST(ClockDelay, StopsTheClocksOfMassiveBodiesAtTheSamePlace)
{
    constexpr double EARTH_MASS = 5.972168e24;
    constexpr double DURATION = 60.0;
    physics::RelativisticState state;
    state.resize(2);
    state.masses = {EARTH_MASS, EARTH_MASS};
    state.softeningLength = 1e-6;

    runClocks(state, DURATION);

    EXPECT_EQ(state.clockDelays[0].seconds, DURATION);
}
