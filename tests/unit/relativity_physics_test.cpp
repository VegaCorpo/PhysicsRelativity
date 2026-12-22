#include <cmath>
#include <gtest/gtest.h>
#include <memory>
#include <numbers>
#include <types/World.hpp>
#include <utils/physicalConstants.hpp>
#include <utils/vector3.hpp>
#include "Orbit.hpp"
#include "PhysicsAPI.hpp"

namespace {
    using common::constants::SPEED_OF_LIGHT;
    using common::math::Vector3;

    constexpr physics::tests::Orbit S2_ORBIT{.centralMass = 8.55e36, .semiMajorAxis = 1.54e11, .eccentricity = 0.885};
    constexpr double S2_POTENTIAL =
        computeGravitationalParameter(S2_ORBIT) / (S2_ORBIT.semiMajorAxis * SPEED_OF_LIGHT * SPEED_OF_LIGHT);
    constexpr double S2_FIELD_STRENGTH = S2_POTENTIAL / (1.0 - S2_ORBIT.eccentricity * S2_ORBIT.eccentricity);
    constexpr double NEGLECTED_ORDERS_MARGIN = 10.0;
    constexpr double NEGLECTED_ORDERS_TOLERANCE = NEGLECTED_ORDERS_MARGIN * S2_FIELD_STRENGTH;

    common::SpecificDataPhysics createWorld(const physics::RelativisticState& state)
    {
        common::SpecificDataPhysics world;

        world.entitiesId = state.entitiesId;
        world.accelerations.resize(state.size());
        for (const double mass : state.masses)
            world.masses.push_back({static_cast<float>(mass), 0});
        for (const Vector3& position : state.positions)
            world.positions.push_back({position.x, position.y, position.z});
        for (const Vector3& velocity : state.velocities)
            world.velocities.push_back({velocity.x, velocity.y, velocity.z});
        return world;
    }

    std::unique_ptr<common::IPhysicsEngine> simulateOneOrbitOfS2()
    {
        std::unique_ptr<common::IPhysicsEngine> engine = get_engine();

        engine->init(createWorld(createStateAtApocenter(S2_ORBIT)));
        engine->update(computePeriod(S2_ORBIT));
        return engine;
    }

    double measureApocenterAngle(const common::WorldState& world)
    {
        const Vector3 position{world.positions[1].x, world.positions[1].y, world.positions[1].z};
        const Vector3 velocity{world.velocities[1].x, world.velocities[1].y, world.velocities[1].z};
        const double gravitationalParameter = computeGravitationalParameter(S2_ORBIT);
        const double potential = gravitationalParameter / std::sqrt(squaredNorm(position));
        const Vector3 apocenterDirection =
            velocity * dot(position, velocity) - position * (squaredNorm(velocity) - potential);

        return std::atan2(apocenterDirection.y, apocenterDirection.x);
    }
} // namespace

TEST(RelativityPhysics, RotatesTheOrbitOfS2AsGeneralRelativityPredicts)
{
    const double expected = 6.0 * std::numbers::pi * S2_FIELD_STRENGTH;

    const double angle = measureApocenterAngle(simulateOneOrbitOfS2()->publish());

    EXPECT_NEAR(angle, expected, expected * NEGLECTED_ORDERS_TOLERANCE);
}

TEST(RelativityPhysics, AccumulatesTheClockDelayOfS2OverAnOrbit)
{
    const double expected = 1.5 * S2_POTENTIAL * computePeriod(S2_ORBIT);

    const double delay = simulateOneOrbitOfS2()->publish().clockDelays[1].seconds;

    EXPECT_NEAR(delay, expected, expected * NEGLECTED_ORDERS_TOLERANCE);
}

TEST(RelativityPhysics, KeepsEachClockDelayWithItsBodyWhenTheSceneChanges)
{
    const std::unique_ptr<common::IPhysicsEngine> engine = simulateOneOrbitOfS2();
    const common::WorldState before = engine->publish();
    physics::RelativisticState edited;
    edited.resize(3);
    edited.entitiesId = {before.entitiesId[1], 2, before.entitiesId[0]};

    engine->syncIn(createWorld(edited));

    const common::WorldState after = engine->publish();
    ASSERT_EQ(after.clockDelays.size(), 3U);
    EXPECT_EQ(after.clockDelays[0].seconds, before.clockDelays[1].seconds);
    EXPECT_EQ(after.clockDelays[1].seconds, 0.0);
    EXPECT_EQ(after.clockDelays[2].seconds, before.clockDelays[0].seconds);
}
