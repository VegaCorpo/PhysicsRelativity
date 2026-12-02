#include "forces/PostNewtonianField.hpp"

#include <cmath>
#include <cstddef>
#include <gtest/gtest.h>
#include <memory>
#include <utils/physicalConstants.hpp>
#include <utils/vector3.hpp>
#include "components/RelativisticState.hpp"
#include "forces/NewtonianField.hpp"

namespace {
    using common::math::dot;
    using common::math::squaredNorm;
    using common::math::Vector3;

    constexpr double SOLAR_MASS = 1.989e30;
    constexpr double TEST_PARTICLE_MASS = 1.0;
    constexpr double RELATIVE_TOLERANCE = 1e-6;
    constexpr double SYMMETRY_TOLERANCE = 1e-9;
    constexpr double INVERSE_SQUARED_SPEED_OF_LIGHT =
        1.0 / (common::constants::SPEED_OF_LIGHT * common::constants::SPEED_OF_LIGHT);
    constexpr double SCHWARZSCHILD_POTENTIAL_COEFFICIENT = 4.0;
    constexpr double SCHWARZSCHILD_VELOCITY_COEFFICIENT = 4.0;
    constexpr Vector3 ORBITER_POSITION{5.0e7, 1.0e7, 0.0};
    constexpr Vector3 ORBITER_VELOCITY{10.0, 45.0, 3.0};

    physics::RelativisticState twoBodyState(double firstMass, double secondMass)
    {
        physics::RelativisticState state;

        state.resize(2);
        state.masses = {firstMass, secondMass};
        return state;
    }

    physics::RelativisticState sunAndOrbiter()
    {
        physics::RelativisticState state = twoBodyState(SOLAR_MASS, TEST_PARTICLE_MASS);

        state.positions[1] = ORBITER_POSITION;
        state.velocities[1] = ORBITER_VELOCITY;
        return state;
    }

    Vector3 postNewtonianCorrectionOn(physics::RelativisticState state, std::size_t body)
    {
        physics::forces::NewtonianField newtonianField;
        physics::forces::PostNewtonianField postNewtonianField(std::make_unique<physics::forces::NewtonianField>());
        physics::RelativisticState newtonianState = state;

        newtonianField.compute(newtonianState);
        postNewtonianField.compute(state);
        return state.accelerations[body] - newtonianState.accelerations[body];
    }

    Vector3 schwarzschildCorrection(const Vector3& position, const Vector3& velocity)
    {
        const double gravitationalParameter = common::constants::GRAVITATIONAL_CONSTANT * SOLAR_MASS;
        const double distance = std::sqrt(squaredNorm(position));
        const double strength =
            gravitationalParameter * INVERSE_SQUARED_SPEED_OF_LIGHT / (distance * distance * distance);
        const double radialFactor =
            SCHWARZSCHILD_POTENTIAL_COEFFICIENT * gravitationalParameter / distance - squaredNorm(velocity);

        return position * (strength * radialFactor) +
            velocity * (strength * SCHWARZSCHILD_VELOCITY_COEFFICIENT * dot(position, velocity));
    }

    void expectRelativelyNear(const Vector3& actual, const Vector3& expected, double tolerance)
    {
        const double scale = std::sqrt(squaredNorm(expected));

        EXPECT_NEAR(actual.x, expected.x, scale * tolerance);
        EXPECT_NEAR(actual.y, expected.y, scale * tolerance);
        EXPECT_NEAR(actual.z, expected.z, scale * tolerance);
    }
} // namespace

TEST(PostNewtonianField, TestParticleMatchesSchwarzschildHarmonicLimit)
{
    const Vector3 correction = postNewtonianCorrectionOn(sunAndOrbiter(), 1);

    expectRelativelyNear(correction, schwarzschildCorrection(ORBITER_POSITION, ORBITER_VELOCITY), RELATIVE_TOLERANCE);
}

TEST(PostNewtonianField, SymmetricEqualMassBinaryReceivesOppositeCorrections)
{
    physics::RelativisticState state = twoBodyState(SOLAR_MASS, SOLAR_MASS);

    state.positions = {ORBITER_POSITION, ORBITER_POSITION * -1.0};
    state.velocities = {ORBITER_VELOCITY, ORBITER_VELOCITY * -1.0};
    expectRelativelyNear(postNewtonianCorrectionOn(state, 0), postNewtonianCorrectionOn(state, 1) * -1.0,
                         SYMMETRY_TOLERANCE);
}
