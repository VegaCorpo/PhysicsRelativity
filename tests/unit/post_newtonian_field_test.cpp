#include "forces/PostNewtonianField.hpp"

#include <cmath>
#include <gtest/gtest.h>
#include <memory>
#include <utils/physicalConstants.hpp>
#include <utils/vector3.hpp>
#include "forces/NewtonianField.hpp"

namespace {
    using common::constants::SPEED_OF_LIGHT;
    using common::math::Vector3;

    constexpr double FIRST_MASS = 2.0e30;
    constexpr double SECOND_MASS = 1.0e30;
    constexpr double TOTAL_MASS = FIRST_MASS + SECOND_MASS;
    constexpr Vector3 SEPARATION{800.0, 600.0, 0.0};
    constexpr Vector3 RELATIVE_VELOCITY{3000.0, 9000.0, 2000.0};

    Vector3 computeRelativeAcceleration(physics::integration::IAccelerationField& field)
    {
        physics::RelativisticState binary;

        binary.resize(2);
        binary.masses = {FIRST_MASS, SECOND_MASS};
        binary.positions = {SEPARATION, Vector3{}};
        binary.velocities = {RELATIVE_VELOCITY * (SECOND_MASS / TOTAL_MASS),
                             RELATIVE_VELOCITY * (-FIRST_MASS / TOTAL_MASS)};
        field.compute(binary);
        return binary.accelerations[0] - binary.accelerations[1];
    }

    Vector3 computePublishedCorrection()
    {
        const double massRatio = FIRST_MASS * SECOND_MASS / (TOTAL_MASS * TOTAL_MASS);
        const double distance = std::sqrt(squaredNorm(SEPARATION));
        const double potential = common::constants::GRAVITATIONAL_CONSTANT * TOTAL_MASS / distance;
        const Vector3 direction = SEPARATION / distance;
        const double radialSpeed = dot(direction, RELATIVE_VELOCITY);
        const double radialTerm = 2.0 * (2.0 + massRatio) * potential -
            (1.0 + 3.0 * massRatio) * squaredNorm(RELATIVE_VELOCITY) + 1.5 * massRatio * radialSpeed * radialSpeed;
        const double velocityTerm = 2.0 * (2.0 - massRatio) * radialSpeed;

        return (direction * radialTerm + RELATIVE_VELOCITY * velocityTerm) *
            (potential / (distance * SPEED_OF_LIGHT * SPEED_OF_LIGHT));
    }
} // namespace

TEST(PostNewtonianField, MatchesThePublishedTwoBodyEquation)
{
    constexpr double ROUNDING_TOLERANCE = 1e-12;
    physics::forces::NewtonianField newtonianField;
    physics::forces::PostNewtonianField postNewtonianField(std::make_unique<physics::forces::NewtonianField>());
    const Vector3 expected = computePublishedCorrection();

    const Vector3 correction =
        computeRelativeAcceleration(postNewtonianField) - computeRelativeAcceleration(newtonianField);

    EXPECT_LT(std::sqrt(squaredNorm(correction - expected) / squaredNorm(expected)), ROUNDING_TOLERANCE);
}
