#include "forces/EihTerms.hpp"

#include <utils/physicalConstants.hpp>

using common::math::dot;
using common::math::squaredNorm;
using common::math::Vector3;
using physics::forces::eih::BodyPair;

namespace {
    constexpr double INVERSE_SQUARED_SPEED_OF_LIGHT =
        1.0 / (common::constants::SPEED_OF_LIGHT * common::constants::SPEED_OF_LIGHT);
    constexpr double TARGET_POTENTIAL_COEFFICIENT = 4.0;
    constexpr double SOURCE_KINETIC_COEFFICIENT = 2.0;
    constexpr double VELOCITY_PRODUCT_COEFFICIENT = 4.0;
    constexpr double RADIAL_VELOCITY_COEFFICIENT = 1.5;
    constexpr double SOURCE_ACCELERATION_PROJECTION_COEFFICIENT = 0.5;
    constexpr double TARGET_VELOCITY_WEIGHT = 4.0;
    constexpr double SOURCE_VELOCITY_WEIGHT = 3.0;
    constexpr double SOURCE_ACCELERATION_COEFFICIENT = 3.5;

    double potentialTerm(const BodyPair& pair) noexcept
    {
        return -TARGET_POTENTIAL_COEFFICIENT * pair.target.gravitationalPotential - pair.source.gravitationalPotential;
    }

    double kineticTerm(const BodyPair& pair) noexcept
    {
        const Vector3& targetVelocity = pair.target.velocity;
        const Vector3& sourceVelocity = pair.source.velocity;

        return squaredNorm(targetVelocity) + SOURCE_KINETIC_COEFFICIENT * squaredNorm(sourceVelocity) -
            VELOCITY_PRODUCT_COEFFICIENT * dot(targetVelocity, sourceVelocity);
    }

    double radialVelocityTerm(const BodyPair& pair) noexcept
    {
        const double radialSourceSpeed = dot(pair.separation.offset, pair.source.velocity) / pair.separation.distance;

        return -RADIAL_VELOCITY_COEFFICIENT * radialSourceSpeed * radialSourceSpeed;
    }

    double sourceAccelerationTerm(const BodyPair& pair) noexcept
    {
        return SOURCE_ACCELERATION_PROJECTION_COEFFICIENT *
            dot(pair.separation.offset, pair.source.newtonianAcceleration);
    }

    double cubedDistance(const BodyPair& pair) noexcept
    {
        const double distance = pair.separation.distance;

        return distance * distance * distance;
    }

    Vector3 scalarFactorCoupling(const BodyPair& pair) noexcept
    {
        const double scalarFactor =
            potentialTerm(pair) + kineticTerm(pair) + radialVelocityTerm(pair) + sourceAccelerationTerm(pair);

        return pair.separation.offset *
            (pair.sourceGravitationalParameter * scalarFactor * INVERSE_SQUARED_SPEED_OF_LIGHT / cubedDistance(pair));
    }

    Vector3 velocityCoupling(const BodyPair& pair) noexcept
    {
        const Vector3 weightedVelocity =
            pair.target.velocity * TARGET_VELOCITY_WEIGHT - pair.source.velocity * SOURCE_VELOCITY_WEIGHT;
        const double approachProjection = -dot(pair.separation.offset, weightedVelocity);
        const Vector3 relativeVelocity = pair.target.velocity - pair.source.velocity;

        return relativeVelocity *
            (pair.sourceGravitationalParameter * approachProjection * INVERSE_SQUARED_SPEED_OF_LIGHT /
             cubedDistance(pair));
    }

    Vector3 accelerationCoupling(const BodyPair& pair) noexcept
    {
        return pair.source.newtonianAcceleration *
            (SOURCE_ACCELERATION_COEFFICIENT * pair.sourceGravitationalParameter * INVERSE_SQUARED_SPEED_OF_LIGHT /
             pair.separation.distance);
    }
} // namespace

Vector3 physics::forces::eih::pairCorrection(const BodyPair& pair) noexcept
{
    return scalarFactorCoupling(pair) + velocityCoupling(pair) + accelerationCoupling(pair);
}
