#include "integration/AdaptiveIntegrator.hpp"

#include <cmath>
#include <gtest/gtest.h>
#include <utils/vector3.hpp>
#include "forces/NewtonianField.hpp"
#include "Orbit.hpp"

namespace {
    using common::math::Vector3;
    using physics::integration::StepLimits;

    constexpr physics::tests::Orbit ECCENTRIC_ORBIT{
        .centralMass = 1.989e30, .semiMajorAxis = 1.496e8, .eccentricity = 0.9};
    constexpr double MAXIMUM_STEP_COUNT = 1000.0;
    constexpr double ACCUMULATED_TOLERANCE = StepLimits{}.relativeTolerance * MAXIMUM_STEP_COUNT;

    double measureGapAfterOneOrbit(const StepLimits& limits, const Vector3& sceneVelocity = {})
    {
        physics::RelativisticState state = createStateAtApocenter(ECCENTRIC_ORBIT);
        const Vector3 initialSeparation = state.positions[1] - state.positions[0];
        physics::integration::IntegrationWorkspace workspace;
        physics::forces::NewtonianField field;

        for (Vector3& velocity : state.velocities)
            velocity += sceneVelocity;
        physics::integration::AdaptiveIntegrator(limits).step({state, workspace}, field,
                                                              computePeriod(ECCENTRIC_ORBIT));
        return std::sqrt(squaredNorm(state.positions[1] - state.positions[0] - initialSeparation)) /
            ECCENTRIC_ORBIT.semiMajorAxis;
    }
} // namespace

TEST(AdaptiveIntegrator, ClosesAnEccentricOrbit)
{
    EXPECT_LT(measureGapAfterOneOrbit(StepLimits{}), ACCUMULATED_TOLERANCE);
}

TEST(AdaptiveIntegrator, StaysAccurateWhenTheWholeSceneMovesFast)
{
    constexpr Vector3 SCENE_VELOCITY{0.0, 0.0, 10'000.0};

    EXPECT_LT(measureGapAfterOneOrbit(StepLimits{}, SCENE_VELOCITY), ACCUMULATED_TOLERANCE);
}

TEST(AdaptiveIntegrator, CompletesTheOrbitWithMinimumStepsWhenTheToleranceIsUnreachable)
{
    constexpr double MINIMUM_STEPS_PER_ORBIT = 10'000.0;
    const StepLimits unreachable{.relativeTolerance = 0.0,
                                 .minimumDuration = computePeriod(ECCENTRIC_ORBIT) / MINIMUM_STEPS_PER_ORBIT};

    EXPECT_LT(measureGapAfterOneOrbit(unreachable), ACCUMULATED_TOLERANCE);
}
