#include "integration/DormandPrince.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <span>
#include <utils/vector3.hpp>

namespace {
    using physics::integration::Bodies;
    using physics::integration::BodyDerivative;
    using physics::integration::IntegrationWorkspace;
    using namespace physics::integration::dormand_prince;

    void saveInitialState(const Bodies& bodies)
    {
        bodies.workspace.initialPositions = bodies.state.positions;
        bodies.workspace.initialVelocities = bodies.state.velocities;
        bodies.workspace.initialAccelerations = bodies.state.accelerations;
    }

    void recordStage(const Bodies& bodies, std::size_t stage)
    {
        std::ranges::transform(
            bodies.state.velocities, bodies.state.accelerations, bodies.workspace.stages[stage].begin(),
            [](const auto& velocity, const auto& acceleration) { return BodyDerivative{velocity, acceleration}; });
    }

    [[nodiscard]] BodyDerivative combineStages(const IntegrationWorkspace& workspace, std::span<const double> weights,
                                               std::size_t body)
    {
        BodyDerivative combined;

        for (std::size_t stage = 0; stage < weights.size(); stage += 1) {
            combined.velocity += workspace.stages[stage][body].velocity * weights[stage];
            combined.acceleration += workspace.stages[stage][body].acceleration * weights[stage];
        }
        return combined;
    }

    void moveToStage(const Bodies& bodies, std::size_t stage, double duration)
    {
        const IntegrationWorkspace& workspace = bodies.workspace;
        const std::span<const double> weights = std::span(STAGES[stage]).first(stage);

        for (std::size_t body = 0; body < bodies.state.size(); body += 1) {
            const BodyDerivative average = combineStages(workspace, weights, body);

            bodies.state.positions[body] = workspace.initialPositions[body] + average.velocity * duration;
            bodies.state.velocities[body] = workspace.initialVelocities[body] + average.acceleration * duration;
        }
    }

    [[nodiscard]] double computeNorm(const common::math::Vector3& vector)
    {
        return std::sqrt(common::math::squaredNorm(vector));
    }

    [[nodiscard]] double computeRelativeError(const Bodies& bodies, std::size_t body, double duration)
    {
        const BodyDerivative accurate = combineStages(bodies.workspace, FIFTH_ORDER_SOLUTION, body);
        const BodyDerivative rough = combineStages(bodies.workspace, FOURTH_ORDER_SOLUTION, body);
        const double averageSpeedError = computeNorm(accurate.velocity - rough.velocity);
        const double finalSpeedError = computeNorm(accurate.acceleration - rough.acceleration) * duration;
        const double speed =
            computeNorm(bodies.workspace.initialVelocities[body]) + computeNorm(bodies.state.velocities[body]);

        if (speed == 0.0)
            return 0.0;

        const double relativeError = std::max(averageSpeedError, finalSpeedError) / speed;

        return std::isfinite(relativeError) ? relativeError : std::numeric_limits<double>::infinity();
    }

    [[nodiscard]] double findLargestRelativeError(const Bodies& bodies, double duration)
    {
        double largestError = 0.0;

        for (std::size_t body = 0; body < bodies.state.size(); body += 1)
            largestError = std::max(largestError, computeRelativeError(bodies, body, duration));
        return largestError;
    }
} // namespace

double physics::integration::dormand_prince::attemptStep(const Bodies& bodies, IAccelerationField& field,
                                                         double duration)
{
    bodies.workspace.resizeStages(bodies.state.size());
    saveInitialState(bodies);
    recordStage(bodies, 0);
    for (std::size_t stage = 1; stage < STAGE_COUNT; stage += 1) {
        moveToStage(bodies, stage, duration);
        field.compute(bodies.state);
        recordStage(bodies, stage);
    }
    return findLargestRelativeError(bodies, duration);
}

void physics::integration::dormand_prince::undoStep(const Bodies& bodies)
{
    bodies.state.positions = bodies.workspace.initialPositions;
    bodies.state.velocities = bodies.workspace.initialVelocities;
    bodies.state.accelerations = bodies.workspace.initialAccelerations;
}
