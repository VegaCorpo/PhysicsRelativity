#include "integration/DormandPrince.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <numeric>
#include <span>
#include <utils/vector3.hpp>
#include <vector>

namespace {
    using common::math::Vector3;
    using physics::integration::Bodies;
    using physics::integration::BodyDerivative;
    using physics::integration::IntegrationWorkspace;
    using namespace physics::integration::dormand_prince;

    constexpr double SPEED_ROUNDING_MARGIN = 1e-6;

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

    [[nodiscard]] Vector3 computeBarycenterVelocity(const Bodies& bodies)
    {
        const std::vector<double>& masses = bodies.state.masses;
        const double totalMass = std::reduce(masses.begin(), masses.end());
        const Vector3 momentum =
            std::transform_reduce(masses.begin(), masses.end(), bodies.workspace.initialVelocities.begin(), Vector3{},
                                  std::plus{}, [](double mass, const Vector3& velocity) { return velocity * mass; });

        return totalMass > 0.0 ? momentum / totalMass : Vector3{};
    }

    [[nodiscard]] double computeSpeedScale(const Vector3& velocity, const Vector3& barycenterVelocity)
    {
        return computeNorm(velocity - barycenterVelocity) + computeNorm(velocity) * SPEED_ROUNDING_MARGIN;
    }

    [[nodiscard]] double computeSpeedError(const Bodies& bodies, std::size_t body, double duration)
    {
        const BodyDerivative accurate = combineStages(bodies.workspace, FIFTH_ORDER_SOLUTION, body);
        const BodyDerivative rough = combineStages(bodies.workspace, FOURTH_ORDER_SOLUTION, body);

        return std::max(computeNorm(accurate.velocity - rough.velocity),
                        computeNorm(accurate.acceleration - rough.acceleration) * duration);
    }

    [[nodiscard]] double computeRelativeError(double speedError, double speedScale)
    {
        if (speedScale == 0.0)
            return 0.0;

        const double relativeError = speedError / speedScale;

        return std::isfinite(relativeError) ? relativeError : std::numeric_limits<double>::infinity();
    }

    [[nodiscard]] double findLargestRelativeError(const Bodies& bodies, double duration)
    {
        const Vector3 barycenterVelocity = computeBarycenterVelocity(bodies);
        double largestError = 0.0;

        for (std::size_t body = 0; body < bodies.state.size(); body += 1) {
            const double speedScale = computeSpeedScale(bodies.workspace.initialVelocities[body], barycenterVelocity) +
                computeSpeedScale(bodies.state.velocities[body], barycenterVelocity);

            largestError =
                std::max(largestError, computeRelativeError(computeSpeedError(bodies, body, duration), speedScale));
        }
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
