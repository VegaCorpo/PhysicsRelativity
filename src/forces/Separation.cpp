#include "forces/Separation.hpp"

#include <cmath>

physics::forces::Separation physics::forces::separationBetween(const RelativisticState& state, std::size_t source,
                                                               std::size_t target)
{
    const common::math::Vector3 offset = state.positions[source] - state.positions[target];
    const double softening = state.softeningLength;

    return {.offset = offset, .distance = std::sqrt(common::math::squaredNorm(offset) + softening * softening)};
}
