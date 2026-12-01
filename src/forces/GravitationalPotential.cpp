#include "forces/GravitationalPotential.hpp"

#include <utils/physicalConstants.hpp>
#include "forces/Separation.hpp"

namespace {
    double potentialFrom(const physics::RelativisticState& state, std::size_t source, std::size_t target)
    {
        if (source == target)
            return 0.0;

        const physics::forces::Separation separation = physics::forces::separationBetween(state, source, target);
        return common::constants::GRAVITATIONAL_CONSTANT * state.masses[source] / separation.distance;
    }
} // namespace

double physics::forces::gravitationalPotentialAt(const RelativisticState& state, std::size_t target)
{
    double potential = 0.0;

    for (std::size_t source = 0; source < state.size(); source += 1)
        potential += potentialFrom(state, source, target);
    return potential;
}
