#include "forces/PostNewtonianField.hpp"

#include <utility>
#include <utils/physicalConstants.hpp>
#include "forces/GravitationalPotential.hpp"
#include "forces/Separation.hpp"

using common::math::Vector3;

physics::forces::PostNewtonianField::PostNewtonianField(
    std::unique_ptr<integration::IAccelerationField> newtonianField) : _newtonianField(std::move(newtonianField))
{}

void physics::forces::PostNewtonianField::compute(RelativisticState& state)
{
    this->_refreshNewtonianTerms(state);
    for (std::size_t target = 0; target < state.size(); target += 1)
        state.accelerations[target] += this->_correctionOn(state, target);
}

void physics::forces::PostNewtonianField::_refreshNewtonianTerms(RelativisticState& state)
{
    this->_newtonianField->compute(state);
    this->_newtonianAccelerations = state.accelerations;
    this->_gravitationalPotentials.resize(state.size());
    for (std::size_t body = 0; body < state.size(); body += 1)
        this->_gravitationalPotentials[body] = gravitationalPotentialAt(state, body);
}

Vector3 physics::forces::PostNewtonianField::_correctionOn(const RelativisticState& state, std::size_t target) const
{
    Vector3 correction;

    for (std::size_t source = 0; source < state.size(); source += 1)
        correction += this->_correctionFrom(state, source, target);
    return correction;
}

Vector3 physics::forces::PostNewtonianField::_correctionFrom(const RelativisticState& state, std::size_t source,
                                                             std::size_t target) const
{
    if (source == target)
        return {};

    const eih::BodyPair pair{
        .target = this->_motionOf(state, target),
        .source = this->_motionOf(state, source),
        .separation = separationBetween(state, source, target),
        .sourceGravitationalParameter = common::constants::GRAVITATIONAL_CONSTANT * state.masses[source],
    };
    return eih::pairCorrection(pair);
}

physics::forces::eih::BodyMotion physics::forces::PostNewtonianField::_motionOf(const RelativisticState& state,
                                                                                std::size_t body) const
{
    return {
        .velocity = state.velocities[body],
        .newtonianAcceleration = this->_newtonianAccelerations[body],
        .gravitationalPotential = this->_gravitationalPotentials[body],
    };
}
