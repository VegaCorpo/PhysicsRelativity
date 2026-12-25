#pragma once

#include <cmath>
#include <numbers>
#include <utils/physicalConstants.hpp>
#include "components/RelativisticState.hpp"

namespace physics::tests {
    struct Orbit {
            double centralMass = 0.0;
            double semiMajorAxis = 0.0;
            double eccentricity = 0.0;
    };

    [[nodiscard]] constexpr double computeGravitationalParameter(const Orbit& orbit)
    {
        return common::constants::GRAVITATIONAL_CONSTANT * orbit.centralMass;
    }

    [[nodiscard]] inline double computePeriod(const Orbit& orbit)
    {
        const double cubedAxis = orbit.semiMajorAxis * orbit.semiMajorAxis * orbit.semiMajorAxis;

        return 2.0 * std::numbers::pi * std::sqrt(cubedAxis / computeGravitationalParameter(orbit));
    }

    [[nodiscard]] inline RelativisticState createStateAtApocenter(const Orbit& orbit)
    {
        const double distance = orbit.semiMajorAxis * (1.0 + orbit.eccentricity);
        const double speed = std::sqrt(computeGravitationalParameter(orbit) * (1.0 - orbit.eccentricity) / distance);
        RelativisticState state;

        state.resize(2);
        state.entitiesId = {0, 1};
        state.masses = {orbit.centralMass, 0.0};
        state.positions[1] = {distance, 0.0, 0.0};
        state.velocities[1] = {0.0, speed, 0.0};
        return state;
    }
} // namespace physics::tests
