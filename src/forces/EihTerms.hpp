#pragma once

#include <utils/vector3.hpp>
#include "forces/Separation.hpp"

namespace physics::forces::eih {
    struct BodyMotion {
            common::math::Vector3 velocity;
            common::math::Vector3 newtonianAcceleration;
            double gravitationalPotential = 0.0;
    };

    struct BodyPair {
            BodyMotion target;
            BodyMotion source;
            Separation separation;
            double sourceGravitationalParameter = 0.0;
    };

    [[nodiscard]] common::math::Vector3 pairCorrection(const BodyPair& pair) noexcept;
} // namespace physics::forces::eih
