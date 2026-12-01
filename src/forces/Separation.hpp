#pragma once

#include <cstddef>
#include <utils/vector3.hpp>
#include "components/RelativisticState.hpp"

namespace physics::forces {
    struct Separation {
            common::math::Vector3 offset;
            double distance = 0.0;
    };

    [[nodiscard]] Separation separationBetween(const RelativisticState& state, std::size_t source, std::size_t target);
} // namespace physics::forces
