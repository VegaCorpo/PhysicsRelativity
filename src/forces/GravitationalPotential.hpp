#pragma once

#include <cstddef>
#include "components/RelativisticState.hpp"

namespace physics::forces {
    [[nodiscard]] double gravitationalPotentialAt(const RelativisticState& state, std::size_t target);
} // namespace physics::forces
