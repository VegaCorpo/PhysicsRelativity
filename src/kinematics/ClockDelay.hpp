#pragma once

#include "components/RelativisticState.hpp"

namespace physics::kinematics {
    void refreshClockDelayRates(RelativisticState& state);
    void advanceClockDelays(RelativisticState& state, double coordinateDuration);
} // namespace physics::kinematics
