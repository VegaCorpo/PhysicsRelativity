#pragma once

#include <cstddef>
#include "integration/Bodies.hpp"
#include "integration/DormandPrinceTableau.hpp"

namespace physics::integration::dormand_prince {
    inline constexpr std::size_t FORCE_EVALUATIONS_PER_STEP = STAGE_COUNT - 1;

    [[nodiscard]] double attemptStep(const Bodies& bodies, IAccelerationField& field, double duration);
    void undoStep(const Bodies& bodies);
} // namespace physics::integration::dormand_prince
