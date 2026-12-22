#pragma once

#include <array>
#include <cstddef>

namespace physics::integration::dormand_prince {
    inline constexpr std::size_t STAGE_COUNT = 7;

    using StageWeights = std::array<double, STAGE_COUNT>;

    inline constexpr StageWeights FIRST_STAGE{};
    inline constexpr StageWeights SECOND_STAGE{1.0 / 5.0};
    inline constexpr StageWeights THIRD_STAGE{3.0 / 40.0, 9.0 / 40.0};
    inline constexpr StageWeights FOURTH_STAGE{44.0 / 45.0, -56.0 / 15.0, 32.0 / 9.0};
    inline constexpr StageWeights FIFTH_STAGE{19372.0 / 6561.0, -25360.0 / 2187.0, 64448.0 / 6561.0, -212.0 / 729.0};
    inline constexpr StageWeights SIXTH_STAGE{9017.0 / 3168.0, -355.0 / 33.0, 46732.0 / 5247.0, 49.0 / 176.0,
                                              -5103.0 / 18656.0};

    inline constexpr StageWeights FIFTH_ORDER_SOLUTION{
        35.0 / 384.0, 0.0, 500.0 / 1113.0, 125.0 / 192.0, -2187.0 / 6784.0, 11.0 / 84.0, 0.0};
    inline constexpr StageWeights FOURTH_ORDER_SOLUTION{
        5179.0 / 57600.0, 0.0, 7571.0 / 16695.0, 393.0 / 640.0, -92097.0 / 339200.0, 187.0 / 2100.0, 1.0 / 40.0};

    inline constexpr std::array<StageWeights, STAGE_COUNT> STAGES{
        FIRST_STAGE, SECOND_STAGE, THIRD_STAGE, FOURTH_STAGE, FIFTH_STAGE, SIXTH_STAGE, FIFTH_ORDER_SOLUTION};
} // namespace physics::integration::dormand_prince
