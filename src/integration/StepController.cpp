#include "integration/StepController.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace {
    constexpr double SAFETY_FACTOR = 0.9;
    constexpr double MINIMUM_SCALE = 0.2;
    constexpr double MAXIMUM_SCALE = 5.0;
    constexpr double ERROR_EXPONENT = 1.0 / 5.0;
    constexpr double SMALLEST_ERROR = std::numeric_limits<double>::min();
} // namespace

bool physics::integration::StepController::accepts(double duration, double relativeError) const
{
    return relativeError <= this->_limits.relativeTolerance || duration <= this->_limits.minimumDuration;
}

double physics::integration::StepController::computeNextDuration(double duration, double relativeError) const
{
    const double errorRatio = this->_limits.relativeTolerance / std::max(relativeError, SMALLEST_ERROR);
    const double scale = std::clamp(SAFETY_FACTOR * std::pow(errorRatio, ERROR_EXPONENT), MINIMUM_SCALE, MAXIMUM_SCALE);

    return std::max(duration * scale, this->_limits.minimumDuration);
}
