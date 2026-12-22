#include "integration/AdaptiveIntegrator.hpp"

#include <algorithm>

void physics::integration::AdaptiveIntegrator::step(const Bodies& bodies, IAccelerationField& field,
                                                    double duration) const
{
    double remainingDuration = duration;

    if (bodies.workspace.preferredDuration <= 0.0)
        bodies.workspace.preferredDuration = duration;
    field.compute(bodies.state);
    while (remainingDuration > 0.0)
        remainingDuration -= this->_advanceWithin(bodies, field, remainingDuration);
}

double physics::integration::AdaptiveIntegrator::_advanceWithin(const Bodies& bodies, IAccelerationField& field,
                                                                double remainingDuration) const
{
    double& preferredDuration = bodies.workspace.preferredDuration;
    const double duration = std::min(preferredDuration, remainingDuration);
    const double relativeError = dormand_prince::attemptStep(bodies, field, duration);
    const double nextDuration = this->_controller.computeNextDuration(duration, relativeError);

    if (!this->_controller.accepts(duration, relativeError)) {
        dormand_prince::undoStep(bodies);
        preferredDuration = nextDuration;
        return 0.0;
    }
    preferredDuration = duration < preferredDuration ? std::max(preferredDuration, nextDuration) : nextDuration;
    return duration;
}
