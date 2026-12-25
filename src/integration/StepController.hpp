#pragma once

namespace physics::integration {
    struct StepLimits {
            double relativeTolerance = 1e-8;
            double minimumDuration = 1.0;
    };

    class StepController {
        public:
            explicit StepController(const StepLimits& limits) : _limits(limits) {}

            [[nodiscard]] bool accepts(double duration, double relativeError) const;
            [[nodiscard]] double computeNextDuration(double duration, double relativeError) const;

        private:
            StepLimits _limits;
    };
} // namespace physics::integration
