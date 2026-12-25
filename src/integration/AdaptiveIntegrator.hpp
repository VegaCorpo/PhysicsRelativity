#pragma once

#include <cstddef>
#include "integration/Bodies.hpp"
#include "integration/DormandPrince.hpp"
#include "integration/StepController.hpp"

namespace physics::integration {
    class AdaptiveIntegrator : public IIntegrator {
        public:
            explicit AdaptiveIntegrator(const StepLimits& limits = {}) : _controller(limits) {}

            void step(const Bodies& bodies, IAccelerationField& field, double duration) const override;

            [[nodiscard]] std::size_t forceEvaluationsPerStep() const noexcept override
            {
                return dormand_prince::FORCE_EVALUATIONS_PER_STEP;
            }

        private:
            [[nodiscard]] double _advanceWithin(const Bodies& bodies, IAccelerationField& field,
                                                double remainingDuration) const;

            StepController _controller;
    };
} // namespace physics::integration
