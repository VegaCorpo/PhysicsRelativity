#pragma once

#include <cstddef>
#include <memory>
#include <utils/vector3.hpp>
#include <vector>
#include "forces/EihTerms.hpp"
#include "integration/Bodies.hpp"

namespace physics::forces {
    class PostNewtonianField : public integration::IAccelerationField {
        public:
            explicit PostNewtonianField(std::unique_ptr<integration::IAccelerationField> newtonianField);

            void compute(RelativisticState& state) override;

        private:
            void _refreshNewtonianTerms(RelativisticState& state);
            [[nodiscard]] common::math::Vector3 _correctionOn(const RelativisticState& state, std::size_t target) const;
            [[nodiscard]] common::math::Vector3 _correctionFrom(const RelativisticState& state, std::size_t source,
                                                                std::size_t target) const;
            [[nodiscard]] eih::BodyMotion _motionOf(const RelativisticState& state, std::size_t body) const;

            std::unique_ptr<integration::IAccelerationField> _newtonianField;
            std::vector<common::math::Vector3> _newtonianAccelerations;
            std::vector<double> _gravitationalPotentials;
    };
} // namespace physics::forces
