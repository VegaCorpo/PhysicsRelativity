#pragma once

#include <array>
#include <cstddef>
#include <integration/IAccelerationField.hpp>
#include <integration/IIntegrator.hpp>
#include <utils/vector3.hpp>
#include <vector>
#include "components/RelativisticState.hpp"
#include "integration/DormandPrinceTableau.hpp"

namespace physics::integration {
    struct BodyDerivative {
            common::math::Vector3 velocity;
            common::math::Vector3 acceleration;
    };

    struct IntegrationWorkspace {
            std::vector<common::math::Vector3> initialPositions;
            std::vector<common::math::Vector3> initialVelocities;
            std::vector<common::math::Vector3> initialAccelerations;
            std::vector<common::math::Vector3> positionIncrements;
            std::vector<common::math::Vector3> velocityIncrements;
            std::array<std::vector<BodyDerivative>, dormand_prince::STAGE_COUNT> stages;
            double preferredDuration = 0.0;

            void resizeStages(std::size_t count)
            {
                for (std::vector<BodyDerivative>& stage : this->stages)
                    stage.resize(count);
            }
    };

    struct Bodies {
            RelativisticState& state;
            IntegrationWorkspace& workspace;
    };

    using IAccelerationField = common::integration::IAccelerationField<RelativisticState>;
    using IIntegrator = common::integration::IIntegrator<Bodies, RelativisticState>;
} // namespace physics::integration
